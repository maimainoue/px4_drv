/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MB86 共通層 + DT295 コア (driver/common/mb86) の実機 record 確認 (ユーザーランド、libusb)。
 *
 * 起動直後の照合 -> チップ側の設定と I2C 準備 -> フロントエンド初期化と選局 -> ロック待ち ->
 * 取り込み設定 -> body と hook の導入 -> bulk IN 受信を開始してからライタ開始 ->
 * 書き込み位置を見ながら PUMP を繰り返す -> 停止 -> 復元 (取り込み停止 -> 導入の復元 ->
 * 窓即値の復元) -> 復元後の照合、の順に行う (recmb86 の DT295 record と同じ順序)。
 * 受けた 192 バイト単位から TS を切り分け、パケット数、TEI、連続性の飛び、重複を表示する。
 * bulk 受信を PUMP より先に始めるのは、送らせてから読む順序では機器側の FIFO が満ちて止まるため。
 *
 * 使い方: mb86_dt295_record_test [PID (16 進、既定 103b)] [チャンネル (既定 27)] [秒 (既定 5)] [出力ファイル]
 * build: gcc -Wall -Wextra -I driver/common/mb86 tests/mb86_dt295_record_test.c \
 *            driver/common/mb86/mb86_{link,program,card,i2c}.c driver/common/mb86/dt295_{target,board,frontend}.c \
 *            -lusb-1.0 -lpthread -o mb86_dt295_record_test
 */
#include "mb86_core.h"
#include "dt295_target.h"
#include "dt295_board.h"
#include "dt295_frontend.h"

#include <libusb-1.0/libusb.h>

#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static libusb_device_handle *handle;

static int hw_control(void *priv, u8 request_type, u16 value, u16 index, void *buf, u16 len, unsigned int timeout_ms)
{
	int ret;

	(void)priv;
	ret = libusb_control_transfer(handle, request_type, 0xbc, value, index, buf, len, timeout_ms);
	if (ret < 0)
		return ret == LIBUSB_ERROR_TIMEOUT ? -ETIMEDOUT : ret == LIBUSB_ERROR_NO_DEVICE ? -ENODEV : ret == LIBUSB_ERROR_PIPE ? -EPIPE : -EIO;
	return ret;
}

static void hw_msleep(void *priv, unsigned int ms)
{
	struct timespec ts = { (time_t)(ms / 1000), (long)(ms % 1000) * 1000000L };

	(void)priv;
	nanosleep(&ts, NULL);
}

static u64 hw_now_ms(void *priv)
{
	struct timespec ts;

	(void)priv;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (u64)ts.tv_sec * 1000 + (u64)ts.tv_nsec / 1000000;
}

static void hw_log(void *priv, int level, const char *fmt, ...)
{
	va_list ap;

	(void)priv;
	(void)level;
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	fputc('\n', stderr);
	va_end(ap);
}

static const struct mb86_ops ops = { hw_control, hw_msleep, hw_now_ms, hw_log, NULL, NULL };

/* ---- bulk IN 受信スレッド ---- */

static volatile int bulk_stop;
static u8 *bulk_buf;
static size_t bulk_len, bulk_cap;
static pthread_t bulk_thread;

static void *bulk_main(void *arg)
{
	u8 chunk[8192];

	(void)arg;
	while (!bulk_stop) {
		int actual = 0;
		int ret = libusb_bulk_transfer(handle, 0x81, chunk, sizeof(chunk), &actual, 200);

		if (ret && ret != LIBUSB_ERROR_TIMEOUT)
			break;
		if (actual > 0) {
			if (bulk_len + (size_t)actual > bulk_cap) {
				size_t cap = (bulk_len + (size_t)actual) * 2 + 8192;
				u8 *p = realloc(bulk_buf, cap);

				if (!p)
					break;
				bulk_buf = p;
				bulk_cap = cap;
			}
			memcpy(bulk_buf + bulk_len, chunk, (size_t)actual);
			bulk_len += (size_t)actual;
		}
	}
	return NULL;
}

/* ---- TS の切り分けと集計 (reccommon/ts と同じ作法) ---- */

struct ts_stats {
	unsigned long units, skipped, packets, tei, continuity, duplicates;
};

static int resync(const u8 *data, size_t len, size_t from)
{
	size_t off;

	for (off = from; off + 192 <= len; ++off) {
		size_t next;

		if (data[off + 4] != 0x47)
			continue;
		next = off + 192 + 4;
		if (next >= len || data[next] == 0x47)
			return (int)off;
	}
	return -1;
}

static u8 *strip_units(const u8 *data, size_t len, size_t *out_len, struct ts_stats *st)
{
	u8 *out = malloc(len ? len : 1);
	size_t offset = 0, n = 0;

	while (offset + 192 <= len) {
		if (data[offset + 4] == 0x47) {
			memcpy(out + n, data + offset + 4, 188);
			n += 188;
			st->units++;
			offset += 192;
			continue;
		}
		{
			int next = resync(data, len, offset + 1);

			if (next < 0) {
				st->skipped += len - offset;
				break;
			}
			st->skipped += (size_t)next - offset;
			offset = (size_t)next;
		}
	}
	*out_len = n;
	return out;
}

static void check_ts(const u8 *ts, size_t len, struct ts_stats *st)
{
	int last[8192];
	size_t i;

	for (i = 0; i < 8192; ++i)
		last[i] = -1;
	st->packets = len / 188;
	for (i = 0; i < st->packets; ++i) {
		const u8 *p = ts + i * 188;
		unsigned int pid, afc, cc;

		if (p[0] != 0x47)
			continue;
		if (p[1] & 0x80)
			st->tei++;
		pid = ((unsigned int)(p[1] & 0x1f) << 8) | p[2];
		if (pid == 0x1fff)
			continue;
		afc = (p[3] >> 4) & 3;
		cc = p[3] & 0x0f;
		if (afc == 0 || afc == 2)
			continue;
		if (last[pid] < 0) {
			last[pid] = (int)cc;
			continue;
		}
		if ((int)cc == last[pid])
			st->duplicates++;
		else if ((int)cc != ((last[pid] + 1) & 0x0f))
			st->continuity++;
		if ((int)cc != last[pid])
			last[pid] = (int)cc;
	}
}

int main(int argc, char **argv)
{
	struct mb86_bridge bridge;
	unsigned int pid = MB86_DT295_USB_PRODUCT_REV01, channel = 27;
	int seconds = 5;
	const char *out_path = NULL;
	bool locked = false;
	u32 raw = 0;
	int ret, rc = 1, installed = 0, cap_started = 0;

	if (argc > 1)
		pid = (unsigned int)strtoul(argv[1], NULL, 16);
	if (argc > 2)
		channel = (unsigned int)strtoul(argv[2], NULL, 10);
	if (argc > 3)
		seconds = atoi(argv[3]);
	if (argc > 4)
		out_path = argv[4];
	ret = libusb_init(NULL);
	if (ret) {
		fprintf(stderr, "libusb_init: %d\n", ret);
		return 1;
	}
	handle = libusb_open_device_with_vid_pid(NULL, MB86_DT295_USB_VENDOR, (u16)pid);
	if (!handle) {
		fprintf(stderr, "device %04x:%04x not found\n", MB86_DT295_USB_VENDOR, pid);
		goto out;
	}
	if (libusb_kernel_driver_active(handle, 0) == 1)
		libusb_detach_kernel_driver(handle, 0);
	ret = libusb_claim_interface(handle, 0);
	if (ret) {
		fprintf(stderr, "claim_interface: %d\n", ret);
		goto out_close;
	}
	mb86_bridge_init(&bridge, &ops, NULL);

	ret = mb86_check_fresh(&bridge, &mb86_dt295_target);
	printf("check_fresh: %d\n", ret);
	if (ret)
		goto out_release;
	ret = mb86_dt295_board_open(&bridge);
	printf("board_open: %d\n", ret);
	if (ret)
		goto out_release;
	ret = mb86_dt295_fe_init(&bridge);
	printf("fe_init: %d\n", ret);
	if (ret)
		goto out_release;
	ret = mb86_dt295_fe_tune(&bridge, channel);
	printf("fe_tune ch%u: %d\n", channel, ret);
	if (ret)
		goto out_release;
	{
		u64 lock_deadline = hw_now_ms(NULL) + 10000;

		while (hw_now_ms(NULL) < lock_deadline) {
			ret = mb86_dt295_fe_locked(&bridge, &locked);
			if (ret || locked)
				break;
			hw_msleep(NULL, 200);
		}
	}
	if (!ret)
		ret = mb86_dt295_fe_signal_raw(&bridge, &raw);
	printf("lock: %d locked=%d cn_raw=%u (small is good)\n", ret, locked ? 1 : 0, raw);
	if (ret || !locked)
		goto out_release;
	hw_msleep(NULL, 500);

	ret = mb86_dt295_cap_start(&bridge);
	printf("cap_start: %d\n", ret);
	if (ret)
		goto out_release;
	cap_started = 1;
	ret = mb86_prog_install(&bridge, &mb86_dt295_target);
	printf("prog_install: %d\n", ret);
	if (ret)
		goto out_cleanup;
	installed = 1;

	bulk_stop = 0;
	if (pthread_create(&bulk_thread, NULL, bulk_main, NULL)) {
		fprintf(stderr, "pthread_create failed\n");
		goto out_cleanup;
	}
	ret = mb86_dt295_cap_run(&bridge);
	printf("cap_run: %d\n", ret);
	if (ret) {
		bulk_stop = 1;
		pthread_join(bulk_thread, NULL);
		goto out_cleanup;
	}
	{
		u64 deadline = hw_now_ms(NULL) + (u64)seconds * 1000;
		u32 ring_pos = 0, rptr = 0;
		int pump_errs = 0;

		while (hw_now_ms(NULL) < deadline) {
			u32 wptr = 0, avail, packets, sent = 0, next = 0;

			ret = mb86_dt295_cap_wptr(&bridge, &wptr);
			if (!ret) {
				avail = (wptr + MB86_DT295_RING_SIZE - ring_pos) % MB86_DT295_RING_SIZE;
				packets = avail / 512 / 16 * 16;
				if (packets > 128)
					packets = 128;
				if (packets)
					ret = mb86_pump(&bridge, packets, 0x200000, MB86_DT295_RING_CPU + ring_pos, &sent, &next);
			}
			if (ret) {
				if (++pump_errs >= 5) {
					printf("pump loop aborted: %d\n", ret);
					break;
				}
				hw_msleep(NULL, 5);
				continue;
			}
			pump_errs = 0;
			if (!packets) {
				hw_msleep(NULL, 1);
				continue;
			}
			ring_pos = (ring_pos + packets * 512) % MB86_DT295_RING_SIZE;
			{
				u32 floor_pos = ring_pos / MB86_DT295_RING_UNIT * MB86_DT295_RING_UNIT;

				if (floor_pos != rptr && !mb86_dt295_cap_set_rptr(&bridge, floor_pos))
					rptr = floor_pos;
			}
		}
	}
	mb86_dt295_cap_stop(&bridge);
	bulk_stop = 1;
	pthread_join(bulk_thread, NULL);
	printf("bulk: %zu bytes\n", bulk_len);
	{
		struct ts_stats st = { 0 };
		size_t ts_len = 0;
		u8 *ts = strip_units(bulk_buf, bulk_len, &ts_len, &st);

		check_ts(ts, ts_len, &st);
		printf("ts: units=%lu packets=%lu bytes=%zu skipped=%lu tei=%lu continuity=%lu duplicates=%lu\n",
		       st.units, st.packets, ts_len, st.skipped, st.tei, st.continuity, st.duplicates);
		if (out_path) {
			FILE *f = fopen(out_path, "wb");

			if (f) {
				fwrite(ts, 1, ts_len, f);
				fclose(f);
				printf("written: %s\n", out_path);
			}
		}
		if (st.packets > 0 && st.tei == 0 && st.continuity == 0 && st.duplicates == 0)
			rc = 0;
		free(ts);
	}

out_cleanup:
	if (cap_started)
		mb86_dt295_cap_stop(&bridge);
	if (installed) {
		int remove_ret = mb86_prog_remove(&bridge);

		printf("prog_remove: %d\n", remove_ret);
		if (remove_ret) {
			fprintf(stderr, "restore failed; replug the device\n");
			rc = 2;
		}
	}
	if (cap_started) {
		int win_ret = mb86_dt295_window_restore_base(&bridge);

		printf("window_restore: %d\n", win_ret);
		if (win_ret)
			rc = 2;
	}
	if (installed && rc != 2) {
		int fresh_ret = mb86_check_fresh(&bridge, &mb86_dt295_target);

		printf("check_fresh after restore: %d\n", fresh_ret);
		if (fresh_ret)
			rc = 2;
	}
out_release:
	libusb_release_interface(handle, 0);
out_close:
	libusb_close(handle);
out:
	libusb_exit(NULL);
	free(bulk_buf);
	return rc;
}
