/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * GV-MACTV 共通層 (driver/common/mactv) の実機確認 (ユーザーランド、libusb)。段階2用。
 *
 * cold (1738:5211) があれば firmware を送って warm (04bb:0523) を待ち、無ければ warm を直接開く。
 * 起動 (mactv_board_open) → 周期処理 → カード (検出、ATR、初期設定 90 30、カード情報 90 32) →
 * 選局とロック確認 → mactv_prepare_stream → 受信 (フィルタ経路と要求 0x06、DES 解除と区切りは
 * asie5606_stream) → 受信中のカード情報の再取得 → 閉じる手順、の順に行う。
 * 受信の統計 (パケット数、同期の探し直し、TEI、連続性エラー) と、カードの応答を表示する。
 *
 * 使い方: mactv_hw_test [firmware.bin] [秒] [中心周波数 kHz] [出力 TS]
 *   firmware.bin  cold の機器へ送る 16 KB の firmware (GV-MACTV 純正版、起動アドレス 0x538d 固定)。
 *                 warm の機器だけを使うときは省略できる (その場合は "-" を渡す)。
 *   秒            受信する秒数 (既定 15)
 *   中心周波数    既定 557143 (UHF 27ch)
 *   出力 TS       既定は mactv.ts
 *
 * build: gcc -Wall -Wextra -I driver/common/mactv -I driver/common/asie5606 -I driver/common/hz2w -I driver/common/asv5211 tests/mactv_hw_test.c \
 *            driver/common/mactv/mactv_core.c driver/common/asie5606/asie5606_stream.c \
 *            driver/common/hz2w/hz2w_core.c driver/common/hz2w/hz2w_card.c driver/common/asv5211/asv5211.c \
 *            -lusb-1.0 -lpthread -o mactv_hw_test
 */
#include "mactv_core.h"

#include <libusb-1.0/libusb.h>

#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define MACTV_BOOT_INDEX 0x538d

static libusb_device_handle *handle;
static pthread_mutex_t control_lock = PTHREAD_MUTEX_INITIALIZER;

static int hw_control(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buf, u16 len)
{
	int ret;

	(void)priv;
	pthread_mutex_lock(&control_lock);
	ret = libusb_control_transfer(handle, request_type, request, value, index, buf, len, 1000);
	pthread_mutex_unlock(&control_lock);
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

static const struct asv5211_ops ops = { hw_control, hw_msleep, hw_now_ms, hw_log };
static struct asv5211_bridge bridge;

/* ---- 周期処理 ---- */

static volatile int keepalive_stop;

static void *keepalive_main(void *arg)
{
	u64 next_state = hw_now_ms(NULL);
	u64 next_watchdog = next_state;

	(void)arg;
	while (!keepalive_stop) {
		u64 now = hw_now_ms(NULL);

		if (now >= next_state) {
			hz2w_keepalive_card_state_addr(&bridge, MACTV_ASIE_ADDR);
			next_state = now + HZ2W_KEEPALIVE_CARD_PERIOD_US / 1000;
		}
		if (now >= next_watchdog) {
			asv5211_keepalive_watchdog(&bridge);
			next_watchdog = now + ASV5211_KEEPALIVE_WATCHDOG_PERIOD_US / 1000;
		}
		hw_msleep(NULL, 10);
	}
	return NULL;
}

/* ---- カード (T=1 ブロックの組み立ては、この確認用に最小限だけ行う) ---- */

static u8 card_seq;

/* T=1 のブロックを 1 つ送り、応答ブロックを raw のまま返す */
static int card_block(struct hz2w_card *card, const u8 *block, u8 block_len, u8 *resp, u8 *resp_len)
{
	int ret = hz2w_card_write(card, block, block_len);
	u8 len, pos;
	u8 lrc = 0;

	if (ret)
		return ret;
	len = *resp_len;
	ret = hz2w_card_read(card, resp, &len);
	if (ret)
		return ret;
	if (len < 4 || resp[2] + 4 != len)
		return -EPROTO;
	for (pos = 0; pos < len; pos++)
		lrc ^= resp[pos];
	if (lrc)
		return -EPROTO;
	*resp_len = len;
	return 0;
}

static void dump_block(const char *tag, const u8 *buf, u8 len)
{
	u8 i;

	printf("%s len=%d:", tag, len);
	for (i = 0; i < len; i++)
		printf(" %02x", buf[i]);
	printf("\n");
}

static int card_apdu(struct hz2w_card *card, const u8 *apdu, u8 apdu_len, u8 *resp, u8 *resp_len)
{
	u8 block[3 + 32 + 1];
	u8 raw[160];
	u8 raw_len = sizeof(raw);
	u8 lrc = 0;
	u8 i;
	int ret;

	if (apdu_len > 32)
		return -EINVAL;
	block[0] = 0x00;			/* NAD */
	block[1] = (u8)(card_seq << 6);		/* PCB */
	block[2] = apdu_len;			/* LEN */
	memcpy(block + 3, apdu, apdu_len);
	for (i = 0; i < 3 + apdu_len; i++)
		lrc ^= block[i];
	block[3 + apdu_len] = lrc;		/* EDC */
	ret = card_block(card, block, (u8)(3 + apdu_len + 1), raw, &raw_len);
	if (ret)
		return ret;
	dump_block("card: raw resp block", raw, raw_len);
	if (raw[2] > *resp_len)
		return -EOVERFLOW;
	memcpy(resp, raw + 3, raw[2]);
	*resp_len = raw[2];
	card_seq ^= 1;
	return 0;
}

/* ATR の直後に送る IFS の S ブロック (IFSD 254)。応答は捨てずに表示だけする */
static int card_ifs(struct hz2w_card *card)
{
	u8 block[5];
	u8 raw[160];
	u8 raw_len = sizeof(raw);
	u8 lrc = 0;
	u8 i;
	int ret;

	block[0] = 0x00;
	block[1] = 0xc1;
	block[2] = 0x01;
	block[3] = 0xfe;
	for (i = 0; i < 4; i++)
		lrc ^= block[i];
	block[4] = lrc;
	ret = card_block(card, block, sizeof(block), raw, &raw_len);
	if (ret)
		return ret;
	dump_block("card: IFS resp block", raw, raw_len);
	return 0;
}

static int card_check(struct hz2w_card *card, const char *when)
{
	static const u8 apdu_init[] = { 0x90, 0x30, 0x00, 0x00, 0x00 };
	static const u8 apdu_info[] = { 0x90, 0x32, 0x00, 0x00, 0x00 };
	u8 buf[256];
	u8 len;
	bool present = false;
	int ret;

	ret = hz2w_card_detect(card, &present);
	printf("card (%s): detect ret=%d present=%d\n", when, ret, present);
	if (ret || !present)
		return ret ? ret : -ENXIO;
	len = 128;
	ret = hz2w_card_reset(card);
	if (ret) {
		printf("card (%s): reset ret=%d\n", when, ret);
		return ret;
	}
	card_seq = 0;
	ret = hz2w_card_read(card, buf, &len);
	printf("card (%s): ATR ret=%d len=%d:", when, ret, len);
	{
		u8 i;

		for (i = 0; i < len; i++)
			printf(" %02x", buf[i]);
	}
	printf("\n");
	if (ret)
		return ret;
	ret = card_ifs(card);
	printf("card (%s): IFS ret=%d\n", when, ret);
	if (ret)
		return ret;
	len = 128;
	ret = card_apdu(card, apdu_init, sizeof(apdu_init), buf, &len);
	printf("card (%s): initial (90 30) ret=%d resp_len=%d SW=%02x%02x\n", when, ret, len,
	       len >= 2 ? buf[len - 2] : 0, len >= 2 ? buf[len - 1] : 0);
	if (ret)
		return ret;
	len = 128;
	ret = card_apdu(card, apdu_info, sizeof(apdu_info), buf, &len);
	printf("card (%s): info (90 32) ret=%d resp_len=%d SW=%02x%02x\n", when, ret, len,
	       len >= 2 ? buf[len - 2] : 0, len >= 2 ? buf[len - 1] : 0);
	return ret;
}

/* ---- 受信 ---- */

struct reader {
	FILE *out;
	struct asie5606_aligner aligner;
	volatile int stop;
	u64 bytes_in;
	u64 packets;
	u64 tei;
	u64 cc_errors;
	int16_t last_cc[8192];
};

/*
 * 受信は非同期転送を複数張りっぱなしにする。同期の bulk 転送を 1 本で回すと、
 * 転送と転送の間に機器の FIFO が溢れて、転送の境界ごとに同期が外れる
 * (初回の実機確認で、転送回数とほぼ同じ回数の再同期が出た)。
 */
#define READER_TRANSFERS 16
#define READER_CHUNK 32768

struct reader_slot {
	struct reader *reader;
	struct libusb_transfer *transfer;
	u8 *in;
	u8 *out;
	size_t out_cap;
	int done;
};

static void reader_feed(struct reader *r, struct reader_slot *slot, const u8 *in, size_t n)
{
	size_t need, produced, i;

	r->bytes_in += n;
	need = asie5606_aligner_out_capacity(&r->aligner, n);
	if (need > slot->out_cap) {
		free(slot->out);
		slot->out = malloc(need);
		slot->out_cap = need;
		if (!slot->out)
			return;
	}
	produced = asie5606_aligner_feed(&r->aligner, in, n, slot->out);
	for (i = 0; i + ASIE5606_TS_PACKET_SIZE <= produced; i += ASIE5606_TS_PACKET_SIZE) {
		const u8 *p = slot->out + i;
		u16 pid = (u16)(((p[1] & 0x1f) << 8) | p[2]);
		u8 afc = (u8)((p[3] >> 4) & 0x03);
		u8 cc = (u8)(p[3] & 0x0f);

		r->packets++;
		if (p[1] & 0x80)
			r->tei++;
		if (afc == 1 || afc == 3) {
			if (r->last_cc[pid] >= 0 && cc != (u8)((r->last_cc[pid] + 1) & 0x0f) && cc != (u8)r->last_cc[pid])
				r->cc_errors++;
			r->last_cc[pid] = (int16_t)cc;
		}
	}
	if (produced && r->out)
		fwrite(slot->out, 1, produced, r->out);
}

static void reader_cb(struct libusb_transfer *transfer)
{
	struct reader_slot *slot = transfer->user_data;
	struct reader *r = slot->reader;

	if (transfer->status == LIBUSB_TRANSFER_COMPLETED && transfer->actual_length > 0)
		reader_feed(r, slot, slot->in, (size_t)transfer->actual_length);
	if (!r->stop && transfer->status == LIBUSB_TRANSFER_COMPLETED) {
		if (libusb_submit_transfer(transfer) == 0)
			return;
	}
	slot->done = 1;
}

static void *reader_main(void *arg)
{
	struct reader *r = arg;
	struct reader_slot slots[READER_TRANSFERS];
	int i, alive;

	memset(slots, 0, sizeof(slots));
	for (i = 0; i < READER_TRANSFERS; i++) {
		slots[i].reader = r;
		slots[i].in = malloc(READER_CHUNK);
		slots[i].transfer = libusb_alloc_transfer(0);
		libusb_fill_bulk_transfer(slots[i].transfer, handle, MACTV_STREAM_ENDPOINT,
					  slots[i].in, READER_CHUNK, reader_cb, &slots[i], 1000);
		if (libusb_submit_transfer(slots[i].transfer) != 0)
			slots[i].done = 1;
	}
	for (;;) {
		struct timeval tv = { 0, 100000 };

		libusb_handle_events_timeout(NULL, &tv);
		alive = 0;
		for (i = 0; i < READER_TRANSFERS; i++)
			if (!slots[i].done)
				alive = 1;
		if (r->stop) {
			for (i = 0; i < READER_TRANSFERS; i++)
				if (!slots[i].done)
					libusb_cancel_transfer(slots[i].transfer);
		}
		if (!alive)
			break;
	}
	for (i = 0; i < READER_TRANSFERS; i++) {
		libusb_free_transfer(slots[i].transfer);
		free(slots[i].in);
		free(slots[i].out);
	}
	return NULL;
}

/* ---- 機器を開く ---- */

static libusb_device_handle *open_by_id(u16 vid, u16 pid)
{
	return libusb_open_device_with_vid_pid(NULL, vid, pid);
}

static int load_firmware(const char *path)
{
	FILE *f = fopen(path, "rb");
	u8 *fw;
	int ret;

	if (!f) {
		perror(path);
		return -ENOENT;
	}
	fw = malloc(ASV5211_FIRMWARE_SIZE);
	if (fread(fw, 1, ASV5211_FIRMWARE_SIZE, f) != ASV5211_FIRMWARE_SIZE) {
		fprintf(stderr, "firmware の大きさが 16 KB ではない\n");
		fclose(f);
		free(fw);
		return -EINVAL;
	}
	fclose(f);
	asv5211_bridge_init(&bridge, &ops, NULL);
	ret = asv5211_fw_load(&bridge, fw, ASV5211_FIRMWARE_SIZE, MACTV_BOOT_INDEX);
	free(fw);
	printf("fw_load: ret=%d (1 は再列挙中)\n", ret);
	return ret == 0 || ret == ASV5211_FW_REENUMERATING ? 0 : ret;
}

int main(int argc, char **argv)
{
	const char *fw_path = argc > 1 ? argv[1] : "-";
	int seconds = argc > 2 ? atoi(argv[2]) : 15;
	unsigned int freq = argc > 3 ? (unsigned int)atoi(argv[3]) : 557143;
	const char *out_path = argc > 4 ? argv[4] : "mactv.ts";
	pthread_t keepalive_thread, reader_thread;
	struct hz2w_card card;
	struct reader reader;
	bool locked = false;
	u32 cnr_raw = 0;
	int ret, rc = 1;
	int i;

	ret = libusb_init(NULL);
	if (ret)
		return 1;
	handle = open_by_id(MACTV_USB_VENDOR, MACTV_USB_PRODUCT);
	if (!handle) {
		libusb_device_handle *cold = open_by_id(ASV5211_USB_VENDOR_COLD, ASV5211_USB_PRODUCT_COLD);

		if (!cold) {
			fprintf(stderr, "GV-MACTV が見つからない (warm 04bb:0523 も cold 1738:5211 も無い)\n");
			libusb_exit(NULL);
			return 1;
		}
		handle = cold;
		if (strcmp(fw_path, "-") == 0) {
			fprintf(stderr, "cold の機器があるが、firmware のファイルが指定されていない\n");
			libusb_close(handle);
			libusb_exit(NULL);
			return 1;
		}
		libusb_set_auto_detach_kernel_driver(handle, 1);
		ret = libusb_claim_interface(handle, 0);
		if (ret) {
			fprintf(stderr, "claim (cold): %s\n", libusb_error_name(ret));
			libusb_close(handle);
			libusb_exit(NULL);
			return 1;
		}
		ret = load_firmware(fw_path);
		libusb_close(handle);
		handle = NULL;
		if (ret)
			goto out;
		for (i = 0; i < 60 && !handle; i++) {
			hw_msleep(NULL, 250);
			handle = open_by_id(MACTV_USB_VENDOR, MACTV_USB_PRODUCT);
		}
		if (!handle) {
			fprintf(stderr, "warm (04bb:0523) が現れない\n");
			goto out;
		}
		printf("warm (04bb:0523) を開いた\n");
	} else {
		printf("warm (04bb:0523) を開いた (firmware 送信なし)\n");
	}
	libusb_set_auto_detach_kernel_driver(handle, 1);
	ret = libusb_claim_interface(handle, 0);
	if (ret) {
		fprintf(stderr, "claim: %s\n", libusb_error_name(ret));
		goto out_close;
	}
	asv5211_bridge_init(&bridge, &ops, NULL);

	ret = mactv_board_open(&bridge);
	if (ret) {
		fprintf(stderr, "mactv_board_open: %d\n", ret);
		goto out_close;
	}
	printf("board_open: OK\n");
	pthread_create(&keepalive_thread, NULL, keepalive_main, NULL);

	mactv_card_init(&card, &bridge);
	card_seq = 0;
	ret = card_check(&card, "before stream");
	if (ret)
		fprintf(stderr, "card check (before stream): %d\n", ret);

	ret = mactv_tune(&bridge, freq);
	if (ret) {
		fprintf(stderr, "mactv_tune: %d\n", ret);
		goto out_board;
	}
	for (i = 0; i < 40 && !locked; i++) {
		hw_msleep(NULL, 250);
		if (mactv_is_locked(&bridge, &locked))
			break;
	}
	printf("lock: %d\n", locked);
	if (mactv_read_cnr_raw(&bridge, &cnr_raw) == 0)
		printf("C/N: raw=0x%x, %u.%02u dB\n", cnr_raw, mactv_cnr_centi_db(cnr_raw) / 100, mactv_cnr_centi_db(cnr_raw) % 100);
	if (!locked)
		goto out_board;

	ret = mactv_prepare_stream(&bridge);
	if (ret) {
		fprintf(stderr, "mactv_prepare_stream: %d\n", ret);
		goto out_board;
	}
	printf("prepare_stream: OK\n");

	memset(&reader, 0, sizeof(reader));
	for (i = 0; i < 8192; i++)
		reader.last_cc[i] = -1;
	asie5606_aligner_init(&reader.aligner, MACTV_STALE_DISCARD_BYTES);
	reader.out = fopen(out_path, "wb");
	pthread_create(&reader_thread, NULL, reader_main, &reader);
	ret = mactv_stream_start(&bridge);
	if (ret) {
		fprintf(stderr, "mactv_stream_start: %d\n", ret);
		reader.stop = 1;
		pthread_join(reader_thread, NULL);
		goto out_board;
	}
	printf("stream_start: OK, %d 秒受信する\n", seconds);
	hw_msleep(NULL, 3000);
	/* 受信中のカード操作 (keep_ic_state の確認) */
	ret = card_check(&card, "during stream");
	if (ret)
		fprintf(stderr, "card check (during stream): %d\n", ret);
	hw_msleep(NULL, (unsigned int)(seconds > 3 ? (seconds - 3) * 1000 : 0));
	mactv_stream_stop(&bridge);
	reader.stop = 1;
	pthread_join(reader_thread, NULL);
	if (reader.out)
		fclose(reader.out);
	printf("record: bytes_in=%llu packets=%llu resyncs=%llu skipped=%llu TEI=%llu CC=%llu\n",
	       (unsigned long long)reader.bytes_in, (unsigned long long)reader.packets,
	       (unsigned long long)reader.aligner.resyncs, (unsigned long long)reader.aligner.skipped,
	       (unsigned long long)reader.tei, (unsigned long long)reader.cc_errors);
	rc = reader.packets > 0 && reader.tei == 0 ? 0 : 2;

out_board:
	mactv_board_close(&bridge);
	keepalive_stop = 1;
	pthread_join(keepalive_thread, NULL);
out_close:
	if (handle) {
		libusb_release_interface(handle, 0);
		libusb_close(handle);
	}
out:
	libusb_exit(NULL);
	return rc;
}
