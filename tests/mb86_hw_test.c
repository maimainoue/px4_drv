/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MB86 共通層 (driver/common/mb86) の実機確認 (ユーザーランド、libusb)。
 *
 * 起動直後の照合 -> カード検出 -> body と hook の導入 -> PING -> PEEK (STATE と窓読みの照合) ->
 * 復元 -> 復元後の照合、の順に行う。照合が通らなければ何も書かない。復元に失敗したら、その旨を表示して
 * 終了コード 2 で終わる (挿し直しが必要)。
 * PUMP と TS の確認は段階 2 (FZ コア) の範囲なので、ここでは行わない。
 *
 * 使い方: mb86_hw_test [PID (16 進、既定 0539 = GV-MVP/FZ/WH)] [card]
 * 第 2 引数に card を付けると、検出の後に電源投入 (17 段) と電源切断も行う (ATR の読み取りは行わない)。
 * build: gcc -Wall -Wextra -I driver/common/mb86 tests/mb86_hw_test.c \
 *            driver/common/mb86/mb86_{link,program,card,i2c}.c driver/common/mb86/fz_target.c \
 *            -lusb-1.0 -o mb86_hw_test
 */
#include "mb86_core.h"
#include "mb86_card.h"
#include "fz_target.h"

#include <libusb-1.0/libusb.h>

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

int main(int argc, char **argv)
{
	struct mb86_bridge bridge;
	unsigned int pid = MB86_FZ_USB_PRODUCT_FZ_WH;
	bool present = false;
	u32 state_word = 0, peeked = 0;
	u16 state16 = 0;
	int ret, rc = 1, installed = 0;

	if (argc > 1)
		pid = (unsigned int)strtoul(argv[1], NULL, 16);
	ret = libusb_init(NULL);
	if (ret) {
		fprintf(stderr, "libusb_init: %d\n", ret);
		return 1;
	}
	handle = libusb_open_device_with_vid_pid(NULL, MB86_FZ_USB_VENDOR, (u16)pid);
	if (!handle) {
		fprintf(stderr, "device %04x:%04x not found\n", MB86_FZ_USB_VENDOR, pid);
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

	/* 1. 起動直後の照合 (読み取りだけ) */
	ret = mb86_check_fresh(&bridge, &mb86_fz_target);
	printf("check_fresh: %d\n", ret);
	if (ret)
		goto out_release;
	ret = mb86_read16(&bridge, mb86_fz_target.state_address, &state16);
	if (!ret)
		ret = mb86_read32(&bridge, mb86_fz_target.state_address, &state_word);
	printf("state: u16=%u word=0x%08x\n", state16, state_word);
	if (ret)
		goto out_release;

	/* 2. カード検出 (読み取りだけ) */
	ret = mb86_card_detect(&bridge, &mb86_fz_target, &present);
	printf("card_detect: %d present=%d\n", ret, present ? 1 : 0);
	if (ret)
		goto out_release;
	if (argc > 2 && !strcmp(argv[2], "card") && present) {
		ret = mb86_card_reset(&bridge, &mb86_fz_target);
		printf("card_reset: %d\n", ret);
		{
			int down_ret = mb86_card_power_down(&bridge);

			printf("card_power_down: %d\n", down_ret);
			if (!ret)
				ret = down_ret;
		}
		if (ret)
			goto out_release;
	}

	/* 3. 導入 -> PING -> PEEK -> 復元 */
	ret = mb86_prog_install(&bridge, &mb86_fz_target);
	printf("prog_install: %d\n", ret);
	if (ret)
		goto out_release;
	installed = 1;
	ret = mb86_ping(&bridge);
	printf("ping: %d\n", ret);
	if (!ret) {
		ret = mb86_peek(&bridge, mb86_cpu_addr_for_window(mb86_fz_target.state_address), &peeked);
		printf("peek STATE (CPU 0x%08x): %d value=0x%08x\n", mb86_cpu_addr_for_window(mb86_fz_target.state_address), ret, peeked);
		if (!ret && (peeked >> 16) != (state_word >> 16)) {
			printf("peek STATE high half differs from the window read\n");
			ret = -EIO;
		}
	}
	{
		int remove_ret = mb86_prog_remove(&bridge);

		printf("prog_remove: %d\n", remove_ret);
		if (remove_ret) {
			fprintf(stderr, "restore failed; replug the device\n");
			rc = 2;
			goto out_release;
		}
		installed = 0;
		if (ret)
			goto out_release;
	}
	/* 4. 復元後の照合 (原状に戻っていること) */
	ret = mb86_check_fresh(&bridge, &mb86_fz_target);
	printf("check_fresh after restore: %d\n", ret);
	if (!ret)
		rc = 0;

out_release:
	if (installed) {
		int remove_ret = mb86_prog_remove(&bridge);

		printf("prog_remove (cleanup): %d\n", remove_ret);
		if (remove_ret)
			rc = 2;
	}
	libusb_release_interface(handle, 0);
out_close:
	libusb_close(handle);
out:
	libusb_exit(NULL);
	return rc;
}
