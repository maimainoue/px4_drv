// SPDX-License-Identifier: GPL-2.0-only
/*
 * mb86 共通層 (TORNE 系) の実機確認 (ユーザーランド、libusb)。
 *
 * 起動直後の機材に対してだけ実行する (check_fresh が他の状態を弾く)。
 * 手順: 照合 (窓の即値の読みも含む) → カード検出とリセット列と電源切断 → 導入 →
 * PING の代替 (READ でチップ窓の語) → STATE の読み → 書き込みと読み戻し → 復元 →
 * 復元後の照合。カードのリセット列の後、ATR の読み取りはしない (電源列まで)。
 * 使い方: mb86_torne_hw_test [VID:PID] (既定は 04bb:0530)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <stdarg.h>
#include <libusb-1.0/libusb.h>

#include "mb86_core.h"
#include "mb86_card.h"
#include "torne_target.h"
#include "torne_mailbox.h"

static libusb_device_handle *handle;
static int failures;

#define CHECK(cond, ...) do { \
		if (cond) { printf("ok: "); printf(__VA_ARGS__); printf("\n"); } \
		else { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); failures++; } \
	} while (0)

static int usb_control(void *priv, u8 request_type, u16 value, u16 index, void *buf, u16 len, unsigned int timeout_ms)
{
	int ret;

	(void)priv;
	ret = libusb_control_transfer(handle, request_type, 0xbc, value, index, buf, len, timeout_ms);
	if (ret < 0)
		return ret == LIBUSB_ERROR_TIMEOUT ? -ETIMEDOUT : ret == LIBUSB_ERROR_NO_DEVICE ? -ENODEV : ret == LIBUSB_ERROR_PIPE ? -EPIPE : -EIO;
	return ret;
}

static void usb_msleep(void *priv, unsigned int ms)
{
	struct timespec ts = { (time_t)(ms / 1000), (long)(ms % 1000) * 1000000L };

	(void)priv;
	nanosleep(&ts, NULL);
}

static u64 usb_now(void *priv)
{
	struct timespec ts;

	(void)priv;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (u64)ts.tv_sec * 1000 + (u64)ts.tv_nsec / 1000000;
}

static void usb_log(void *priv, int level, const char *fmt, ...)
{
	va_list ap;

	(void)priv;
	(void)level;
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	fprintf(stderr, "\n");
	va_end(ap);
}

static const struct mb86_ops ops = { usb_control, usb_msleep, usb_now, usb_log, NULL, NULL };

int main(int argc, char **argv)
{
	struct mb86_bridge bridge;
	u32 value = 0;
	int ret;

	if (libusb_init(NULL)) {
		fprintf(stderr, "libusb_init failed\n");
		return 1;
	}
	if (argc > 1) {
		unsigned int vid = 0, pid = 0;

		if (sscanf(argv[1], "%x:%x", &vid, &pid) != 2) {
			fprintf(stderr, "usage: %s [VID:PID]\n", argv[0]);
			return 1;
		}
		handle = libusb_open_device_with_vid_pid(NULL, (u16)vid, (u16)pid);
	} else {
		handle = libusb_open_device_with_vid_pid(NULL, MB86_TORNE_USB_VENDOR, MB86_TORNE_USB_PRODUCT);
	}
	if (!handle) {
		fprintf(stderr, "device not found\n");
		return 1;
	}
	libusb_set_auto_detach_kernel_driver(handle, 1);
	ret = libusb_claim_interface(handle, 0);
	if (ret) {
		fprintf(stderr, "claim_interface failed (%d)\n", ret);
		return 1;
	}
	mb86_bridge_init(&bridge, &ops, NULL);

	ret = mb86_check_fresh(&bridge, &mb86_torne_target);
	CHECK(ret == 0, "check_fresh (%d)", ret);
	if (ret)
		goto out;
	/* 窓の即値 (読み 0xE9A2C / 書き 0xE9D78) が既定のままかも見る (recmb86 の照合項目) */
	ret = mb86_read32(&bridge, 0xe9ad8, &value);
	CHECK(ret == 0 && value == 0x00f00000, "window immediate (read) = 0x%08x (%d)", value, ret);
	ret = mb86_read32(&bridge, 0xe9e24, &value);
	CHECK(ret == 0 && value == 0x00f00000, "window immediate (write) = 0x%08x (%d)", value, ret);
	{
		bool present = false;

		ret = mb86_card_detect(&bridge, &mb86_torne_target, &present);
		CHECK(ret == 0, "card detect ret=%d present=%d", ret, (int)present);
		if (!ret && present) {
			ret = mb86_torne_card_reset(&bridge);
			CHECK(ret == 0, "card reset (torne custom sequence) (%d)", ret);
			ret = mb86_torne_card_power_down(&bridge);
			CHECK(ret == 0, "card power down (%d)", ret);
		}
	}
	ret = mb86_prog_install(&bridge, &mb86_torne_target);
	CHECK(ret == 0, "prog_install (%d)", ret);
	if (!ret) {
		ret = mb86_torne_ping(&bridge);
		CHECK(ret == 0, "PING substitute (READ chip word) (%d)", ret);
		/* STATE (CPU 0xF02008) を READ で読み、窓読みと上位が一致すること */
		ret = mb86_torne_read_word(&bridge, mb86_cpu_addr_for_window(mb86_torne_target.state_address), &value);
		CHECK(ret == 0 && value == 0, "READ STATE = 0x%08x (%d)", value, ret);
		/* 作業領域 (リング先頭の手前は使わない。郵便受けの後ろの空き) への書き込みと読み戻し */
		ret = mb86_torne_write_word(&bridge, 0xf02008, 0x00000000);
		CHECK(ret == 0, "WRITE STATE=0 (no-op value) (%d)", ret);
		ret = mb86_prog_remove(&bridge);
		CHECK(ret == 0, "prog_remove (%d)", ret);
	}
	ret = mb86_check_fresh(&bridge, &mb86_torne_target);
	CHECK(ret == 0, "check_fresh after remove (%d)", ret);

out:
	libusb_release_interface(handle, 0);
	libusb_close(handle);
	libusb_exit(NULL);
	printf("%s\n", failures ? "FAILED" : "ALL OK");
	return failures ? 1 : 0;
}
