// SPDX-License-Identifier: GPL-2.0-only
/*
 * mb86 共通層 (DT295 系) の実機確認 (ユーザーランド、libusb)。
 *
 * 起動直後の機材に対してだけ実行する (check_fresh が他の状態を弾く)。
 * 手順: 照合 → カード検出とリセット列と電源切断 → 導入 → PING → MEMTEST (読み戻し値) →
 * 復元 → 復元後の照合。カードのリセット列の後、ATR の読み取りはしない
 * (ATR と T=1 は上位の層の仕事で、ここでは電源列までを確認する)。
 * 使い方: mb86_dt295_hw_test [VID:PID] (既定は 06b8:103b、06b8:105c、06b8:103a の順に探す)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <stdarg.h>
#include <libusb-1.0/libusb.h>

#include "mb86_core.h"
#include "mb86_card.h"
#include "dt295_target.h"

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
	static const u16 products[] = { 0x103b, 0x105c, 0x103a };
	struct mb86_bridge bridge;
	unsigned int i;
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
		for (i = 0; i < sizeof(products) / sizeof(products[0]) && !handle; ++i)
			handle = libusb_open_device_with_vid_pid(NULL, MB86_DT295_USB_VENDOR, products[i]);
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

	ret = mb86_check_fresh(&bridge, &mb86_dt295_target);
	CHECK(ret == 0, "check_fresh (%d)", ret);
	if (ret)
		goto out;
	{
		bool present = false;

		ret = mb86_card_detect(&bridge, &mb86_dt295_target, &present);
		CHECK(ret == 0, "card detect ret=%d present=%d", ret, (int)present);
		if (!ret && present) {
			ret = mb86_card_reset(&bridge, &mb86_dt295_target);
			CHECK(ret == 0, "card reset (17 steps, third from pin words) (%d)", ret);
			ret = mb86_card_power_down(&bridge);
			CHECK(ret == 0, "card power down (%d)", ret);
		}
	}
	ret = mb86_prog_install(&bridge, &mb86_dt295_target);
	CHECK(ret == 0, "prog_install (%d)", ret);
	if (!ret) {
		u8 packet[MB86_PACKET_SIZE], reply[MB86_PACKET_SIZE];

		ret = mb86_ping(&bridge);
		CHECK(ret == 0, "PING via marker OUT (%d)", ret);
		/* DT295 の body に PEEK は無い。代わりに MEMTEST の読み戻し値で往復を確かめる */
		mb86_build_packet(&mb86_dt295_target, 1, MB86_OP_MEMTEST, 0, 0, packet);
		ret = mb86_exchange(&bridge, packet, reply);
		CHECK(ret == 0 && mb86_packet_word(reply, 8) == MB86_STATUS_OK && mb86_packet_word(reply, 24) == 0xdeadbeef,
		      "MEMTEST readback=0x%08x (%d, status=%u)", ret ? 0 : mb86_packet_word(reply, 24), ret,
		      ret ? 0 : mb86_packet_word(reply, 8));
		ret = mb86_prog_remove(&bridge);
		CHECK(ret == 0, "prog_remove (%d)", ret);
	}
	ret = mb86_check_fresh(&bridge, &mb86_dt295_target);
	CHECK(ret == 0, "check_fresh after remove (%d)", ret);

out:
	libusb_release_interface(handle, 0);
	libusb_close(handle);
	libusb_exit(NULL);
	printf("%s\n", failures ? "FAILED" : "ALL OK");
	return failures ? 1 : 0;
}
