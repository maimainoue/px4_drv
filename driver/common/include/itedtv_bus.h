// SPDX-License-Identifier: GPL-2.0-only
/*
 * ITE IT930x bus driver definitions (itedtv_bus.h)
 *
 * Copyright (c) 2018-2021 nns779
 */

#ifndef __ITEDTV_BUS_H__
#define __ITEDTV_BUS_H__

#if defined(_WIN32) || defined(_WIN64)
#include <stdint.h>
#endif

#if defined(__linux__) && !defined(PX4_USERLAND)
#include <linux/device.h>
#include <linux/usb.h>
#elif defined(__APPLE__) || defined(PX4_USERLAND)
#include "misc_posix.h"
#include "libusb_compat.h"
#elif defined(_WIN32) || defined(_WIN64)
#include "misc_win.h"
#include "winusb_compat.h"
#endif

enum itedtv_bus_type {
	ITEDTV_BUS_NONE = 0,
	ITEDTV_BUS_USB,
};

/*
 * macOS の libusb 転送層は、受信中に全転送を失った時点で buf == NULL、len == 0 として
 * 1回だけ呼ぶ。handler は buf を参照せず、受信を続けられないことを上位へ伝えて戻る。
 * WinUSB は fail_on_error の指定時に異常を同じ方法で通知する。Linux は NULL を渡さない。
 */
typedef int (*itedtv_bus_stream_handler_t)(void *context, void *buf, u32 len);

struct itedtv_bus;

struct itedtv_bus_operations {
	int (*ctrl_tx)(struct itedtv_bus *bus, void *buf, int len);
	int (*ctrl_rx)(struct itedtv_bus *bus, void *buf, int *len);
	int (*stream_rx)(struct itedtv_bus *bus,
			 void *buf, int *len,
			 int timeout);
	int (*start_streaming)(struct itedtv_bus *bus,
			       itedtv_bus_stream_handler_t stream_handler,
			       void *context);
	int (*stop_streaming)(struct itedtv_bus *bus);
};

struct itedtv_bus {
	struct device *dev;
	enum itedtv_bus_type type;
	union {
		struct {
			struct usb_device *dev;
			int ctrl_timeout;
			int max_bulk_size;
			struct {
				u32 urb_buffer_size;
				u32 urb_num;
				/* 0 は既存機種の 0x84。別機種は USB descriptor の値を指定する。 */
				u8 endpoint;
				/* T230C はFX2の受信overflowを避けるため有効化する。IT930xの転送長は従来どおり、Sianoの0x2000 byteは512 byte境界のままにする。 */
				bool align_stream_buffer_to_packet_size;
				bool fail_on_error;
				/* WinUSB worker がread完了を処理した間隔を診断する。通常は無効。 */
				bool measure_stream_timing;
				bool no_dma;	/* Linux 版で使用する。 */
				/*
				 * 0 でないとき、isochronous 転送で受ける (T2hybrid)。1 回の転送のパケット数と、1 パケットの長さ。
				 * urb_buffer_size は使わず、iso_packets * iso_packet_size を 1 回の転送の長さにする。
				 * 完了した転送から、データのあるパケットだけを詰めて、stream_handler へ渡す。
				 * libusb 版 (macOS と Linux のユーザー空間) と WinUSB 版が対応する。
				 */
				u32 iso_packets;
				u32 iso_packet_size;
				/*
				 * isochronous 転送で、状態が異常なパケットを捨てた位置で呼ぶ。stream_handler へ渡す TS は、
				 * 欠落の前後で連続しないため、受け側は端数と同期の状態を捨てる。NULL のときは通知しない。
				 * stream_handler と同じスレッドから、同じ context で呼ばれる。
				 */
				void (*iso_gap_handler)(void *context);
				bool no_raw_io;	/* Windows の WinUSB 版で使用する。 */
			} streaming;
			void *priv;
		} usb;
	};
	struct itedtv_bus_operations ops;
};

#if defined(_WIN32) || defined(_WIN64)
/* WinUSB のオーバーラップ TS 読み出しに関する前回取得以降のカウンター。 */
struct itedtv_usb_stream_stats {
	uint64_t completed_reads;
	uint64_t completed_bytes;
	uint64_t short_reads;
	uint64_t short_bytes;
	uint64_t read_errors;
	uint64_t read_timeouts;
	uint64_t submit_errors;
	uint64_t wait_timeouts;
	uint64_t wait_errors;
	uint64_t max_worker_observed_completion_interval_us;
	uint32_t last_error;
};
#endif

#ifdef __cplusplus
extern "C" {
#endif
int itedtv_bus_init(struct itedtv_bus *bus);
int itedtv_bus_term(struct itedtv_bus *bus);
#if defined(_WIN32) || defined(_WIN64)
/* 前回の呼び出し以降のカウンターを読み出して初期化する。 */
int itedtv_bus_take_usb_stream_stats(struct itedtv_bus *bus,
				     struct itedtv_usb_stream_stats *stats);
#endif
#ifdef __cplusplus
}
#endif

static inline int itedtv_bus_ctrl_tx(struct itedtv_bus *bus,
				     void *buf, int len)
{
	if (!bus || !bus->ops.ctrl_tx)
		return -EINVAL;

	return bus->ops.ctrl_tx(bus, buf, len);
}

static inline int itedtv_bus_ctrl_rx(struct itedtv_bus *bus,
				     void *buf, int *len)
{
	if (!bus || !bus->ops.ctrl_rx)
		return -EINVAL;

	return bus->ops.ctrl_rx(bus, buf, len);
}

static inline int itedtv_bus_stream_rx(struct itedtv_bus *bus,
				       void *buf, int *len,
				       int timeout)
{
	if (!bus || !bus->ops.stream_rx)
		return -EINVAL;

	return bus->ops.stream_rx(bus, buf, len, timeout);
}

static inline int itedtv_bus_start_streaming(struct itedtv_bus *bus,
					     itedtv_bus_stream_handler_t stream_handler,
					     void *context)
{
	if (!bus || !bus->ops.start_streaming)
		return -EINVAL;

	return bus->ops.start_streaming(bus, stream_handler, context);
}

static inline int itedtv_bus_stop_streaming(struct itedtv_bus *bus)
{
	if (!bus || !bus->ops.stop_streaming)
		return -EINVAL;

	return bus->ops.stop_streaming(bus);
}

/*
 * isochronous 転送の完了後、詰めたデータを欠落の位置で分けて stream_handler へ渡す。
 * gaps は、異常なパケットを捨てた位置 (詰めた後のバイト位置、昇順) で、ngaps 個。
 * 欠落の位置では、データを渡さずに gap_handler を呼ぶ。0 以外を返した stream_handler があれば、その値を返して中断する。
 */
#define ITEDTV_BUS_ISO_MAX_GAPS 256

static inline int itedtv_bus_deliver_iso(itedtv_bus_stream_handler_t stream_handler,
					 void (*gap_handler)(void *context), void *context,
					 unsigned char *base, size_t total,
					 const u32 *gaps, u32 ngaps)
{
	size_t pos = 0;
	u32 i;
	int ret;

	for (i = 0; i < ngaps; i++) {
		if (gaps[i] > pos) {
			ret = stream_handler(context, base + pos, (u32)(gaps[i] - pos));
			if (ret)
				return ret;
			pos = gaps[i];
		}
		if (gap_handler)
			gap_handler(context);
	}
	if (total > pos)
		return stream_handler(context, base + pos, (u32)(total - pos));
	return 0;
}

#endif
