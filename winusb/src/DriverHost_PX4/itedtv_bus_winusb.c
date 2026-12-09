// itedev_bus_winusb.c

#if !defined(_WIN32) && !defined(_WIN64)
#error Unsupported platform.
#endif

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <errno.h>
#include <process.h>

#include <windows.h>
#include <winusb.h>

#ifndef USBD_SUCCESS
/* USBD_STATUS は、負の値 (上位ビットが立つ) が失敗。 */
#define USBD_SUCCESS(Status) ((LONG)(Status) >= 0)
#endif

#include "itedtv_bus.h"
#include "usb_history.h"

struct itedtv_usb_context;

struct itedtv_usb_work {
	struct itedtv_usb_context *ctx;
	OVERLAPPED ol;
	void *buffer;
	size_t size;
	bool can_submit;
};

struct itedtv_usb_context {
	CRITICAL_SECTION lock;
	HANDLE ctrl_event[2];
	struct itedtv_bus *bus;
	itedtv_bus_stream_handler_t stream_handler;
	void *ctx;
	uint32_t num_urb;
	bool no_raw_io;
	uint32_t num_works;
	struct itedtv_usb_work *works;
	LONG streaming;
	HANDLE worker_thread;
	HANDLE startup_event;
	LONG startup_result;
	volatile LONG64 completed_reads;
	volatile LONG64 completed_bytes;
	volatile LONG64 short_reads;
	volatile LONG64 short_bytes;
	volatile LONG64 read_errors;
	volatile LONG64 read_timeouts;
	volatile LONG64 submit_errors;
	volatile LONG64 wait_timeouts;
	volatile LONG64 wait_errors;
	volatile LONG64 max_completion_interval_us;
	volatile LONG last_error;
	/* isochronous (T2hybrid)。1 つの大きなバッファーを登録し、転送ごとにその一部を読む。 */
	bool iso;
	uint32_t iso_packets;
	uint32_t iso_packet_size;
	WINUSB_ISOCH_BUFFER_HANDLE iso_handle;
	void *iso_buffer;
	size_t iso_buffer_size;
	USBD_ISO_PACKET_DESCRIPTOR *iso_desc;
	/*
	 * Abort の後も完了しない転送が残った。完了するまでドライバーが OVERLAPPED とバッファーを参照するため、
	 * 解放せずに手放す (itedtv_usb_clean_iso())。ワーカーが立て、ワーカーの終了後に読む。
	 */
	bool iso_abandoned;
	/* 状態が異常だったパケットの数 */
	volatile LONG64 iso_packet_errors;
};

static void itedtv_usb_record_error(struct itedtv_usb_context *ctx,
				    volatile LONG64 *counter, DWORD error)
{
	InterlockedIncrement64(counter);
	InterlockedExchange(&ctx->last_error, (LONG)error);
}

static void itedtv_usb_record_max(volatile LONG64 *maximum, LONG64 value)
{
	LONG64 current = InterlockedCompareExchange64(maximum, 0, 0);
	while (value > current) {
		LONG64 previous = InterlockedCompareExchange64(maximum, value, current);
		if (previous == current)
			break;
		current = previous;
	}
}

static int winerr_to_errno(struct device *dev)
{
	int ret = 0;

	switch (GetLastError()) {
	case ERROR_SUCCESS:
		ret = 0;
		break;

	case ERROR_INVALID_HANDLE:
		ret = EINVAL;
		break;

	case ERROR_IO_PENDING:
	case ERROR_IO_INCOMPLETE:
		ret = ETIMEDOUT;
		break;

	case ERROR_NOT_ENOUGH_MEMORY:
		ret = ENOMEM;
		break;

	case ERROR_SEM_TIMEOUT:
		ret = ETIMEDOUT;
		break;

	case ERROR_BAD_COMMAND:
		ret = EIO;
		break;

	default:
		dev_err(dev, "winusb unknown error: 0x%08x\n", GetLastError());
		ret = EINVAL;
		break;
	}

	return ret;
}

static int itedtv_usb_ctrl_tx(struct itedtv_bus *bus, void *buf, int len)
{
	int ret = 0;
	struct usb_device *dev = bus->usb.dev;
	struct itedtv_usb_context *ctx = bus->usb.priv;
	ULONG rlen = 0;
	OVERLAPPED ol;

	if (!buf || !len)
		return -EINVAL;

	ol.hEvent = ctx->ctrl_event[0];
	ResetEvent(ol.hEvent);

	/* Endpoint 0x02: Host->Device bulk endpoint for controlling the device */
	if (!WinUsb_WritePipe(dev->winusb, 0x02, buf, len, NULL, &ol)) {
		if (GetLastError() == ERROR_IO_PENDING)
			WaitForSingleObject(ol.hEvent, bus->usb.ctrl_timeout);
		else
			ret = -winerr_to_errno(bus->dev);
	} else {
		dev_dbg(bus->dev, "itedtv_usb_ctrl_tx: WinUsb_WritePipe() TRUE\n");
	}

	if (!ret) {
		if (!WinUsb_GetOverlappedResult(dev->winusb, &ol, &rlen, FALSE))
			ret = -winerr_to_errno(bus->dev);
	}
	usb_history_record(USB_HISTORY_BULK, USB_HISTORY_OUT, 0, 0, 0x02,
			   (uint16_t)(len > 0xffff ? 0xffff : len),
			   ret ? ret : (int)rlen, buf, (size_t)len);

	if (ret) {
		WinUsb_AbortPipe(dev->winusb, 0x02);
		usb_history_dump();
	}

	return ret;
}

static int itedtv_usb_ctrl_rx(struct itedtv_bus *bus, void *buf, int *len)
{
	int ret = 0;
	struct usb_device *dev = bus->usb.dev;
	struct itedtv_usb_context *ctx = bus->usb.priv;
	ULONG rlen = 0;
	OVERLAPPED ol;

	if (!buf || !len || !*len)
		return -EINVAL;

	ol.hEvent = ctx->ctrl_event[1];
	ResetEvent(ol.hEvent);

	/* Endpoint 0x81: Device->Host bulk endpoint for controlling the device */
	if (!WinUsb_ReadPipe(dev->winusb, 0x81, buf, *len, NULL, &ol)) {
		if (GetLastError() == ERROR_IO_PENDING)
			WaitForSingleObject(ol.hEvent, bus->usb.ctrl_timeout);
		else
			ret = -winerr_to_errno(bus->dev);
	} else {
		dev_dbg(bus->dev, "itedtv_usb_ctrl_rx: WinUsb_ReadPipe() TRUE\n");
	}

	if (!ret) {
		if (!WinUsb_GetOverlappedResult(dev->winusb, &ol, &rlen, FALSE))
			ret = -winerr_to_errno(bus->dev);
	}
	usb_history_record(USB_HISTORY_BULK, USB_HISTORY_IN, 0, 0, 0x81,
			   (uint16_t)(*len > 0xffff ? 0xffff : *len),
			   ret ? ret : (int)rlen, buf, ret ? 0 : (size_t)rlen);

	if (ret) {
		WinUsb_AbortPipe(dev->winusb, 0x81);
		*len = -1;
		usb_history_dump();
	} else {
		*len = rlen;
	}

	return ret;
}

static int itedtv_usb_stream_rx(struct itedtv_bus *bus, void *buf, int *len, int timeout)
{
	int ret = 0;
	struct usb_device *dev = bus->usb.dev;
	ULONG rlen = 0;
	OVERLAPPED ol;

	if (!buf || !len || !*len)
		return -EINVAL;

	ol.hEvent = CreateEventW(NULL, FALSE, FALSE, NULL);
	if (!ol.hEvent) {
		*len = 0;
		return -winerr_to_errno(bus->dev);
	}

	/* Device->Host bulk endpoint for receiving TS from the device. */
	if (!WinUsb_ReadPipe(dev->winusb, (bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84), buf, *len, NULL, &ol)) {
		if (GetLastError() == ERROR_IO_PENDING)
			WaitForSingleObject(ol.hEvent, timeout);
		else
			ret = -winerr_to_errno(bus->dev);
	} else {
		dev_dbg(bus->dev, "itedtv_usb_stream_rx: WinUsb_ReadPipe() TRUE\n");
	}

	if (!ret) {
		if (!WinUsb_GetOverlappedResult(dev->winusb, &ol, &rlen, FALSE))
			ret = -winerr_to_errno(bus->dev);
	}

	if (ret) {
		WinUsb_AbortPipe(dev->winusb, (bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84));
		*len = -1;
	} else {
		*len = rlen;
	}

	CloseHandle(ol.hEvent);
	return ret;
}

static int itedtv_usb_alloc_work_buffers(struct itedtv_usb_context *ctx, uint32_t buf_size)
{
	uint32_t i;
	struct itedtv_bus *bus = ctx->bus;
	struct usb_device *dev = bus->usb.dev;
	uint32_t num = ctx->num_works;
	struct itedtv_usb_work *works = ctx->works;

	if (!works)
		return -EINVAL;

	for (i = 0; i < num; i++) {
		void *p;

		works[i].ctx = ctx;

		if (!works[i].ol.hEvent) {
			works[i].ol.hEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
			if (!works[i].ol.hEvent) {
				dev_err(bus->dev, "itedtv_usb_alloc_work_buffers: CreateEventW() failed. (i: %u)\n", i);
				break;
			}
		}

		if (works[i].buffer && works[i].size != buf_size) {
			VirtualFree(works[i].buffer, 0, MEM_RELEASE);
			works[i].buffer = NULL;
		}

		if (!works[i].buffer) {
			p = VirtualAlloc(NULL, buf_size, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
			if (!p) {
				dev_err(bus->dev, "itedtv_usb_alloc_work_buffers: VirtualAlloc() failed. (i: %u)\n", i);
				CloseHandle(works[i].ol.hEvent);
				works[i].ol.hEvent = NULL;
				break;
			}

			dev_dbg(bus->dev, "itedtv_usb_alloc_work_buffers: p: %p, buf_size: %u\n", p, buf_size);

			works[i].buffer = p;
			works[i].size = buf_size;
		}

		works[i].can_submit = true;
	}

	ctx->num_urb = i;

	if (!i)
		return -ENOMEM;

	return 0;
}

static void itedtv_usb_free_work_buffers(struct itedtv_usb_context *ctx)
{
	uint32_t i;
	struct usb_device *dev = ctx->bus->usb.dev;
	uint32_t num = ctx->num_works;
	struct itedtv_usb_work *works = ctx->works;

	if (!works)
		return;

	for (i = 0; i < num; i++) {
		if (works[i].ol.hEvent) {
			CloseHandle(works[i].ol.hEvent);
			works[i].ol.hEvent = NULL;
		}

		if (works[i].buffer) {
			VirtualFree(works[i].buffer, 0, MEM_RELEASE);
			works[i].buffer = NULL;
		}

		works[i].size = 0;
		works[i].can_submit = false;
	}

	ctx->num_urb = 0;

	return;
}

static void itedtv_usb_clean_context(struct itedtv_usb_context *ctx)
{
	if (ctx->works) {
		itedtv_usb_free_work_buffers(ctx);
		free(ctx->works);
	}

	ctx->stream_handler = NULL;
	ctx->ctx = NULL;
	ctx->num_urb = 0;
	ctx->num_works = 0;
	ctx->works = NULL;
}

unsigned __stdcall itedtv_winusb_worker(void *arg)
{
	struct itedtv_usb_context *ctx = arg;
	struct itedtv_bus *bus = ctx->bus;
	uint32_t i, num, next_idx = 0;
	struct itedtv_usb_work *works;
	WINUSB_INTERFACE_HANDLE winusb;
	UCHAR raw_io;
	int startup_result = 0;
	LARGE_INTEGER qpc_frequency = { 0 };
	LARGE_INTEGER previous_completion = { 0 };
	BOOL have_previous_completion = FALSE;

	dev_dbg(bus->dev, "itedtv_winusb_worker: start\n");

	num = ctx->num_urb;
	works = ctx->works;
	winusb = bus->usb.dev->winusb;
	raw_io = (ctx->no_raw_io) ? 0 : 1;
	if (bus->usb.streaming.measure_stream_timing)
		QueryPerformanceFrequency(&qpc_frequency);

	if (!WinUsb_SetPipePolicy(winusb, (bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84), RAW_IO, sizeof(raw_io), &raw_io)) {
		startup_result = -winerr_to_errno(bus->dev);
		dev_err(bus->dev, "itedtv_winusb_worker: WinUsb_SetPipePolicy(RAW_IO, %u) failed.\n", raw_io);
		goto startup_failed;
	}

	for (i = 0; i < num; i++) {
		if (!works[i].can_submit)
			continue;

		works[i].can_submit = false;
		ResetEvent(works[i].ol.hEvent);

		if (WinUsb_ReadPipe(winusb, (bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84), works[i].buffer, (ULONG)works[i].size, NULL, &works[i].ol))
			continue;

		if (GetLastError() == ERROR_IO_PENDING)
			continue;

		{
			DWORD error = GetLastError();
			itedtv_usb_record_error(ctx, &ctx->submit_errors, error);
			SetLastError(error);
			startup_result = -winerr_to_errno(bus->dev);
			dev_err(bus->dev, "itedtv_winusb_worker: WinUsb_ReadPipe() 1 failed. (%u, %u)\n", i, error);
		}
		works[i].can_submit = true;

		if (bus->usb.streaming.fail_on_error)
			goto startup_failed;
		num = i;
		break;
	}

	dev_dbg(bus->dev, "itedtv_winusb_worker: num: %u\n", num);
	if (!num)
		goto startup_failed;

	InterlockedExchange(&ctx->startup_result, 0);
	SetEvent(ctx->startup_event);

	while (ctx->streaming) {
		uint32_t idx = next_idx;
		DWORD ret, rlen = 0;
		struct itedtv_usb_work *work = &works[idx];

		if (work->can_submit) {
			dev_dbg(bus->dev, "itedtv_winusb_worker: can_submit %u\n", idx);
			for (i = (idx + 1) % num; i != idx; i = (i + 1) % num) {
				if (!works[i].can_submit)
					break;
			}
			if (i == idx)
				break;

			idx = i;
			work = &works[idx];
		}

		ret = WaitForSingleObject(work->ol.hEvent, 500);
		if (bus->usb.streaming.fail_on_error && !ctx->streaming)
			break;
		if (ret == WAIT_TIMEOUT) {
			InterlockedIncrement64(&ctx->wait_timeouts);
			dev_dbg(bus->dev, "itedtv_winusb_worker: timeout %u\n", idx);
			continue;
		} else if (ret == WAIT_FAILED) {
			itedtv_usb_record_error(ctx, &ctx->wait_errors, GetLastError());
			if (bus->usb.streaming.fail_on_error)
				ctx->stream_handler(ctx->ctx, NULL, 0);
			break;
		}

		if (WinUsb_GetOverlappedResult(winusb, &work->ol, &rlen, TRUE)) {
			LARGE_INTEGER completion_time = { 0 };
			/* worker が完了イベントを処理した時刻の間隔を測る。USB stack 内の完了時刻そのものではない。 */
			if (bus->usb.streaming.measure_stream_timing &&
			    qpc_frequency.QuadPart > 0 && QueryPerformanceCounter(&completion_time)) {
				if (have_previous_completion && completion_time.QuadPart >= previous_completion.QuadPart) {
					const LONG64 interval_us = (LONG64)((completion_time.QuadPart -
						previous_completion.QuadPart) * 1000000LL / qpc_frequency.QuadPart);
					itedtv_usb_record_max(&ctx->max_completion_interval_us, interval_us);
				}
				previous_completion = completion_time;
				have_previous_completion = TRUE;
			}
			InterlockedIncrement64(&ctx->completed_reads);
			InterlockedExchangeAdd64(&ctx->completed_bytes, (LONG64)rlen);
			if ((size_t)rlen < work->size) {
				InterlockedIncrement64(&ctx->short_reads);
				InterlockedExchangeAdd64(&ctx->short_bytes, (LONG64)(work->size - rlen));
			}
			int handler_ret = ctx->stream_handler(ctx->ctx, work->buffer, rlen);
			if (handler_ret && bus->usb.streaming.fail_on_error) {
				work->can_submit = true;
				ctx->stream_handler(ctx->ctx, NULL, 0);
				break;
			}
		} else {
			DWORD error = GetLastError();
			InterlockedIncrement64(&ctx->read_errors);
			InterlockedExchange(&ctx->last_error, (LONG)error);
			if (error == ERROR_SEM_TIMEOUT)
				InterlockedIncrement64(&ctx->read_timeouts);
			if (bus->usb.streaming.fail_on_error && error != ERROR_SEM_TIMEOUT) {
				work->can_submit = true;
				ctx->stream_handler(ctx->ctx, NULL, 0);
				break;
			}
		}

		next_idx = (idx + 1) % num;
		ResetEvent(work->ol.hEvent);

		if (WinUsb_ReadPipe(winusb, (bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84), work->buffer, (ULONG)work->size, NULL, &work->ol))
			continue;

		if (GetLastError() == ERROR_IO_PENDING)
			continue;

		{
			DWORD error = GetLastError();
			itedtv_usb_record_error(ctx, &ctx->submit_errors, error);
			dev_err(bus->dev, "itedtv_winusb_worker: WinUsb_ReadPipe() 2 failed. (%u, %u)\n", idx, error);
		}
		work->can_submit = true;
		if (bus->usb.streaming.fail_on_error) {
			ctx->stream_handler(ctx->ctx, NULL, 0);
			break;
		}
	}

	WinUsb_AbortPipe(winusb, (bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84));
	if (bus->usb.streaming.fail_on_error) {
		/* Abort 後も完了を回収してから OVERLAPPED とバッファーを解放する。 */
		for (i = 0; i < ctx->num_urb; i++) {
			ULONG transferred;
			if (!works[i].can_submit)
				WinUsb_GetOverlappedResult(winusb, &works[i].ol, &transferred, TRUE);
		}
	}

	if (raw_io) {
		raw_io = 0;
		WinUsb_SetPipePolicy(winusb, (bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84), RAW_IO, sizeof(raw_io), &raw_io);
	}

	goto exit;

startup_failed:
	if (bus->usb.streaming.fail_on_error) {
		WinUsb_AbortPipe(winusb, (bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84));
		for (i = 0; i < ctx->num_urb; i++) {
			ULONG transferred;
			if (!works[i].can_submit)
				WinUsb_GetOverlappedResult(winusb, &works[i].ol, &transferred, TRUE);
		}
	}
	InterlockedExchange(&ctx->streaming, 0);
	InterlockedExchange(&ctx->startup_result, startup_result ? startup_result : -EIO);
	SetEvent(ctx->startup_event);
	if (raw_io) {
		raw_io = 0;
		WinUsb_SetPipePolicy(winusb, (bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84), RAW_IO, sizeof(raw_io), &raw_io);
	}

exit:
	dev_dbg(bus->dev, "itedtv_winusb_worker: exit\n");
	return 0;
}


/*
 * isochronous 転送の完了後、データのあるパケットだけを、その転送の領域の先頭へ詰める。長さは詰めた後の合計。
 * パケットの位置は、パケットの長さの固定の間隔 (iso_packet_size) とする。状態が異常なパケットは捨てる。
 */
static size_t itedtv_usb_iso_compact(struct itedtv_usb_context *ctx, uint32_t index, uint32_t *gaps, uint32_t *ngaps)
{
	const uint32_t packets = ctx->iso_packets;
	const uint32_t packet_size = ctx->iso_packet_size;
	unsigned char *base = (unsigned char *)ctx->iso_buffer + (size_t)index * packets * packet_size;
	USBD_ISO_PACKET_DESCRIPTOR *desc = ctx->iso_desc + (size_t)index * packets;
	size_t out = 0;

	*ngaps = 0;
	for (uint32_t i = 0; i < packets; i++) {
		if (!USBD_SUCCESS(desc[i].Status)) {
			InterlockedIncrement64(&ctx->iso_packet_errors);
			/* 捨てたパケットの前後は、バイト列として連続しない。位置を記録して、受け側の同期を切る。 */
			if (*ngaps < ITEDTV_BUS_ISO_MAX_GAPS && (!*ngaps || gaps[*ngaps - 1] != out))
				gaps[(*ngaps)++] = (uint32_t)out;
		} else if (desc[i].Length) {
			size_t len = desc[i].Length > packet_size ? packet_size : desc[i].Length;
			if (out != (size_t)i * packet_size)
				memmove(base + out, base + (size_t)i * packet_size, len);
			out += len;
		}
	}
	return out;
}

#define ITEDTV_ISO_REAP_TIMEOUT_MS 1000

/* 絶対期限 (GetTickCount64 の値) までの残り時間。期限を過ぎていれば 0 (待たずに状態だけを確かめる)。 */
static DWORD itedtv_usb_remaining_ms(ULONGLONG deadline)
{
	const ULONGLONG now = GetTickCount64();

	return now >= deadline ? 0 : (DWORD)(deadline - now);
}

static void itedtv_usb_iso_reap(struct itedtv_usb_context *ctx, struct itedtv_usb_work *works, uint32_t num,
				WINUSB_INTERFACE_HANDLE winusb);

static BOOL itedtv_usb_iso_submit(struct itedtv_usb_context *ctx, uint32_t index, BOOL continue_stream)
{
	const uint32_t packets = ctx->iso_packets;
	const uint32_t transfer_size = packets * ctx->iso_packet_size;
	USBD_ISO_PACKET_DESCRIPTOR *desc = ctx->iso_desc + (size_t)index * packets;

	for (uint32_t i = 0; i < packets; i++) {
		desc[i].Offset = i * ctx->iso_packet_size;
		desc[i].Length = 0;
		desc[i].Status = 0;
	}
	ResetEvent(ctx->works[index].ol.hEvent);
	return WinUsb_ReadIsochPipeAsap(ctx->iso_handle, index * transfer_size, transfer_size, continue_stream,
					packets, desc, &ctx->works[index].ol);
}

static unsigned __stdcall itedtv_winusb_iso_worker(void *arg)
{
	struct itedtv_usb_context *ctx = arg;
	struct itedtv_bus *bus = ctx->bus;
	struct itedtv_usb_work *works = ctx->works;
	WINUSB_INTERFACE_HANDLE winusb = bus->usb.dev->winusb;
	const UCHAR endpoint = bus->usb.streaming.endpoint;
	const uint32_t num = ctx->num_urb;
	const uint32_t transfer_size = ctx->iso_packets * ctx->iso_packet_size;
	uint32_t i, next_idx = 0;
	int startup_result = 0;

	dev_dbg(bus->dev, "itedtv_winusb_iso_worker: start\n");

	/* 最初の転送だけ、すぐに始める。以後の転送は、前の転送の続きとして、間を空けずに予約する。 */
	for (i = 0; i < num; i++) {
		works[i].can_submit = false;
		if (itedtv_usb_iso_submit(ctx, i, i ? TRUE : FALSE) || GetLastError() == ERROR_IO_PENDING)
			continue;
		{
			DWORD error = GetLastError();
			itedtv_usb_record_error(ctx, &ctx->submit_errors, error);
			SetLastError(error);
			startup_result = -winerr_to_errno(bus->dev);
			dev_err(bus->dev, "itedtv_winusb_iso_worker: WinUsb_ReadIsochPipeAsap() failed. (%u, %u)\n", i, error);
		}
		works[i].can_submit = true;
		goto startup_failed;
	}

	InterlockedExchange(&ctx->startup_result, 0);
	SetEvent(ctx->startup_event);

	while (ctx->streaming) {
		uint32_t idx = next_idx;
		struct itedtv_usb_work *work = &works[idx];
		DWORD ret, rlen = 0;

		ret = WaitForSingleObject(work->ol.hEvent, 500);
		if (!ctx->streaming)
			break;
		if (ret == WAIT_TIMEOUT) {
			InterlockedIncrement64(&ctx->wait_timeouts);
			continue;
		} else if (ret == WAIT_FAILED) {
			itedtv_usb_record_error(ctx, &ctx->wait_errors, GetLastError());
			ctx->stream_handler(ctx->ctx, NULL, 0);
			break;
		}

		if (WinUsb_GetOverlappedResult(winusb, &work->ol, &rlen, TRUE)) {
			uint32_t gaps[ITEDTV_BUS_ISO_MAX_GAPS];
			uint32_t ngaps = 0;
			size_t actual = itedtv_usb_iso_compact(ctx, idx, gaps, &ngaps);

			InterlockedIncrement64(&ctx->completed_reads);
			InterlockedExchangeAdd64(&ctx->completed_bytes, (LONG64)actual);
			if (actual || ngaps) {
				unsigned char *base = (unsigned char *)ctx->iso_buffer + (size_t)idx * transfer_size;
				if (itedtv_bus_deliver_iso(ctx->stream_handler, bus->usb.streaming.iso_gap_handler, ctx->ctx, base,
							   actual, gaps, ngaps) && bus->usb.streaming.fail_on_error) {
					work->can_submit = true;
					ctx->stream_handler(ctx->ctx, NULL, 0);
					break;
				}
			}
		} else {
			DWORD error = GetLastError();

			InterlockedIncrement64(&ctx->read_errors);
			InterlockedExchange(&ctx->last_error, (LONG)error);
			if (bus->usb.streaming.fail_on_error && error != ERROR_SEM_TIMEOUT) {
				work->can_submit = true;
				ctx->stream_handler(ctx->ctx, NULL, 0);
				break;
			}
		}

		next_idx = (idx + 1) % num;
		if (itedtv_usb_iso_submit(ctx, idx, TRUE) || GetLastError() == ERROR_IO_PENDING)
			continue;
		{
			DWORD error = GetLastError();
			itedtv_usb_record_error(ctx, &ctx->submit_errors, error);
			dev_err(bus->dev, "itedtv_winusb_iso_worker: WinUsb_ReadIsochPipeAsap() 2 failed. (%u, %u)\n", idx, error);
		}
		work->can_submit = true;
		ctx->stream_handler(ctx->ctx, NULL, 0);
		break;
	}

	/*
	 * 通常の停止 (streaming が 0) では、予約済みの転送を取り消さず、自然な完了を待つ。isochronous の 1 転送は
	 * 32 マイクロフレーム (4 ミリ秒) で終わる。実行中の isochronous 転送を WinUsb_AbortPipe で取り消すと、
	 * 検証環境 (Proxmox の USB パススルー) では、機器が USB リセットされ、以後の制御転送が ERROR_BAD_COMMAND で
	 * 失敗し続けた。完了しない場合 (機器の消失など) と、受信側の失敗で止める場合だけ、取り消す。
	 */
	if (ctx->streaming) {
		WinUsb_AbortPipe(winusb, endpoint);
	} else {
		/* 完了の待ちは、転送の本数に比例させず、全体で 1000 ms の絶対期限にする */
		const ULONGLONG natural_deadline = GetTickCount64() + ITEDTV_ISO_REAP_TIMEOUT_MS;

		for (i = 0; i < num; i++) {
			if (!works[i].can_submit &&
			    WaitForSingleObject(works[i].ol.hEvent, itedtv_usb_remaining_ms(natural_deadline)) == WAIT_TIMEOUT) {
				WinUsb_AbortPipe(winusb, endpoint);
				break;
			}
		}
	}
	/* 完了を回収してから、OVERLAPPED とバッファーを解放する (回収できなければ、解放せずに手放す)。 */
	itedtv_usb_iso_reap(ctx, works, num, winusb);
	goto exit;

startup_failed:
	WinUsb_AbortPipe(winusb, endpoint);
	itedtv_usb_iso_reap(ctx, works, num, winusb);
	InterlockedExchange(&ctx->streaming, 0);
	InterlockedExchange(&ctx->startup_result, startup_result ? startup_result : -EIO);
	SetEvent(ctx->startup_event);

exit:
	dev_dbg(bus->dev, "itedtv_winusb_iso_worker: exit\n");
	return 0;
}

/*
 * Abort 後の転送を回収する。待ちには、開始時に決めた 1 つの絶対期限を設け、転送の本数によらず、
 * 機器が応答しなくても停止処理を戻す。期限の後も、待ち時間 0 で完了済みの転送は回収する。
 * 期限内に完了しなかった転送がある場合は、そのバッファーを解放できないため、iso_abandoned を立てる。
 */
static void itedtv_usb_iso_reap(struct itedtv_usb_context *ctx, struct itedtv_usb_work *works, uint32_t num,
				WINUSB_INTERFACE_HANDLE winusb)
{
	const ULONGLONG deadline = GetTickCount64() + ITEDTV_ISO_REAP_TIMEOUT_MS;
	uint32_t i;

	for (i = 0; i < num; i++) {
		ULONG transferred;

		if (works[i].can_submit)
			continue;
		if (WaitForSingleObject(works[i].ol.hEvent, itedtv_usb_remaining_ms(deadline)) == WAIT_OBJECT_0)
			WinUsb_GetOverlappedResult(winusb, &works[i].ol, &transferred, FALSE);
		else
			ctx->iso_abandoned = true;
	}
}

/* isochronous の受信を始める。呼び出し側は ctx->lock を持つ。 */
static int itedtv_usb_start_iso_streaming(struct itedtv_bus *bus, struct itedtv_usb_context *ctx)
{
	const uint32_t packets = bus->usb.streaming.iso_packets;
	const uint32_t packet_size = bus->usb.streaming.iso_packet_size;
	const uint32_t num = bus->usb.streaming.urb_num;
	const UCHAR endpoint = bus->usb.streaming.endpoint;
	int ret = 0;
	uint32_t i;

	/*
	 * 転送枠が 1 本だと、完了した転送を再投入するときに他の予約済みの転送がなく、続けて予約できない
	 * (フレームの欠落になる)。常に 2 本以上を予約済みにするため、2 本未満は断る。
	 */
	if (!packet_size || num < 2 || num > 64 || !endpoint || packets > ITEDTV_BUS_ISO_MAX_GAPS || packets > UINT32_MAX / packet_size ||
	    (size_t)packets * packet_size > UINT32_MAX / num)
		return -EINVAL;

	if (ctx->works) {
		itedtv_usb_free_work_buffers(ctx);
		free(ctx->works);
		ctx->works = NULL;
	}
	ctx->num_works = num;
	ctx->works = calloc(num, sizeof(*ctx->works));
	if (!ctx->works)
		return -ENOMEM;
	/* 途中で失敗しても、確保済みのイベントと works を itedtv_usb_clean_iso() が解放できるよう、先に印を付ける。 */
	ctx->iso = true;
	for (i = 0; i < num; i++) {
		ctx->works[i].ctx = ctx;
		ctx->works[i].ol.hEvent = CreateEventW(NULL, TRUE, FALSE, NULL);
		if (!ctx->works[i].ol.hEvent) {
			ret = -ENOMEM;
			goto fail;
		}
		ctx->works[i].can_submit = true;
	}
	ctx->num_urb = num;
	ctx->iso = true;
	ctx->iso_packets = packets;
	ctx->iso_packet_size = packet_size;
	ctx->iso_buffer_size = (size_t)packets * packet_size * num;
	ctx->iso_buffer = VirtualAlloc(NULL, ctx->iso_buffer_size, MEM_COMMIT | MEM_RESERVE, PAGE_READWRITE);
	ctx->iso_desc = calloc((size_t)packets * num, sizeof(*ctx->iso_desc));
	if (!ctx->iso_buffer || !ctx->iso_desc) {
		ret = -ENOMEM;
		goto fail;
	}
	if (!WinUsb_RegisterIsochBuffer(bus->usb.dev->winusb, endpoint, ctx->iso_buffer, (ULONG)ctx->iso_buffer_size,
					&ctx->iso_handle)) {
		ret = -winerr_to_errno(bus->dev);
		dev_err(bus->dev, "itedtv_usb_start_iso_streaming: WinUsb_RegisterIsochBuffer() failed.\n");
		if (!ret)
			ret = -EIO;
		goto fail;
	}

	ctx->startup_event = CreateEventW(NULL, FALSE, FALSE, NULL);
	if (!ctx->startup_event) {
		ret = -winerr_to_errno(bus->dev);
		goto fail;
	}
	InterlockedExchange(&ctx->startup_result, -EIO);
	InterlockedExchange64(&ctx->iso_packet_errors, 0);
	InterlockedExchange(&ctx->streaming, 1);

	ctx->worker_thread = (HANDLE)_beginthreadex(NULL, 0, itedtv_winusb_iso_worker, ctx, 0, NULL);
	if (!ctx->worker_thread) {
		ret = -EAGAIN;
		goto fail;
	}
	if (!SetThreadPriority(ctx->worker_thread, THREAD_PRIORITY_TIME_CRITICAL))
		dev_dbg(bus->dev, "itedtv_usb_start_iso_streaming: SetThreadPriority() failed.\n");

	/* 最初の転送を予約できたことを確認してから、開始を成功として返す。 */
	{
		DWORD wait_result = WaitForSingleObject(ctx->startup_event, bus->usb.ctrl_timeout);
		if (wait_result == WAIT_OBJECT_0)
			ret = InterlockedCompareExchange(&ctx->startup_result, 0, 0);
		else if (wait_result == WAIT_TIMEOUT)
			ret = -ETIMEDOUT;
		else
			ret = -EIO;
	}
	if (ret)
		goto fail;
	CloseHandle(ctx->startup_event);
	ctx->startup_event = NULL;
	return 0;

fail:
	InterlockedExchange(&ctx->streaming, 0);
	if (ctx->worker_thread) {
		WaitForSingleObject(ctx->worker_thread, INFINITE);
		CloseHandle(ctx->worker_thread);
		ctx->worker_thread = NULL;
	}
	if (ctx->startup_event) {
		CloseHandle(ctx->startup_event);
		ctx->startup_event = NULL;
	}
	return ret;
}

/* isochronous の登録とバッファーを解放する。ワーカーが終わった後で呼ぶ。 */
static void itedtv_usb_clean_iso(struct itedtv_usb_context *ctx)
{
	uint32_t i;

	if (!ctx->iso && !ctx->iso_handle && !ctx->iso_buffer)
		return;
	if (ctx->iso_abandoned) {
		/* 完了しない転送が OVERLAPPED、イベント、登録済みバッファーを参照している。解放せずに、参照だけ手放す。 */
		ctx->iso_abandoned = false;
		ctx->iso_handle = NULL;
		ctx->iso_buffer = NULL;
		ctx->iso_desc = NULL;
		ctx->works = NULL;
		ctx->num_urb = 0;
		ctx->num_works = 0;
		ctx->iso = false;
		ctx->iso_buffer_size = 0;
		ctx->stream_handler = NULL;
		ctx->ctx = NULL;
		return;
	}
	if (ctx->iso_handle) {
		WinUsb_UnregisterIsochBuffer(ctx->iso_handle);
		ctx->iso_handle = NULL;
	}
	if (ctx->iso_buffer) {
		VirtualFree(ctx->iso_buffer, 0, MEM_RELEASE);
		ctx->iso_buffer = NULL;
	}
	free(ctx->iso_desc);
	ctx->iso_desc = NULL;
	if (ctx->works) {
		for (i = 0; i < ctx->num_works; i++) {
			if (ctx->works[i].ol.hEvent) {
				CloseHandle(ctx->works[i].ol.hEvent);
				ctx->works[i].ol.hEvent = NULL;
			}
		}
		free(ctx->works);
		ctx->works = NULL;
	}
	ctx->num_urb = 0;
	ctx->num_works = 0;
	ctx->iso = false;
	ctx->iso_buffer_size = 0;
	ctx->stream_handler = NULL;
	ctx->ctx = NULL;
}

static int itedtv_usb_start_streaming(struct itedtv_bus *bus, itedtv_bus_stream_handler_t stream_handler, void *context)
{
	int ret = 0;
	u32 buf_size, requested_buf_size, num;
	struct itedtv_usb_context *ctx = bus->usb.priv;
	struct itedtv_usb_work *works;
	UCHAR endpoint = bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84;

	if (!stream_handler)
		return -EINVAL;

	dev_dbg(bus->dev, "itedtv_usb_start_streaming\n");

	EnterCriticalSection(&ctx->lock);

	ctx->stream_handler = stream_handler;
	ctx->ctx = context;
	ctx->no_raw_io = bus->usb.streaming.no_raw_io;

	if (bus->usb.streaming.iso_packets) {
		ret = itedtv_usb_start_iso_streaming(bus, ctx);
		if (ret)
			itedtv_usb_clean_iso(ctx);
		LeaveCriticalSection(&ctx->lock);
		return ret;
	}

	buf_size = bus->usb.streaming.urb_buffer_size;
	requested_buf_size = buf_size;
	num = bus->usb.streaming.urb_num;

	if (!buf_size || !num || num > 64) {
		ret = -EINVAL;
		goto fail;
	}

	if (!ctx->no_raw_io && (buf_size % bus->usb.max_bulk_size))
		buf_size += bus->usb.max_bulk_size - (buf_size % bus->usb.max_bulk_size);

	dev_dbg(bus->dev,
		"WinUSB stream pipe: endpoint=0x%02x RAW_IO=%u urbs=%u requested_bytes=%u transfer_bytes=%u max_packet=%u\n",
		endpoint, ctx->no_raw_io ? 0U : 1U, num, requested_buf_size, buf_size,
		bus->usb.max_bulk_size);

	if (ctx->works && num != ctx->num_works) {
		itedtv_usb_free_work_buffers(ctx);
		free(ctx->works);
		ctx->works = NULL;
	}

	ctx->num_works = num;

	if (!ctx->works) {
		ctx->works = calloc(ctx->num_works, sizeof(*works));
		if (!ctx->works) {
			ret = -ENOMEM;
			goto fail;
		}
	}

	ret = itedtv_usb_alloc_work_buffers(ctx, buf_size);
	if (!ret && bus->usb.streaming.fail_on_error && ctx->num_urb != num)
		ret = -ENOMEM;
	if (ret)
		goto fail;

	ctx->startup_event = CreateEventW(NULL, FALSE, FALSE, NULL);
	if (!ctx->startup_event) {
		ret = -winerr_to_errno(bus->dev);
		goto fail;
	}
	InterlockedExchange(&ctx->startup_result, -EIO);

	if (!WinUsb_ResetPipe(bus->usb.dev->winusb, (bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84)) &&
	    bus->usb.streaming.fail_on_error) {
		ret = -winerr_to_errno(bus->dev);
		goto fail;
	}
	InterlockedExchange(&ctx->streaming, 1);

	ctx->worker_thread = (HANDLE)_beginthreadex(NULL, 0, itedtv_winusb_worker, ctx, 0, NULL);
	if (!ctx->worker_thread) {
		ret = -EAGAIN;
		dev_err(bus->dev, "itedtv_usb_start_streaming: _beginthreadex() failed.\n");
		goto fail;
	}

	if (!SetThreadPriority(ctx->worker_thread, THREAD_PRIORITY_TIME_CRITICAL))
		dev_dbg(bus->dev, "itedtv_usb_start_streaming: SetThreadPriority(THREAD_PRIORITY_TIME_CRITICAL) failed.\n");

	/* 最初の USB 転送を投入できたことを確認してから受信開始を成功として返す */
	{
		DWORD wait_result = WaitForSingleObject(ctx->startup_event, bus->usb.ctrl_timeout);
		if (wait_result == WAIT_OBJECT_0)
			ret = InterlockedCompareExchange(&ctx->startup_result, 0, 0);
		else if (wait_result == WAIT_TIMEOUT)
			ret = -ETIMEDOUT;
		else
			ret = -EIO;
	}
	if (ret)
		goto fail;

	CloseHandle(ctx->startup_event);
	ctx->startup_event = NULL;

	dev_dbg(bus->dev, "itedtv_usb_start_streaming: num: %u\n", num);

	LeaveCriticalSection(&ctx->lock);

	return ret;

fail:
	InterlockedExchange(&ctx->streaming, 0);

	if (ctx->worker_thread) {
		WaitForSingleObject(ctx->worker_thread, INFINITE);
		CloseHandle(ctx->worker_thread);
		ctx->worker_thread = NULL;
	}

	if (ctx->startup_event) {
		CloseHandle(ctx->startup_event);
		ctx->startup_event = NULL;
	}

	itedtv_usb_clean_context(ctx);

	LeaveCriticalSection(&ctx->lock);

	return ret;
}

static int itedtv_usb_stop_streaming(struct itedtv_bus *bus)
{
	struct itedtv_usb_context *ctx = bus->usb.priv;

	dev_dbg(bus->dev, "itedtv_usb_stop_streaming\n");

	EnterCriticalSection(&ctx->lock);

	if (!ctx->worker_thread) {
		LeaveCriticalSection(&ctx->lock);
		return 0;
	}
	InterlockedExchange(&ctx->streaming, 0);
	/* isochronous は、ワーカーが予約済みの転送の完了を待つ (取り消すと機器がリセットされた)。 */
	if (bus->usb.streaming.fail_on_error && !ctx->iso)
		WinUsb_AbortPipe(bus->usb.dev->winusb, bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84);

	WaitForSingleObject(ctx->worker_thread, INFINITE);
	CloseHandle(ctx->worker_thread);
	ctx->worker_thread = NULL;

	if (ctx->iso) {
		if (ctx->iso_packet_errors)
			dev_err(bus->dev, "itedtv_usb_stop_streaming: %lld isochronous packets had errors\n", (long long)ctx->iso_packet_errors);
		itedtv_usb_clean_iso(ctx);
	} else {
		itedtv_usb_clean_context(ctx);
	}

	LeaveCriticalSection(&ctx->lock);

	dev_dbg(bus->dev, "itedtv_usb_stop_streaming: exit\n");
	return 0;
}

int itedtv_bus_init(struct itedtv_bus *bus)
{
	int ret = 0;

	if (!bus)
		return -EINVAL;

	switch (bus->type) {
	case ITEDTV_BUS_USB:
	{
		UCHAR raw_io;
		struct itedtv_usb_context *ctx;

		if (!bus->usb.dev) {
			ret = -EINVAL;
			break;
		}

		if (bus->usb.dev->descriptor.bcdUSB < 0x0110) {
			ret = -EIO;
			break;
		}

		raw_io = bus->usb.streaming.endpoint && bus->usb.streaming.no_raw_io ? 0 : 1;
		/* RAW_IO はバルクの機能で、isochronous のパイプには設定しない。 */
		if (!bus->usb.streaming.iso_packets &&
		    !WinUsb_SetPipePolicy(bus->usb.dev->winusb, (bus->usb.streaming.endpoint ? bus->usb.streaming.endpoint : 0x84), RAW_IO, sizeof(raw_io), &raw_io)) {
			ret = -winerr_to_errno(bus->dev);
			break;
		}

		ctx = calloc(1, sizeof(*ctx));
		if (!ctx) {
			ret = -ENOMEM;
			break;
		}

		InitializeCriticalSection(&ctx->lock);
		for (int i = 0; i < 2; i++) {
			ctx->ctrl_event[i] = CreateEventW(NULL, TRUE, FALSE, NULL);
			if (!ctx->ctrl_event[i]) {
				ret = -winerr_to_errno(bus->dev);
				break;
			}
		}
		if (ret && bus->usb.streaming.fail_on_error) {
			for (int i = 0; i < 2; i++)
				if (ctx->ctrl_event[i])
					CloseHandle(ctx->ctrl_event[i]);
			DeleteCriticalSection(&ctx->lock);
			free(ctx);
			break;
		}
		ctx->bus = bus;
		ctx->stream_handler = NULL;
		ctx->ctx = NULL;
		ctx->num_urb = 0;
		ctx->num_works = 0;
		ctx->works = NULL;
		ctx->streaming = 0;
		ctx->worker_thread = NULL;
		ctx->startup_event = NULL;
		ctx->startup_result = 0;

		bus->usb.priv = ctx;

		if (!bus->usb.max_bulk_size)
			bus->usb.max_bulk_size = (bus->usb.dev->descriptor.bcdUSB == 0x0110) ? 64 : 512;

		bus->ops.ctrl_tx = itedtv_usb_ctrl_tx;
		bus->ops.ctrl_rx = itedtv_usb_ctrl_rx;
		bus->ops.stream_rx = itedtv_usb_stream_rx;
		bus->ops.start_streaming = itedtv_usb_start_streaming;
		bus->ops.stop_streaming = itedtv_usb_stop_streaming;

		break;
	}

	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

int itedtv_bus_term(struct itedtv_bus *bus)
{
	if (!bus)
		return -EINVAL;

	switch (bus->type) {
	case ITEDTV_BUS_USB:
	{
		struct itedtv_usb_context *ctx = bus->usb.priv;

		if (ctx) {
			itedtv_usb_stop_streaming(bus);
			CloseHandle(ctx->ctrl_event[0]);
			CloseHandle(ctx->ctrl_event[1]);
			DeleteCriticalSection(&ctx->lock);
			free(ctx);
		}

		break;
	}

	default:
		break;
	}

	dev_dbg(bus->dev, "itedtv_bus_term: exit\n");

	memset(bus, 0, sizeof(*bus));

	return 0;
}

int itedtv_bus_take_usb_stream_stats(struct itedtv_bus *bus,
				     struct itedtv_usb_stream_stats *stats)
{
	struct itedtv_usb_context *ctx;

	if (!bus || !stats || bus->type != ITEDTV_BUS_USB || !bus->usb.priv)
		return -EINVAL;
	ctx = bus->usb.priv;
	stats->completed_reads = (uint64_t)InterlockedExchange64(&ctx->completed_reads, 0);
	stats->completed_bytes = (uint64_t)InterlockedExchange64(&ctx->completed_bytes, 0);
	stats->short_reads = (uint64_t)InterlockedExchange64(&ctx->short_reads, 0);
	stats->short_bytes = (uint64_t)InterlockedExchange64(&ctx->short_bytes, 0);
	stats->read_errors = (uint64_t)InterlockedExchange64(&ctx->read_errors, 0);
	stats->read_timeouts = (uint64_t)InterlockedExchange64(&ctx->read_timeouts, 0);
	stats->submit_errors = (uint64_t)InterlockedExchange64(&ctx->submit_errors, 0);
	stats->wait_timeouts = (uint64_t)InterlockedExchange64(&ctx->wait_timeouts, 0);
	stats->wait_errors = (uint64_t)InterlockedExchange64(&ctx->wait_errors, 0);
	stats->max_worker_observed_completion_interval_us =
		(uint64_t)InterlockedExchange64(&ctx->max_completion_interval_us, 0);
	stats->last_error = (uint32_t)InterlockedExchange(&ctx->last_error, 0);
	return 0;
}
