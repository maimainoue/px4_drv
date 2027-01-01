// SPDX-License-Identifier: GPL-2.0-only
/*
 * GV-MVP/FZ 系 (04bb:0533 / 0539 / 053e / 053d) の Linux バックエンド (地上波)。
 * 純正ファームウェアも mAgicVISION も使わず、boot0 に差した自作プログラム (driver/common/mb86/) で動かす。
 *
 * 構成は XZ (xz_device.c) と同じ: 制御転送は共通層へ ops で渡し、TS は機材内プログラムが SDRAM のリングから
 * bulk IN (0x81) へ送り、ホスト側のスレッドが書き込み位置を見ながら PUMP を繰り返す。
 * ストリームの整形は torne と同じ形式 (192 バイトのユニット) を torne_framer で TS に戻す。
 * XZ との違い: ポンプはパケット交換型 (staging 経由)、カードの検出と電源列は mb86_card、選局は物理チャンネル単位。
 */

#include "print_format.h"
#include "fz_device.h"

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/usb.h>
#include <linux/vmalloc.h>

#include "mb86_card.h"
#include "fz_target.h"
#include "fz_board.h"
#include "fz_frontend.h"
#include "px4_device_params.h"
#include "px4_usb_params.h"

#define FZ_CTRL_TIMEOUT_MS 1000U
#define FZ_CTRL_TIMEOUT_MAX_MS 5000U
#define FZ_STREAM_ENDPOINT 0x81U
/* 非同期転送は 8 KiB (16 パケット) の 16 本 (XZ と同じ) */
#define FZ_PACKET_BYTES 512U
#define FZ_PUMP_UNIT_PACKETS 16U
#define FZ_PUMP_MAX_PACKETS 128U
#define FZ_STREAM_URB_SIZE (FZ_PACKET_BYTES * FZ_PUMP_UNIT_PACKETS)
#define FZ_STREAM_URB_NUM 16U
#define FZ_DRAIN_MAX_READS 16U
#define FZ_DRAIN_TIMEOUT_MS 20U
#define FZ_OUTPUT_SIZE (FZ_STREAM_URB_SIZE + 188U)
#define FZ_PUMP_ERROR_LIMIT 3
#define FZ_PUMP_WAIT_LIMIT 0x200000u
/* ロックしてから復調が安定するまでの待ち (XZ と同じ値) */
#define FZ_LOCK_SETTLE_MS 500U

static void fz_device_release(struct kref *kref);

/* ---- 制御転送 (xz_device.c と同じ作法: ロックは眠って待ち、期限はロックを取った後に決める) ---- */

static int fz_usb_control(struct fz_device *device, u8 request_type, u16 value, u16 index, void *buffer, u16 length,
			  unsigned int timeout_ms, bool locked)
{
	unsigned long deadline, remaining;
	unsigned int pipe;
	u8 *bounce = NULL;
	int ret;

	if (!device || !device->usb_dev || !atomic_read(&device->available))
		return -ENODEV;
	if (length > 64 || (length && !buffer))
		return -EINVAL;
	if (!timeout_ms)
		return -ETIMEDOUT;
	if (timeout_ms > FZ_CTRL_TIMEOUT_MAX_MS)
		timeout_ms = FZ_CTRL_TIMEOUT_MAX_MS;
	deadline = jiffies + max_t(unsigned long, 1, msecs_to_jiffies(timeout_ms));
	if (!locked) {
		atomic_inc(&device->control_waiters);
		if (READ_ONCE(device->in_stop)) {
			/* 停止と復元の経路は、シグナルで中断しない (DT295 と同じ) */
			mutex_lock(&device->control_lock);
		} else if (mutex_lock_interruptible(&device->control_lock)) {
			atomic_dec(&device->control_waiters);
			return -ERESTARTSYS;
		}
		atomic_dec(&device->control_waiters);
		if (!atomic_read(&device->available)) {
			mutex_unlock(&device->control_lock);
			return -ENODEV;
		}
		deadline = jiffies + max_t(unsigned long, 1, msecs_to_jiffies(timeout_ms));
	}
	if (time_after_eq(jiffies, deadline)) {
		ret = -ETIMEDOUT;
		goto out_unlock;
	}
	remaining = deadline - jiffies;
	timeout_ms = max_t(unsigned int, 1, jiffies_to_msecs(remaining));
	pipe = (request_type & USB_DIR_IN) ? usb_rcvctrlpipe(device->usb_dev, 0) : usb_sndctrlpipe(device->usb_dev, 0);
	if (length) {
		/* usb_control_msg の転送バッファは DMA 対象なので、ヒープの一時領域を経由する */
		bounce = kmalloc(length, GFP_KERNEL);
		if (!bounce) {
			ret = -ENOMEM;
			goto out_unlock;
		}
		if (!(request_type & USB_DIR_IN))
			memcpy(bounce, buffer, length);
	}
	ret = usb_control_msg(device->usb_dev, pipe, 0xbc, request_type, value, index, bounce, length, timeout_ms);
	if (bounce) {
		if ((request_type & USB_DIR_IN) && ret > 0)
			memcpy(buffer, bounce, min_t(int, ret, length));
		kfree(bounce);
	}
out_unlock:
	if (!locked)
		mutex_unlock(&device->control_lock);
	return ret;
}

static int fz_ops_control(void *priv, u8 request_type, u16 value, u16 index, void *buf, u16 len, unsigned int timeout_ms)
{
	struct fz_device *device = priv;

	/* パケット交換の組の中 (ops の lock を持っている) では、ロックを取り直さない */
	return fz_usb_control(device, request_type, value, index, buf, len, timeout_ms,
			      READ_ONCE(device->control_owner) == current);
}

static int fz_ops_lock(void *priv)
{
	struct fz_device *device = priv;

	atomic_inc(&device->control_waiters);
	if (READ_ONCE(device->in_stop)) {
		mutex_lock(&device->control_lock);
	} else if (mutex_lock_interruptible(&device->control_lock)) {
		atomic_dec(&device->control_waiters);
		return -ERESTARTSYS;
	}
	atomic_dec(&device->control_waiters);
	if (!atomic_read(&device->available)) {
		mutex_unlock(&device->control_lock);
		return -ENODEV;
	}
	WRITE_ONCE(device->control_owner, current);
	return 0;
}

static void fz_ops_unlock(void *priv)
{
	struct fz_device *device = priv;

	WRITE_ONCE(device->control_owner, NULL);
	mutex_unlock(&device->control_lock);
}

static void fz_ops_msleep(void *priv, unsigned int milliseconds)
{
	(void)priv;
	msleep(milliseconds);
}

static u64 fz_ops_now_ms(void *priv)
{
	(void)priv;
	return div_u64(ktime_get_ns(), NSEC_PER_MSEC);
}

static void fz_ops_log(void *priv, int level, const char *format, ...)
{
	struct fz_device *device = priv;
	struct va_format vaf;
	va_list args;

	va_start(args, format);
	vaf.fmt = format;
	vaf.va = &args;
	if (level <= MB86_LOG_ERR && READ_ONCE(device->stopping))
		dev_dbg(device->dev, "%pV\n", &vaf);
	else if (level <= MB86_LOG_ERR)
		dev_err(device->dev, "%pV\n", &vaf);
	else
		dev_info(device->dev, "%pV\n", &vaf);
	va_end(args);
}

static const struct mb86_ops fz_operations = {
	.control = fz_ops_control,
	.lock = fz_ops_lock,
	.unlock = fz_ops_unlock,
	.msleep = fz_ops_msleep,
	.now_ms = fz_ops_now_ms,
	.log = fz_ops_log,
};

/* ---- カード (UART の枠組みは torne_card、検出と電源列は mb86_card) ---- */

static int fz_card_read32(void *context, u32 address, u32 *value, unsigned int timeout_ms)
{
	struct fz_device *device = context;
	u8 data[4];
	int ret;

	if (!device || !value || !atomic_read(&device->available) || !device->board_up)
		return -ENODEV;
	ret = fz_usb_control(device, 0xc0, (u16)((address >> 8) & 0xff00), (u16)address, data, sizeof(data), timeout_ms, false);
	if (ret < 0)
		return ret;
	if (ret != (int)sizeof(data))
		return -EIO;
	*value = (u32)data[0] << 24 | (u32)data[1] << 16 | (u32)data[2] << 8 | data[3];
	return 0;
}

static int fz_card_write32(void *context, u32 address, u32 value, unsigned int timeout_ms)
{
	struct fz_device *device = context;
	u8 data[4] = { value >> 24, value >> 16, value >> 8, value };
	int ret;

	if (!device || !atomic_read(&device->available) || !device->board_up)
		return -ENODEV;
	ret = fz_usb_control(device, 0x40, (u16)((address >> 8) & 0xff00), (u16)address, data, sizeof(data), timeout_ms, false);
	if (ret < 0)
		return ret;
	return ret == (int)sizeof(data) ? 0 : -EIO;
}

static int fz_card_lock(void *context)
{
	struct fz_device *device = context;

	if (mutex_lock_interruptible(&device->card_uart_lock))
		return -ERESTARTSYS;
	if (!atomic_read(&device->available) || !device->board_up) {
		mutex_unlock(&device->card_uart_lock);
		return -ENODEV;
	}
	return 0;
}

static void fz_card_unlock(void *context)
{
	struct fz_device *device = context;

	mutex_unlock(&device->card_uart_lock);
}

static void fz_card_sleep(void *context, unsigned int milliseconds)
{
	(void)context;
	msleep(milliseconds);
}

static u64 fz_card_now_ms(void *context)
{
	(void)context;
	return div_u64(ktime_get_ns(), NSEC_PER_MSEC);
}

static const struct torne_card_io_ops fz_card_io_operations = {
	.read32 = fz_card_read32,
	.write32 = fz_card_write32,
	.lock = fz_card_lock,
	.unlock = fz_card_unlock,
	.sleep_ms = fz_card_sleep,
	.now_ms = fz_card_now_ms,
};

static int fz_card_power_on(void *context)
{
	struct fz_device *device = context;

	return atomic_read(&device->available) && device->board_up ? 0 : -ENODEV;
}

static int fz_card_power_off(void *context)
{
	struct fz_device *device = context;

	/* USB 切断後は、解放済みの機材へ転送しない */
	return !atomic_read(&device->available) ? 0 : mb86_card_power_down(&device->bridge);
}

static int fz_backend_card_set_timeout(void *context, u32 timeout_ms)
{
	struct fz_device *device = context;

	return torne_card_port_set_timeout(&device->card_port, timeout_ms);
}

static int fz_backend_card_detect(void *context, bool *present)
{
	struct fz_device *device = context;

	return mb86_card_detect(&device->bridge, &mb86_fz_target, present);
}

static int fz_backend_card_reset(void *context)
{
	struct fz_device *device = context;

	return mb86_card_reset(&device->bridge, &mb86_fz_target);
}

static int fz_backend_card_set_baudrate(void *context, u32 baudrate)
{
	struct fz_device *device = context;

	return torne_card_set_baudrate(&device->card_port, baudrate);
}

static int fz_backend_card_rx_ready(void *context, bool *ready)
{
	struct fz_device *device = context;

	return torne_card_rx_ready(&device->card_port, ready);
}

static int fz_backend_card_read(void *context, struct px4_card_frame *frame)
{
	struct fz_device *device = context;

	return torne_card_read(&device->card_port, frame->data, &frame->length);
}

static int fz_backend_card_write(void *context, const struct px4_card_frame *frame)
{
	struct fz_device *device = context;

	return torne_card_write(&device->card_port, frame->data, frame->length);
}

static const struct px4_card_operations fz_card_operations = {
	.power_on = fz_card_power_on,
	.power_off = fz_card_power_off,
	.set_timeout = fz_backend_card_set_timeout,
	.detect = fz_backend_card_detect,
	.reset = fz_backend_card_reset,
	.set_baudrate = fz_backend_card_set_baudrate,
	.rx_ready = fz_backend_card_rx_ready,
	.read = fz_backend_card_read,
	.write = fz_backend_card_write,
};

/* ---- TS の経路 ---- */

static void fz_stream_reset(struct fz_device *device)
{
	unsigned long flags;

	if (!device->framer)
		return;
	spin_lock_irqsave(&device->stream_lock, flags);
	torne_framer_reset(device->framer);
	spin_unlock_irqrestore(&device->stream_lock, flags);
}

static int fz_stream_handler(void *context, void *buffer, u32 length)
{
	struct fz_device *device = context;
	unsigned long flags;
	size_t output_size;

	if (!device || !buffer || !length || !device->chrdev || !device->framer || !device->ts_output)
		return 0;
	if (length > FZ_STREAM_URB_SIZE)
		return -EOVERFLOW;
	spin_lock_irqsave(&device->stream_lock, flags);
	if (READ_ONCE(device->capture_enabled)) {
		output_size = torne_framer_feed(device->framer, buffer, length, device->ts_output);
		if (output_size)
			ptx_chrdev_put_stream(device->chrdev, device->ts_output, output_size);
	}
	spin_unlock_irqrestore(&device->stream_lock, flags);
	return 0;
}

/*
 * ポンプのスレッド: 書き込み位置を読み、溜まった分を 16 パケットの倍数で機材内プログラムに送らせ、
 * 送り終えた位置を 192 バイトの倍数に切り下げて、読み出し位置へ書く (ユーザーランド試験と同じ手順)。
 */
static int fz_pump_thread(void *data)
{
	struct fz_device *device = data;
	u32 ring_pos = 0, rptr = 0;
	int errors = 0;

	while (!kthread_should_stop()) {
		u32 wptr, avail, packets, floor_pos, sent = 0, next = 0;
		int ret;

		ret = mb86_fz_cap_wptr(&device->bridge, &wptr);
		if (ret) {
			if (!atomic_read(&device->available) || ++errors >= FZ_PUMP_ERROR_LIMIT)
				break;
			msleep(5);
			continue;
		}
		avail = (wptr + MB86_FZ_RING_SIZE - ring_pos) % MB86_FZ_RING_SIZE;
		packets = avail / FZ_PACKET_BYTES / FZ_PUMP_UNIT_PACKETS * FZ_PUMP_UNIT_PACKETS;
		if (!packets) {
			usleep_range(1000, 2000);
			continue;
		}
		if (packets > FZ_PUMP_MAX_PACKETS)
			packets = FZ_PUMP_MAX_PACKETS;
		ret = mb86_pump(&device->bridge, packets, FZ_PUMP_WAIT_LIMIT, MB86_FZ_RING_BASE + ring_pos, &sent, &next);
		if (ret) {
			if (sent && next >= MB86_FZ_RING_BASE && next - MB86_FZ_RING_BASE < MB86_FZ_RING_SIZE) {
				/* 一部は送出済み。同じ位置から再送すると送出済みの TS が重複するので、
				 * 機材が返した次の位置 (CPU アドレス) から続ける */
				ring_pos = next - MB86_FZ_RING_BASE;
				floor_pos = ring_pos / MB86_FZ_UNIT_SIZE * MB86_FZ_UNIT_SIZE;
				if (floor_pos != rptr && !mb86_fz_cap_set_rptr(&device->bridge, floor_pos))
					rptr = floor_pos;
			}
			if (!atomic_read(&device->available) || ++errors >= FZ_PUMP_ERROR_LIMIT)
				break;
			continue;
		}
		ring_pos = (ring_pos + packets * FZ_PACKET_BYTES) % MB86_FZ_RING_SIZE;
		floor_pos = ring_pos / MB86_FZ_UNIT_SIZE * MB86_FZ_UNIT_SIZE;
		if (floor_pos != rptr) {
			ret = mb86_fz_cap_set_rptr(&device->bridge, floor_pos);
			if (ret) {
				if (!atomic_read(&device->available) || ++errors >= FZ_PUMP_ERROR_LIMIT)
					break;
				continue;
			}
			rptr = floor_pos;
		}
		/* 位置の更新まで成功してから消す。送出の直後に消すと、更新だけが失敗し続けても上限に達しない */
		errors = 0;
		if (atomic_read(&device->control_waiters))
			usleep_range(300, 400);
	}
	if (!kthread_should_stop() && !READ_ONCE(device->stopping)) {
		dev_err(device->dev, "FZ pump thread stopped on errors (device %s)\n",
			atomic_read(&device->available) ? "available" : "removed");
		/* 読み出し側が待ち続けないよう、失敗を記録する */
		ptx_chrdev_set_stream_error(device->chrdev, -EIO);
	}
	/* kthread_stop() が来るまで待つ (XZ と同じ) */
	while (!kthread_should_stop())
		msleep(10);
	return 0;
}

/* 機材の bulk IN に残った前回の TS を読み捨てる (XZ と同じ理由。ライタの開始より前に行う) */
static void fz_drain_stream(struct fz_device *device)
{
	unsigned int total = 0, i;
	u8 *buffer = kmalloc(FZ_PACKET_BYTES, GFP_KERNEL);

	if (!buffer)
		return;
	for (i = 0; i < FZ_DRAIN_MAX_READS; i++) {
		int actual = 0;

		if (usb_bulk_msg(device->usb_dev, usb_rcvbulkpipe(device->usb_dev, FZ_STREAM_ENDPOINT), buffer, FZ_PACKET_BYTES, &actual,
				 FZ_DRAIN_TIMEOUT_MS))
			break;
		total += actual;
	}
	kfree(buffer);
	if (total)
		dev_dbg(device->dev, "FZ drained %u stale bytes from bulk IN\n", total);
}

/* 取り込みを始める: 取り込みブロックの設定 -> body と hook の導入 -> URB -> ポンプのスレッド -> ライタの開始。失敗したら逆順に戻す。 */
static int fz_start_stream(struct fz_device *device)
{
	int ret;

	if (device->streaming)
		return 0;
	if (!atomic_read(&device->available) || !device->ready)
		return -ENODEV;
	if (device->needs_replug)
		return -EIO;
	if (device->lock_seen) {
		unsigned long until = device->lock_time + msecs_to_jiffies(FZ_LOCK_SETTLE_MS);
		unsigned long now = jiffies;

		/* 判定と減算で同じ値を読む (間に期限を過ぎると差が折り返し、極端に長い msleep になる) */
		if (time_before(now, until))
			msleep(jiffies_to_msecs(until - now));
	}
	if (!device->framer) {
		device->framer = kvzalloc(sizeof(*device->framer), GFP_KERNEL);
		device->ts_output = kvzalloc(FZ_OUTPUT_SIZE, GFP_KERNEL);
		if (!device->framer || !device->ts_output) {
			kvfree(device->framer);
			kvfree(device->ts_output);
			device->framer = NULL;
			device->ts_output = NULL;
			return -ENOMEM;
		}
	}
	fz_stream_reset(device);
	fz_drain_stream(device);
	ret = mb86_fz_cap_start(&device->bridge);
	if (ret)
		return ret;
	/* 再選局での再開でも、前の受信で記録した失敗を持ち越さない */
	ptx_chrdev_clear_stream_error(device->chrdev);
	/* 導入と、その失敗時の復元は、シグナルで中断しない */
	WRITE_ONCE(device->in_stop, true);
	ret = mb86_prog_install(&device->bridge, &mb86_fz_target);
	if (ret)
		goto fail_capture;
	ret = itedtv_bus_start_streaming(&device->stream_bus, fz_stream_handler, device);
	if (ret)
		goto fail_program;
	device->pump_task = kthread_run(fz_pump_thread, device, "fz_pump");
	if (IS_ERR(device->pump_task)) {
		ret = PTR_ERR(device->pump_task);
		device->pump_task = NULL;
		goto fail_urb;
	}
	/* ライタは、読み出し側が動いてから開始する */
	ret = mb86_fz_cap_run(&device->bridge);
	if (ret)
		goto fail_pump;
	device->streaming = true;
	WRITE_ONCE(device->in_stop, false);
	return 0;

fail_pump:
	kthread_stop(device->pump_task);
	device->pump_task = NULL;
fail_urb:
	itedtv_bus_stop_streaming(&device->stream_bus);
fail_program:
	if (mb86_prog_remove(&device->bridge))
		device->needs_replug = true;
fail_capture:
	mb86_fz_cap_stop(&device->bridge);
	WRITE_ONCE(device->in_stop, false);
	return ret;
}

/* 取り込みを止める。切断後 (available が 0) は、機材へ書かず、スレッドと URB だけを止める。 */
static int fz_stop_stream(struct fz_device *device)
{
	int ret = 0, step;

	/* 停止と復元の経路は、シグナルで中断しない */
	WRITE_ONCE(device->in_stop, true);
	if (device->pump_task) {
		kthread_stop(device->pump_task);
		device->pump_task = NULL;
	}
	if (device->streaming)
		ret = itedtv_bus_stop_streaming(&device->stream_bus);
	if (device->streaming && atomic_read(&device->available)) {
		step = mb86_fz_cap_stop(&device->bridge);
		if (!ret)
			ret = step;
		step = mb86_prog_remove(&device->bridge);
		if (step) {
			device->needs_replug = true;
			if (!ret)
				ret = step;
		}
	}
	device->streaming = false;
	fz_stream_reset(device);
	WRITE_ONCE(device->in_stop, false);
	return ret;
}

/* ---- ptx_chrdev ---- */

static int fz_chrdev_init(struct ptx_chrdev *chrdev)
{
	(void)chrdev;
	return 0;
}

static int fz_chrdev_term(struct ptx_chrdev *chrdev)
{
	(void)chrdev;
	return 0;
}

static int fz_chrdev_open(struct ptx_chrdev *chrdev)
{
	struct fz_device *device = chrdev->priv;
	int ret;

	mutex_lock(&device->operation_lock);
	ret = atomic_read(&device->available) && device->ready ? 0 : -ENODEV;
	mutex_unlock(&device->operation_lock);
	if (!ret)
		kref_get(&device->kref);
	return ret;
}

static int fz_chrdev_release(struct ptx_chrdev *chrdev)
{
	struct fz_device *device = chrdev->priv;

	mutex_lock(&device->operation_lock);
	WRITE_ONCE(device->capture_enabled, false);
	WRITE_ONCE(device->stream_requested, false);
	fz_stop_stream(device);
	mutex_unlock(&device->operation_lock);
	kref_put(&device->kref, fz_device_release);
	return 0;
}

static int fz_chrdev_tune(struct ptx_chrdev *chrdev, struct ptx_tune_params *params)
{
	struct fz_device *device = chrdev->priv;
	bool resume, locked = false;
	u32 raw = 0;
	int ret;

	if (!params || params->system != PTX_ISDB_T_SYSTEM)
		return -EINVAL;
	mutex_lock(&device->operation_lock);
	if (!atomic_read(&device->available) || !device->ready) {
		ret = -ENODEV;
		goto out;
	}
	/* 受信中の選局は、前のチャンネルの TS を引き継がないよう、いったん止めてから行う。
	 * 再開の要否は受信の要求で判断する (再開に失敗しても、次の選局で再開を試す) */
	resume = READ_ONCE(device->stream_requested);
	if (resume) {
		fz_stop_stream(device);
		/* 止めるまでに溜まった未読の TS は前のチャンネルのものなので、次の read() で捨てさせる。
		 * 再開の後に記録すると、新しいチャンネルの TS まで捨てる */
		ptx_chrdev_discard_pending(chrdev);
	}
	device->lock_seen = false;
	ret = mb86_fz_fe_tune_freq(&device->bridge, params->freq, &locked, &raw);
	if (!ret && locked) {
		device->lock_seen = true;
		device->lock_time = jiffies;
	}
	if (resume) {
		const int restart_ret = fz_start_stream(device);

		if (restart_ret)
			/* 失敗理由 (シグナルによる -ERESTARTSYS 等) は読み出し側へそのまま出さず、-EIO にそろえる */
			ptx_chrdev_set_stream_error(device->chrdev, -EIO);
		if (!ret)
			ret = restart_ret;
	}
out:
	mutex_unlock(&device->operation_lock);
	return ret;
}

static int fz_chrdev_check_lock(struct ptx_chrdev *chrdev, bool *locked)
{
	struct fz_device *device = chrdev->priv;
	int ret;

	if (!locked)
		return -EINVAL;
	*locked = false;
	mutex_lock(&device->operation_lock);
	ret = atomic_read(&device->available) && device->ready ? mb86_fz_fe_locked(&device->bridge, locked) : -ENODEV;
	if (!ret && *locked && !device->lock_seen) {
		device->lock_seen = true;
		device->lock_time = jiffies;
	}
	mutex_unlock(&device->operation_lock);
	return ret;
}

static int fz_chrdev_set_lnb_voltage(struct ptx_chrdev *chrdev, int voltage)
{
	(void)chrdev;
	return voltage == 0 ? 0 : -EOPNOTSUPP;
}

static int fz_chrdev_set_capture(struct ptx_chrdev *chrdev, bool capture)
{
	struct fz_device *device = chrdev->priv;
	int ret = 0;

	mutex_lock(&device->operation_lock);
	WRITE_ONCE(device->stream_requested, capture);
	if (capture) {
		if (!atomic_read(&device->available) || !device->ready) {
			ret = -ENODEV;
			WRITE_ONCE(device->stream_requested, false);
			goto out;
		}
		WRITE_ONCE(device->capture_enabled, true);
		ret = fz_start_stream(device);
		if (ret) {
			WRITE_ONCE(device->capture_enabled, false);
			/* 開始に失敗した受信の要求は残さない。選局の中の再開失敗では落とさず、次の選局で再開を試す */
			WRITE_ONCE(device->stream_requested, false);
		}
	} else {
		WRITE_ONCE(device->capture_enabled, false);
		ret = fz_stop_stream(device);
	}
out:
	mutex_unlock(&device->operation_lock);
	return ret;
}

static int fz_chrdev_read_cnr_raw(struct ptx_chrdev *chrdev, u32 *value)
{
	struct fz_device *device = chrdev->priv;
	bool locked = false;
	int ret;

	if (!value)
		return -EINVAL;
	*value = 0;
	mutex_lock(&device->operation_lock);
	if (!atomic_read(&device->available) || !device->ready) {
		ret = -ENODEV;
	} else {
		ret = mb86_fz_fe_locked(&device->bridge, &locked);
		if (!ret && !locked)
			ret = -EAGAIN;
		if (!ret)
			ret = mb86_fz_fe_signal_raw(&device->bridge, value);
	}
	mutex_unlock(&device->operation_lock);
	return ret;
}

static int fz_chrdev_read_signal_strength(struct ptx_chrdev *chrdev, u32 *value)
{
	(void)chrdev;
	/* 信号強度の換算は未確認 (生値は read_cnr_raw で返す) */
	if (!value)
		return -EINVAL;
	*value = 0;
	return -EOPNOTSUPP;
}

static const struct ptx_chrdev_operations fz_chrdev_ops = {
	.init = fz_chrdev_init,
	.term = fz_chrdev_term,
	.open = fz_chrdev_open,
	.release = fz_chrdev_release,
	.tune = fz_chrdev_tune,
	.check_lock = fz_chrdev_check_lock,
	.set_stream_id = NULL,
	.set_lnb_voltage = fz_chrdev_set_lnb_voltage,
	.set_capture = fz_chrdev_set_capture,
	.read_signal_strength = fz_chrdev_read_signal_strength,
	.read_cnr = NULL,
	.read_cnr_raw = fz_chrdev_read_cnr_raw,
};

/* ---- 寿命 ---- */

static void fz_device_release(struct kref *kref)
{
	struct fz_device *device = container_of(kref, struct fz_device, kref);

	if (device->pump_task) {
		kthread_stop(device->pump_task);
		device->pump_task = NULL;
	}
	if (device->streaming)
		itedtv_bus_stop_streaming(&device->stream_bus);
	if (device->bus_initialized)
		itedtv_bus_term(&device->stream_bus);
	kvfree(device->framer);
	kvfree(device->ts_output);
	mutex_destroy(&device->card_uart_lock);
	mutex_destroy(&device->control_lock);
	mutex_destroy(&device->operation_lock);
	put_device(device->dev);
	complete(device->quit_completion);
}

int fz_device_init(struct fz_device *device, struct device *dev, struct usb_interface *intf,
		   struct ptx_chrdev_context *chrdev_ctx, struct completion *quit_completion)
{
	struct ptx_chrdev_config chrdev_config = { 0 };
	struct ptx_chrdev_group_config group_config = { 0 };
	struct ptx_chrdev_group *chrdev_group;
	struct usb_device *usb_dev;
	u8 reg03 = 0;
	int ret;

	if (!device || !dev || !intf || !chrdev_ctx || !quit_completion)
		return -EINVAL;
	usb_dev = interface_to_usbdev(intf);
	ret = usb_set_interface(usb_dev, intf->cur_altsetting->desc.bInterfaceNumber, 0);
	if (ret)
		return ret;
	memset(device, 0, sizeof(*device));
	get_device(dev);
	kref_init(&device->kref);
	atomic_set(&device->available, 0);
	device->dev = dev;
	device->usb_dev = usb_dev;
	device->quit_completion = quit_completion;
	mutex_init(&device->operation_lock);
	atomic_set(&device->control_waiters, 0);
	mutex_init(&device->control_lock);
	mutex_init(&device->card_uart_lock);
	spin_lock_init(&device->stream_lock);
	device->stream_bus.dev = dev;
	device->stream_bus.type = ITEDTV_BUS_USB;
	device->stream_bus.usb.dev = usb_dev;
	device->stream_bus.usb.ctrl_timeout = FZ_CTRL_TIMEOUT_MS;
	device->stream_bus.usb.streaming.endpoint = FZ_STREAM_ENDPOINT;
	device->stream_bus.usb.streaming.urb_buffer_size = FZ_STREAM_URB_SIZE;
	device->stream_bus.usb.streaming.urb_num = FZ_STREAM_URB_NUM;
	device->stream_bus.usb.streaming.no_dma = px4_usb_params.no_dma;
	ret = itedtv_bus_init(&device->stream_bus);
	if (ret)
		goto fail_device;
	device->bus_initialized = true;
	/* 起動中も制御転送を受け付ける。probe 失敗時は fail_bus で戻す */
	atomic_set(&device->available, 1);
	mb86_bridge_init(&device->bridge, &fz_operations, device);
	torne_card_port_init(&device->card_port, &fz_card_io_operations, device);
	/*
	 * 識別 (別の版の boot0、使用中や使用済みの機材には何も書かない) -> SoC 初期化表の再生 -> フロントエンド初期化。
	 * 失敗したら、機材を挿し直すまで受け付けない。
	 */
	ret = mb86_check_fresh(&device->bridge, &mb86_fz_target);
	if (!ret)
		ret = mb86_fz_soc_replay(&device->bridge);
	if (ret) {
		dev_err(dev, "FZ board setup failed: %d\n", ret);
		goto fail_bus;
	}
	device->board_up = true;
	ret = mb86_fz_fe_init(&device->bridge, &reg03);
	if (ret) {
		dev_err(dev, "FZ frontend initialization failed: %d\n", ret);
		goto fail_bus;
	}
	device->ready = true;

	chrdev_config.system_cap = PTX_ISDB_T_SYSTEM;
	chrdev_config.ops = &fz_chrdev_ops;
	chrdev_config.ringbuf_size = 188 * px4_device_params.tsdev_max_packets;
	chrdev_config.ringbuf_threshold_size = chrdev_config.ringbuf_size / 10;
	chrdev_config.priv = device;
	group_config.owner_kref = &device->kref;
	group_config.owner_kref_release = fz_device_release;
	group_config.reserved = false;
	group_config.minor_base = 0;
	group_config.chrdev_num = FZ_CHRDEV_NUM;
	group_config.chrdev_config = &chrdev_config;
	ret = ptx_chrdev_context_add_group(chrdev_ctx, dev, &group_config, &chrdev_group);
	if (ret) {
		atomic_set(&device->available, 0);
		goto fail_bus;
	}
	device->chrdev_group = chrdev_group;
	device->chrdev = &chrdev_group->chrdev[0];
	{
		struct px4_card_backend card_backend = {
			.it930x = NULL,
			.operations = &fz_card_operations,
			.lock = &device->operation_lock,
			.available = &device->available,
			.context = device,
		};

		ret = px4_card_register(dev, &card_backend, &device->card);
		if (ret)
			dev_warn(dev, "Card reader registration failed: %d\n", ret);
	}
	dev_info(dev, "FZ receiver registered (bulk IN 0x81, no firmware)\n");
	return 0;

fail_bus:
	atomic_set(&device->available, 0);
	if (device->bus_initialized) {
		itedtv_bus_term(&device->stream_bus);
		device->bus_initialized = false;
	}
fail_device:
	mutex_destroy(&device->card_uart_lock);
	mutex_destroy(&device->control_lock);
	mutex_destroy(&device->operation_lock);
	put_device(dev);
	return ret;
}

void fz_device_term(struct fz_device *device)
{
	/*
	 * カードを外し、スレッドと URB を止めて、機材を元に戻してから、受付を閉じる。
	 * 機材がまだある場合 (アンバインド、rmmod) に hook を戻さないと、次の probe が「起動直後でない」で断られる。
	 * 復調器の休止列は FZ では未確認なので、ここでは何もしない (XZ の fe_sleep に相当するものは無い)。
	 */
	WRITE_ONCE(device->stopping, true);
	px4_card_unregister(device->card);
	device->card = NULL;
	mutex_lock(&device->operation_lock);
	WRITE_ONCE(device->capture_enabled, false);
	WRITE_ONCE(device->stream_requested, false);
	fz_stop_stream(device);
	atomic_xchg(&device->available, 0);
	mutex_unlock(&device->operation_lock);
	ptx_chrdev_group_destroy(device->chrdev_group);
	kref_put(&device->kref, fz_device_release);
}
