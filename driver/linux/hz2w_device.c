// SPDX-License-Identifier: GPL-2.0-only
/*
 * I-O DATA GV-MVP/HZ2W (04bb:0526) の Linux バックエンド (地上波 2 系統と、内蔵 B-CAS カード)。
 *
 * 機器の仕組みと検証の範囲は docs/devices/hz2w.md。USB の制御転送は共通層 (driver/common/hz2w/) へ ops で渡す。
 * TS は系統ごとの bulk IN (0x81、0x82) から 16 KB の URB で受け、ASIE5606 が 1 パケットごとに DES でかけた暗号を、
 * URB の完了処理で外して 188 バイトに区切る。2 系統は、制御転送のバス (bus_lock) だけを共有する。
 * 対象は firmware 送信後の warm の機器だけで、cold (1738:5211) への firmware の送信は、このモジュールの対象外。
 */

#include "print_format.h"
#include "hz2w_device.h"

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

#include "px4_device_params.h"
#include "px4_usb_params.h"

#define HZ2W_CTRL_TIMEOUT_MS 1000U
#define HZ2W_CTRL_MAX_LENGTH 256U
/* 周期処理の連続失敗がこの回数に達したら、機器が止まったとみて知らせる。 */
#define HZ2W_KEEPALIVE_FAILURE_REPORT 5U
/* TS の 1 回の読み出しの長さと URB の本数。ホスト (DriverHost_PX4) の既定値と同じで、実測で決め直す (docs/20261201_hz2w_receiver_design.md の D7)。 */
#define HZ2W_URB_SIZE 16384U
#define HZ2W_URB_COUNT 8U
/* 区切りの出力の上限 (1 回の読み出し + 前回の端数の 2 パケット分) */
#define HZ2W_ALIGNED_OUT_SIZE (HZ2W_URB_SIZE + ASIE5606_TS_PACKET_SIZE * 2U)
/* ストリームの開始後、ロックを再確認する期限と間隔。フィルタのリセットの直後は、復調器が数百ミリ秒ロックしていないと読める。 */
#define HZ2W_START_LOCK_TIMEOUT_MS 3000U
#define HZ2W_START_LOCK_POLL_MS 20U
/* 選局できる周波数 (kHz)。共通層の範囲 (90〜774 MHz) と同じ */
#define HZ2W_MIN_FREQ_KHZ (HZ2W_RX_FREQ_MIN_HZ / 1000U)
#define HZ2W_MAX_FREQ_KHZ (HZ2W_RX_FREQ_MAX_HZ / 1000U)

static void hz2w_device_release(struct kref *kref);

/* ---- 制御転送 ---- */

static u64 hz2w_now_ms(void)
{
	return div_u64(ktime_get_ns(), NSEC_PER_MSEC);
}

/* 呼び出し側は bus_lock を持つ */
static int hz2w_ops_control(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buffer, u16 length)
{
	struct hz2w_device *device = priv;
	unsigned int timeout_ms = HZ2W_CTRL_TIMEOUT_MS;
	unsigned int pipe;
	u8 *bounce = NULL;
	int ret;

	if (!device || !device->usb_dev || !atomic_read(&device->available))
		return -ENODEV;
	if (length > HZ2W_CTRL_MAX_LENGTH || (length && !buffer))
		return -EINVAL;
	/* カードの操作中は、各転送を操作の残り時間で打ち切る (操作全体の絶対期限を守る) */
	if (device->card_op_active && device->card.deadline_ms) {
		const u64 now = hz2w_now_ms();
		const u64 remaining = device->card.deadline_ms > now ? device->card.deadline_ms - now : 1;

		if (remaining < timeout_ms)
			timeout_ms = (unsigned int)remaining;
	}
	pipe = (request_type & USB_DIR_IN) ? usb_rcvctrlpipe(device->usb_dev, 0) : usb_sndctrlpipe(device->usb_dev, 0);
	if (length) {
		/* usb_control_msg の転送バッファは DMA 対象なので、スタック上の配列は渡せない。ヒープの一時領域を経由する。 */
		bounce = kmalloc(length, GFP_KERNEL);
		if (!bounce)
			return -ENOMEM;
		if (!(request_type & USB_DIR_IN))
			memcpy(bounce, buffer, length);
	}
	ret = usb_control_msg(device->usb_dev, pipe, request, request_type, value, index, bounce, length, timeout_ms);
	if (bounce) {
		if ((request_type & USB_DIR_IN) && ret > 0)
			memcpy(buffer, bounce, min_t(int, ret, length));
		kfree(bounce);
	}
	return ret;
}

static void hz2w_ops_msleep(void *priv, unsigned int milliseconds)
{
	(void)priv;
	msleep(milliseconds);
}

static u64 hz2w_ops_now_ms(void *priv)
{
	(void)priv;
	return hz2w_now_ms();
}

static void hz2w_ops_log(void *priv, int level, const char *format, ...)
{
	struct hz2w_device *device = priv;
	struct va_format vaf;
	va_list args;

	va_start(args, format);
	vaf.fmt = format;
	vaf.va = &args;
	if (level <= ASV5211_LOG_ERR && READ_ONCE(device->stopping))
		dev_dbg(device->dev, "%pV\n", &vaf);
	else if (level <= ASV5211_LOG_ERR)
		dev_err(device->dev, "%pV\n", &vaf);
	else if (level == ASV5211_LOG_INFO)
		dev_info(device->dev, "%pV\n", &vaf);
	else
		dev_dbg(device->dev, "%pV\n", &vaf);
	va_end(args);
}

static const struct asv5211_ops hz2w_operations = {
	.control = hz2w_ops_control,
	.msleep = hz2w_ops_msleep,
	.now_ms = hz2w_ops_now_ms,
	.log = hz2w_ops_log,
};

/*
 * bus_lock を取る。眠って待ち、シグナルで中断されたときは、機器へ触れる前に -ERESTARTSYS を返す。
 * 切断の後や、機器を閉じた後は、取らずに -ENODEV を返す。
 */
static int hz2w_bus_lock(struct hz2w_device *device)
{
	if (mutex_lock_interruptible(&device->bus_lock))
		return -ERESTARTSYS;
	if (!atomic_read(&device->available) || !device->board_open) {
		mutex_unlock(&device->bus_lock);
		return -ENODEV;
	}
	return 0;
}

/* ---- 周期処理 ---- */

/*
 * 起動の手順を送った後は、周期処理を止めない。止まると約 20 秒で機器が USB から消える (docs/devices/hz2w_records.md)。
 * 終了のときは、閉じる手順 (hz2w_board_close) を送ってから止める (逆順だと機器が消える)。
 */
static int hz2w_keepalive_thread(void *data)
{
	struct hz2w_device *device = data;
	u64 next_state = hz2w_now_ms();
	u64 next_watchdog = next_state;
	unsigned int failures = 0;

	while (!kthread_should_stop()) {
		u64 now = hz2w_now_ms();
		const u64 wake = min(next_state, next_watchdog);
		int ret = 0;

		if (wake > now) {
			schedule_timeout_interruptible(msecs_to_jiffies(wake - now));
			continue;
		}
		mutex_lock(&device->bus_lock);
		/* 閉じる手順を済ませた後は、何も送らない */
		if (device->board_open && atomic_read(&device->available)) {
			now = hz2w_now_ms();
			if (now >= next_state) {
				ret = hz2w_keepalive_card_state(&device->bridge);
				next_state = now + HZ2W_KEEPALIVE_CARD_PERIOD_US / 1000;
			}
			/* watchdog はカード状態の成否と独立に送る (状態の要求が続けて失敗しても 0x22 を止めない) */
			if (ret != -ENODEV && now >= next_watchdog) {
				const int wd = asv5211_keepalive_watchdog(&device->bridge);

				next_watchdog = now + ASV5211_KEEPALIVE_WATCHDOG_PERIOD_US / 1000;
				if (!ret || wd == -ENODEV)
					ret = wd;
			}
		}
		mutex_unlock(&device->bus_lock);
		if (ret == -ENODEV) {
			/* kthread_stop() が来るまで待つ (自分で終了すると、kthread_stop() が解放済みの領域に触れる) */
			while (!kthread_should_stop())
				msleep(10);
			break;
		}
		if (ret) {
			if (++failures == HZ2W_KEEPALIVE_FAILURE_REPORT && !READ_ONCE(device->stopping))
				dev_err(device->dev, "HZ2W keep-alive requests keep failing (%d); the device may disappear from USB\n", ret);
		} else {
			failures = 0;
		}
	}
	return 0;
}

static void hz2w_stop_keepalive(struct hz2w_device *device)
{
	if (device->keepalive_task) {
		kthread_stop(device->keepalive_task);
		device->keepalive_task = NULL;
	}
}

/* ---- カード ---- */

static int hz2w_card_power_on(void *context)
{
	struct hz2w_device *device = context;

	return atomic_read(&device->available) && device->board_open ? 0 : -ENODEV;
}

static int hz2w_card_power_off(void *context)
{
	struct hz2w_device *device = context;
	bool power_down_failed = false;
	int ret;

	/* USB 切断後は、解放済みの機器へ転送しない。 */
	if (!atomic_read(&device->available))
		return 0;
	mutex_lock(&device->bus_lock);
	if (device->board_open) {
		ret = hz2w_card_power_down(&device->card);
		if (ret) {
			dev_warn(device->dev, "HZ2W card power down failed: %d\n", ret);
			/* 機器が消えたのでなければ、次の reset が電源断をやり直せるよう powered を残す */
			power_down_failed = ret != -ENODEV;
		}
	}
	hz2w_card_discard(&device->card);
	if (power_down_failed)
		device->card.powered = true;
	mutex_unlock(&device->bus_lock);
	return 0;
}

static int hz2w_backend_card_set_timeout(void *context, u32 timeout_ms)
{
	struct hz2w_device *device = context;
	int ret = hz2w_bus_lock(device);

	if (ret)
		return ret;
	hz2w_card_set_timeout(&device->card, timeout_ms);
	mutex_unlock(&device->bus_lock);
	return 0;
}

static int hz2w_backend_card_detect(void *context, bool *present)
{
	struct hz2w_device *device = context;
	int ret = hz2w_bus_lock(device);

	if (ret)
		return ret;
	ret = hz2w_card_detect(&device->card, present);
	mutex_unlock(&device->bus_lock);
	return ret;
}

static int hz2w_backend_card_reset(void *context)
{
	struct hz2w_device *device = context;
	int ret = hz2w_bus_lock(device);

	if (ret)
		return ret;
	device->card_op_active = true;
	ret = hz2w_card_reset(&device->card);
	device->card_op_active = false;
	mutex_unlock(&device->bus_lock);
	return ret;
}

/* ASIE5606 がボーレートを自動で扱う。要求は受け付けるだけで、機器へは何も送らない (HZ2W と同じ)。 */
static int hz2w_backend_card_set_baudrate(void *context, u32 baudrate)
{
	struct hz2w_device *device = context;

	if (!atomic_read(&device->available))
		return -ENODEV;
	return baudrate == 9600 || baudrate == 19200 || baudrate == 38400 ? 0 : -EINVAL;
}

static int hz2w_backend_card_rx_ready(void *context, bool *ready)
{
	struct hz2w_device *device = context;
	int ret = hz2w_bus_lock(device);

	if (ret)
		return ret;
	ret = hz2w_card_rx_ready(&device->card, ready);
	mutex_unlock(&device->bus_lock);
	return ret;
}

static int hz2w_backend_card_read(void *context, struct px4_card_frame *frame)
{
	struct hz2w_device *device = context;
	u8 length = frame->length;
	int ret = hz2w_bus_lock(device);

	if (ret)
		return ret;
	ret = hz2w_card_read(&device->card, frame->data, &length);
	mutex_unlock(&device->bus_lock);
	if (!ret)
		frame->length = length;
	return ret;
}

static int hz2w_backend_card_write(void *context, const struct px4_card_frame *frame)
{
	struct hz2w_device *device = context;
	int ret = hz2w_bus_lock(device);

	if (ret)
		return ret;
	device->card_op_active = true;
	ret = hz2w_card_write(&device->card, frame->data, frame->length);
	device->card_op_active = false;
	mutex_unlock(&device->bus_lock);
	return ret;
}

static const struct px4_card_operations hz2w_card_operations = {
	.power_on = hz2w_card_power_on,
	.power_off = hz2w_card_power_off,
	.set_timeout = hz2w_backend_card_set_timeout,
	.detect = hz2w_backend_card_detect,
	.reset = hz2w_backend_card_reset,
	.set_baudrate = hz2w_backend_card_set_baudrate,
	.rx_ready = hz2w_backend_card_rx_ready,
	.read = hz2w_backend_card_read,
	.write = hz2w_backend_card_write,
};

/* ---- TS の経路 ---- */

/*
 * URB の完了処理から呼ばれる。DES の復号 (1 URB あたり 87 パケット) もここで行う。
 * URB は順序どおりに 1 つずつ完了するため、aligner の状態に別のロックは要らない (止める・始めるは、URB が無いときだけ)。
 */
static int hz2w_stream_handler(void *context, void *buffer, u32 length)
{
	struct hz2w_rx_state *rx = context;
	size_t output_size;

	if (!rx || !buffer || !length || !rx->chrdev || !rx->aligner || !rx->ts_output)
		return 0;
	if (length > HZ2W_URB_SIZE)
		return -EOVERFLOW;
	if (!READ_ONCE(rx->capture_enabled))
		return 0;
	/* ロックの再確認まで (accept が偽の間) の TS は捨てる。aligner は accept が真になる前に初期化済み */
	if (!smp_load_acquire(&rx->accept))
		return 0;
	output_size = asie5606_aligner_feed(rx->aligner, buffer, length, rx->ts_output);
	if (output_size)
		ptx_chrdev_put_stream(rx->chrdev, rx->ts_output, output_size);
	return 0;
}

/* 読み出しを止め、機器の TS も止める (止めている間に、機器の FIFO を満杯にしない)。切断後 (available が 0) は、機器へ書かない。 */
static int hz2w_stop_stream(struct hz2w_device *device, struct hz2w_rx_state *rx)
{
	int ret = 0, step;

	smp_store_release(&rx->accept, false);
	if (rx->streaming)
		ret = itedtv_bus_stop_streaming(&rx->stream_bus);
	rx->streaming = false;
	/*
	 * 機器への停止命令は、URB の読み出しの停止と別に管理する。bus_lock の待ちがシグナルで中断されたときは、
	 * 命令を送れていないため、hw_streaming を残し、次の停止で再び送る。
	 */
	if (rx->hw_streaming) {
		if (!atomic_read(&device->available)) {
			rx->hw_streaming = false;
		} else {
			step = hz2w_bus_lock(device);
			if (!step) {
				step = hz2w_rx_stream_stop(&device->bridge, rx->tuner);
				mutex_unlock(&device->bus_lock);
				/* 停止命令が失敗したときは、機器が TS を出し続けているため、残して次の停止で再び送る。切断は、上の分岐で解除する。 */
				if (!step || !atomic_read(&device->available))
					rx->hw_streaming = false;
			}
			if (!ret)
				ret = step;
		}
	}
	return ret;
}

/*
 * TS の受信を始める。順序は、バルク IN の URB を並べてから、フィルタ経路と 0x06 (hz2w_rx_stream_start)、ロックの再確認。
 * ロックを再確認するまでの TS は捨てる。フィルタのリセットの直後は、復調器が数百ミリ秒ロックしていないと読める回があり、
 * その間の TS を受け入れると、受信の先頭に連続性エラーが 1〜3 件出ることを、実機で確認した。
 * 呼び出し側は operation_lock を持つ。
 */
static int hz2w_start_stream(struct hz2w_device *device, struct hz2w_rx_state *rx)
{
	unsigned long until;
	int ret;

	if (rx->streaming)
		return 0;
	/* 終了処理 (stopping) に入った後は、開いたままのファイルからの要求でも、URB を積まない */
	if (!atomic_read(&device->available) || !device->board_open || READ_ONCE(device->stopping))
		return -ENODEV;
	if (!rx->tuned)
		return -EINVAL;
	smp_store_release(&rx->accept, false);
	ret = itedtv_bus_start_streaming(&rx->stream_bus, hz2w_stream_handler, rx);
	if (ret)
		return ret;
	ret = hz2w_bus_lock(device);
	if (!ret) {
		ret = hz2w_rx_stream_start(&device->bridge, rx->tuner);
		mutex_unlock(&device->bus_lock);
	}
	if (ret) {
		itedtv_bus_stop_streaming(&rx->stream_bus);
		return ret;
	}
	rx->streaming = true;
	rx->hw_streaming = true;
	until = jiffies + msecs_to_jiffies(HZ2W_START_LOCK_TIMEOUT_MS);
	for (;;) {
		bool locked = false;

		ret = hz2w_bus_lock(device);
		if (!ret) {
			ret = hz2w_rx_lock(&device->bridge, rx->tuner, &locked, NULL, NULL);
			mutex_unlock(&device->bus_lock);
		}
		if (ret || locked)
			break;
		if (time_after_eq(jiffies, until)) {
			ret = -ETIMEDOUT;
			break;
		}
		msleep(HZ2W_START_LOCK_POLL_MS);
	}
	if (ret) {
		hz2w_stop_stream(device, rx);
		return ret;
	}
	asie5606_aligner_init(rx->aligner, 0);
	smp_store_release(&rx->accept, true);
	return 0;
}

/* ---- ptx_chrdev ---- */

static struct hz2w_rx_state *hz2w_rx_of(struct ptx_chrdev *chrdev)
{
	struct hz2w_device *device = chrdev->priv;

	return &device->rx[chrdev->id];
}

static int hz2w_chrdev_init(struct ptx_chrdev *chrdev)
{
	(void)chrdev;
	return 0;
}

static int hz2w_chrdev_term(struct ptx_chrdev *chrdev)
{
	(void)chrdev;
	return 0;
}

static int hz2w_chrdev_open(struct ptx_chrdev *chrdev)
{
	struct hz2w_device *device = chrdev->priv;
	int ret;

	mutex_lock(&device->operation_lock);
	ret = atomic_read(&device->available) && device->board_open ? 0 : -ENODEV;
	mutex_unlock(&device->operation_lock);
	if (!ret)
		kref_get(&device->kref);
	return ret;
}

static int hz2w_chrdev_release(struct ptx_chrdev *chrdev)
{
	struct hz2w_device *device = chrdev->priv;
	struct hz2w_rx_state *rx = hz2w_rx_of(chrdev);

	mutex_lock(&device->operation_lock);
	WRITE_ONCE(rx->capture_enabled, false);
	hz2w_stop_stream(device, rx);
	rx->tuned = false;
	mutex_unlock(&device->operation_lock);
	kref_put(&device->kref, hz2w_device_release);
	return 0;
}

static int hz2w_chrdev_tune(struct ptx_chrdev *chrdev, struct ptx_tune_params *params)
{
	struct hz2w_device *device = chrdev->priv;
	struct hz2w_rx_state *rx = hz2w_rx_of(chrdev);
	bool resume;
	int ret;

	if (!params || params->system != PTX_ISDB_T_SYSTEM)
		return -EINVAL;
	if (params->freq < HZ2W_MIN_FREQ_KHZ || params->freq > HZ2W_MAX_FREQ_KHZ)
		return -EINVAL;
	mutex_lock(&device->operation_lock);
	if (!atomic_read(&device->available) || !device->board_open || READ_ONCE(device->stopping)) {
		ret = -ENODEV;
		goto out;
	}
	/* 受信中の選局は、前のチャンネルの TS を引き継がないよう、いったん止めてから行う。受信の指定だけで、まだ始めていないときも、選局の後に始める。 */
	resume = rx->streaming || READ_ONCE(rx->capture_enabled);
	if (rx->streaming) {
		hz2w_stop_stream(device, rx);
		/* 止めるまでに溜まった未読の TS は前のチャンネルのものなので、次の read() で捨てさせる。
		 * 再開の後に記録すると、新しいチャンネルの TS まで捨てる */
		ptx_chrdev_discard_pending(chrdev);
	}
	rx->tuned = false;
	ret = hz2w_bus_lock(device);
	if (!ret) {
		ret = hz2w_rx_tune(&device->bridge, rx->tuner, params->freq * 1000U);
		mutex_unlock(&device->bus_lock);
	}
	if (!ret)
		rx->tuned = true;
	if (resume && !ret)
		ret = hz2w_start_stream(device, rx);
out:
	mutex_unlock(&device->operation_lock);
	return ret;
}

static int hz2w_chrdev_check_lock(struct ptx_chrdev *chrdev, bool *locked)
{
	struct hz2w_device *device = chrdev->priv;
	struct hz2w_rx_state *rx = hz2w_rx_of(chrdev);
	int ret;

	if (!locked)
		return -EINVAL;
	*locked = false;
	mutex_lock(&device->operation_lock);
	ret = hz2w_bus_lock(device);
	if (!ret) {
		ret = hz2w_rx_lock(&device->bridge, rx->tuner, locked, NULL, NULL);
		mutex_unlock(&device->bus_lock);
	}
	mutex_unlock(&device->operation_lock);
	return ret;
}

static int hz2w_chrdev_set_lnb_voltage(struct ptx_chrdev *chrdev, int voltage)
{
	(void)chrdev;
	return voltage == 0 ? 0 : -EOPNOTSUPP;
}

static int hz2w_chrdev_set_capture(struct ptx_chrdev *chrdev, bool capture)
{
	struct hz2w_device *device = chrdev->priv;
	struct hz2w_rx_state *rx = hz2w_rx_of(chrdev);
	int ret = 0;

	mutex_lock(&device->operation_lock);
	if (capture) {
		if (!atomic_read(&device->available) || !device->board_open || READ_ONCE(device->stopping)) {
			ret = -ENODEV;
			goto out;
		}
		WRITE_ONCE(rx->capture_enabled, true);
		/* 選局の前の開始は、選局の完了 (hz2w_chrdev_tune) まで、USB の受信を始めない */
		if (rx->tuned) {
			ret = hz2w_start_stream(device, rx);
			if (ret)
				WRITE_ONCE(rx->capture_enabled, false);
		}
	} else {
		WRITE_ONCE(rx->capture_enabled, false);
		ret = hz2w_stop_stream(device, rx);
	}
out:
	mutex_unlock(&device->operation_lock);
	return ret;
}

static int hz2w_chrdev_read_cnr_raw(struct ptx_chrdev *chrdev, u32 *value)
{
	struct hz2w_device *device = chrdev->priv;
	struct hz2w_rx_state *rx = hz2w_rx_of(chrdev);
	bool locked = false;
	int ret;

	if (!value)
		return -EINVAL;
	*value = 0;
	mutex_lock(&device->operation_lock);
	ret = hz2w_bus_lock(device);
	if (!ret) {
		ret = hz2w_rx_lock(&device->bridge, rx->tuner, &locked, NULL, NULL);
		if (!ret && !locked)
			ret = -EAGAIN;
		if (!ret)
			ret = hz2w_rx_cnr_raw(&device->bridge, rx->tuner, value);
		mutex_unlock(&device->bus_lock);
	}
	mutex_unlock(&device->operation_lock);
	return ret;
}

static int hz2w_chrdev_read_signal_strength(struct ptx_chrdev *chrdev, u32 *value)
{
	(void)chrdev;
	/* チューナーの強度の換算は未確認。 */
	if (!value)
		return -EINVAL;
	*value = 0;
	return -EOPNOTSUPP;
}

static const struct ptx_chrdev_operations hz2w_chrdev_ops = {
	.init = hz2w_chrdev_init,
	.term = hz2w_chrdev_term,
	.open = hz2w_chrdev_open,
	.release = hz2w_chrdev_release,
	.tune = hz2w_chrdev_tune,
	.check_lock = hz2w_chrdev_check_lock,
	.set_stream_id = NULL,
	.set_lnb_voltage = hz2w_chrdev_set_lnb_voltage,
	.set_capture = hz2w_chrdev_set_capture,
	.read_signal_strength = hz2w_chrdev_read_signal_strength,
	.read_cnr = NULL,
	.read_cnr_raw = hz2w_chrdev_read_cnr_raw,
};

/* ---- 寿命 ---- */

static void hz2w_device_release(struct kref *kref)
{
	struct hz2w_device *device = container_of(kref, struct hz2w_device, kref);
	unsigned int i;

	for (i = 0; i < HZ2W_CHRDEV_NUM; i++) {
		struct hz2w_rx_state *rx = &device->rx[i];

		if (rx->streaming)
			itedtv_bus_stop_streaming(&rx->stream_bus);
		if (rx->bus_initialized)
			itedtv_bus_term(&rx->stream_bus);
		kvfree(rx->aligner);
		kvfree(rx->ts_output);
	}
	mutex_destroy(&device->bus_lock);
	mutex_destroy(&device->operation_lock);
	put_device(device->dev);
	complete(device->quit_completion);
}

/* 閉じる手順を送る。機器が消えていれば、何も送らない。周期処理は、この後で止める。 */
static void hz2w_close_board(struct hz2w_device *device)
{
	mutex_lock(&device->bus_lock);
	if (device->board_open) {
		if (atomic_read(&device->available)) {
			hz2w_card_power_down(&device->card);
			hz2w_board_close(&device->bridge);
		}
		device->board_open = false;
	}
	hz2w_card_discard(&device->card);
	mutex_unlock(&device->bus_lock);
}

int hz2w_device_init(struct hz2w_device *device, struct device *dev, struct usb_interface *intf,
		     struct ptx_chrdev_context *chrdev_ctx, struct completion *quit_completion)
{
	/* ptx_chrdev_context_add_group は、系統の数だけの設定の配列を受け取る */
	struct ptx_chrdev_config chrdev_config[HZ2W_CHRDEV_NUM] = { 0 };
	struct ptx_chrdev_group_config group_config = { 0 };
	struct ptx_chrdev_group *chrdev_group;
	struct usb_device *usb_dev;
	unsigned int i;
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
	mutex_init(&device->bus_lock);
	for (i = 0; i < HZ2W_CHRDEV_NUM; i++) {
		struct hz2w_rx_state *rx = &device->rx[i];

		rx->device = device;
		rx->tuner = i;
		rx->aligner = kvzalloc(sizeof(*rx->aligner), GFP_KERNEL);
		rx->ts_output = kvzalloc(HZ2W_ALIGNED_OUT_SIZE, GFP_KERNEL);
		if (!rx->aligner || !rx->ts_output) {
			ret = -ENOMEM;
			goto fail_device;
		}
		rx->stream_bus.dev = dev;
		rx->stream_bus.type = ITEDTV_BUS_USB;
		rx->stream_bus.usb.dev = usb_dev;
		rx->stream_bus.usb.ctrl_timeout = HZ2W_CTRL_TIMEOUT_MS;
		rx->stream_bus.usb.streaming.endpoint = HZ2W_RX_BULK_ENDPOINT(i);
		rx->stream_bus.usb.streaming.urb_buffer_size = HZ2W_URB_SIZE;
		rx->stream_bus.usb.streaming.urb_num = HZ2W_URB_COUNT;
		rx->stream_bus.usb.streaming.no_dma = px4_usb_params.no_dma;
		ret = itedtv_bus_init(&rx->stream_bus);
		if (ret)
			goto fail_device;
		rx->bus_initialized = true;
	}
	asv5211_bridge_init(&device->bridge, &hz2w_operations, device);
	hz2w_card_init(&device->card, &device->bridge);
	/*
	 * カードの電源投入で ASIE5606B を初期値へ戻さない。レジスタ 0x05 と 0x10-0x1f は TS の暗号の設定で、戻すと TS が壊れる
	 * (QRS-UT100B と同じ)。
	 */
	device->card.keep_ic_state = true;
	/* 起動中も制御転送を受け付ける。失敗したら閉じる手順で戻す。 */
	atomic_set(&device->available, 1);
	mutex_lock(&device->bus_lock);
	ret = hz2w_board_open(&device->bridge);
	if (ret) {
		dev_err(dev, "HZ2W board setup failed: %d\n", ret);
		/* 起動の途中まで進むと、周期処理を始めない限り約 20 秒で機器が消えるため、閉じる手順で戻す。 */
		hz2w_board_close(&device->bridge);
		mutex_unlock(&device->bus_lock);
		goto fail_board;
	}
	device->board_open = true;
	mutex_unlock(&device->bus_lock);
	device->keepalive_task = kthread_run(hz2w_keepalive_thread, device, "hz2w_keepalive");
	if (IS_ERR(device->keepalive_task)) {
		ret = PTR_ERR(device->keepalive_task);
		device->keepalive_task = NULL;
		hz2w_close_board(device);
		goto fail_board;
	}
	/*
	 * 復調器の初期化と解除は、カードを使えるようにする前に、1 回だけ行う。解除は、1 系統目のカードへセッションの命令
	 * (IFS 要求とカード情報) を送るため、カードの T=1 のセッションが開いている間に行うと、そのセッションが壊れる。
	 * 0x34 は 0x30 の初期化で作られる状態に依存するため、0x30 を先に初期化する。
	 */
	mutex_lock(&device->bus_lock);
	ret = 0;
	for (i = 0; !ret && i < HZ2W_CHRDEV_NUM; i++)
		ret = hz2w_rx_demod_init(&device->bridge, i);
	if (!ret)
		ret = hz2w_rx_unlock(&device->bridge);
	mutex_unlock(&device->bus_lock);
	if (ret) {
		dev_err(dev, "HZ2W receiver setup failed: %d\n", ret);
		goto fail_keepalive;
	}

	for (i = 0; i < HZ2W_CHRDEV_NUM; i++) {
		chrdev_config[i].system_cap = PTX_ISDB_T_SYSTEM;
		chrdev_config[i].ops = &hz2w_chrdev_ops;
		chrdev_config[i].ringbuf_size = 188 * px4_device_params.tsdev_max_packets;
		chrdev_config[i].ringbuf_threshold_size = chrdev_config[i].ringbuf_size / 10;
		chrdev_config[i].priv = device;
	}
	group_config.owner_kref = &device->kref;
	group_config.owner_kref_release = hz2w_device_release;
	group_config.reserved = false;
	group_config.minor_base = 0;
	group_config.chrdev_num = HZ2W_CHRDEV_NUM;
	group_config.chrdev_config = chrdev_config;
	ret = ptx_chrdev_context_add_group(chrdev_ctx, dev, &group_config, &chrdev_group);
	if (ret)
		goto fail_keepalive;
	device->chrdev_group = chrdev_group;
	for (i = 0; i < HZ2W_CHRDEV_NUM; i++)
		device->rx[i].chrdev = &chrdev_group->chrdev[i];
	{
		struct px4_card_backend card_backend = {
			.it930x = NULL,
			.operations = &hz2w_card_operations,
			.lock = &device->operation_lock,
			.available = &device->available,
			.context = device,
		};

		ret = px4_card_register(dev, &card_backend, &device->card_dev);
		if (ret)
			dev_warn(dev, "Card reader registration failed: %d\n", ret);
	}
	dev_info(dev, "HZ2W receivers registered (tuners 0 and 1, bulk IN 0x81 and 0x82)\n");
	return 0;

fail_keepalive:
	hz2w_close_board(device);
	hz2w_stop_keepalive(device);
fail_board:
	atomic_set(&device->available, 0);
fail_device:
	for (i = 0; i < HZ2W_CHRDEV_NUM; i++) {
		struct hz2w_rx_state *rx = &device->rx[i];

		if (rx->bus_initialized) {
			itedtv_bus_term(&rx->stream_bus);
			rx->bus_initialized = false;
		}
		kvfree(rx->aligner);
		kvfree(rx->ts_output);
	}
	mutex_destroy(&device->bus_lock);
	mutex_destroy(&device->operation_lock);
	put_device(dev);
	return ret;
}

void hz2w_device_term(struct hz2w_device *device)
{
	unsigned int i;

	/*
	 * カードを外し、受信を止めて、機器へ閉じる手順を送ってから、周期処理を止め、受付を閉じる。
	 * 閉じる手順を送らずに周期処理を止めると、機器が USB から消え、挿し直すまで現れない。
	 * 機器が取り外されたときは、USB コアが転送を速やかに失敗させるので、手順は短時間で終わる。
	 */
	WRITE_ONCE(device->stopping, true);
	px4_card_unregister(device->card_dev);
	device->card_dev = NULL;
	mutex_lock(&device->operation_lock);
	for (i = 0; i < HZ2W_CHRDEV_NUM; i++) {
		WRITE_ONCE(device->rx[i].capture_enabled, false);
		hz2w_stop_stream(device, &device->rx[i]);
	}
	mutex_unlock(&device->operation_lock);
	hz2w_close_board(device);
	hz2w_stop_keepalive(device);
	mutex_lock(&device->operation_lock);
	atomic_xchg(&device->available, 0);
	mutex_unlock(&device->operation_lock);
	ptx_chrdev_group_destroy(device->chrdev_group);
	kref_put(&device->kref, hz2w_device_release);
}
