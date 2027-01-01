// SPDX-License-Identifier: GPL-2.0-only
/*
 * Astrometa T2hybrid (15f4:0135、CX23102 / MN88473 / R828D) の Linux バックエンド。ISDB-C だけを受信する。
 *
 * 機器の仕組みと検証の範囲は docs/devices/t2hybrid.md。USB の制御転送は共通層
 * (driver/common/t2hybrid/) へ ops で渡し、TS はインターフェース 2 の isochronous エンドポイント (0x81) から
 * 受ける。標準の cx231xx はインターフェース 1、このドライバーはインターフェース 2 に一致するため、
 * cx231xx が bind 済みでも両方が接続できる。両者は制御エンドポイントを共有するので、同時に操作しないこと。
 * このドライバーはインターフェース 2 だけを受け持ち、他のインターフェースと制御エンドポイントは共通層が共有して使う。
 */

#include "print_format.h"
#include "t2hybrid_device.h"

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/usb.h>

#include "px4_device_params.h"

#define T2HYBRID_CTRL_TIMEOUT_MS 1000U
#define T2HYBRID_CTRL_MAX_LENGTH 256U
#define T2HYBRID_DEMOD_FIRMWARE "dvb-demod-mn88473-01.fw"
/*
 * 選局に使う周波数 (kHz) の範囲。公式と標準の cx231xx の双方で、これより外は受信できない (調査メモ)。
 * 下限は 93 MHz (ISDB-C の C13 ch の下の VHF 1ch)、上限は UHF 62ch。
 */
#define T2HYBRID_MIN_FREQ_KHZ 93000U
#define T2HYBRID_MAX_FREQ_KHZ 773000U
/*
 * チューナーの IMR (レジスタ 0x08、0x09 の下位 6 ビット)。公式の採取では周波数帯と実行ごとに値が違い、
 * 対応は確認できていない。初期化の途中の値と最初の選局の値は、採取で最も多かった組を使う。
 */
#define T2HYBRID_INIT_IMR_GAIN 0x22
#define T2HYBRID_INIT_IMR_PHASE 0x00
#define T2HYBRID_TUNE_IMR_GAIN 0x23
#define T2HYBRID_TUNE_IMR_PHASE 0x21
/* 1 回の選局全体の期限 (チューナーの初期化と校正を含む冷えた状態の開始が、最長で約 3 秒) */
#define T2HYBRID_TUNE_DEADLINE_MS 8000U
/* 完了処理から出し直せなかった ISO URB を、ワークで出し直す間隔 */
#define T2HYBRID_RESUBMIT_RETRY_MS 10U

static void t2hybrid_device_release(struct kref *kref);

/* ---- 制御転送 ---- */

static u64 t2hybrid_now_ms(void)
{
	return div_u64(ktime_get_ns(), NSEC_PER_MSEC);
}

/* 呼び出し側は operation_lock を持つ */
static int t2hybrid_ops_control(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buffer,
				u16 length, u32 timeout_ms)
{
	struct t2hybrid_device *device = priv;
	unsigned int pipe;
	u8 *bounce = NULL;
	int ret;

	if (!device || !device->usb_dev || !atomic_read(&device->available))
		return -ENODEV;
	if (length > T2HYBRID_CTRL_MAX_LENGTH || (length && !buffer))
		return -EINVAL;
	pipe = (request_type & USB_DIR_IN) ? usb_rcvctrlpipe(device->usb_dev, 0) : usb_sndctrlpipe(device->usb_dev, 0);
	if (length) {
		/* 制御転送のバッファは DMA の対象なので、スタック上の配列は渡せない。ヒープの一時領域を経由する。 */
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

static void t2hybrid_ops_msleep(void *priv, unsigned int milliseconds)
{
	(void)priv;
	msleep(milliseconds);
}

static u64 t2hybrid_ops_now_ms(void *priv)
{
	(void)priv;
	return t2hybrid_now_ms();
}

static const struct t2hybrid_ops t2hybrid_operations = {
	.control = t2hybrid_ops_control,
	.msleep = t2hybrid_ops_msleep,
	.now_ms = t2hybrid_ops_now_ms,
	.log = NULL,
};

/* ---- TS の経路 ---- */

static void t2hybrid_stream_emit(void *context, const t230c_ts_u8 *packet)
{
	struct t2hybrid_stream_context *stream = context;

	memcpy(stream->output_buffer + stream->output_size, packet, T230C_TS_PACKET_SIZE);
	stream->output_size += T230C_TS_PACKET_SIZE;
	if (stream->output_size == sizeof(stream->output_buffer)) {
		ptx_chrdev_put_stream(stream->chrdev, stream->output_buffer, stream->output_size);
		stream->output_size = 0;
	}
}

/* URB の完了処理から呼ぶ。1 パケット (マイクロフレーム) 分の TS を、188 バイトの境界へそろえて渡す。 */
static void t2hybrid_stream_feed(struct t2hybrid_stream_context *stream, const u8 *data, size_t size)
{
	unsigned long flags;

	spin_lock_irqsave(&stream->lock, flags);
	if (READ_ONCE(stream->device->capture_enabled))
		t230c_ts_sync_push(&stream->synchronizer, data, size, t2hybrid_stream_emit, stream);
	spin_unlock_irqrestore(&stream->lock, flags);
}

/*
 * 異常な ISO パケットを捨てた位置。前後の断片は、バイト列として連続しない。同期済みの状態では、同期層は先頭の
 * 同期バイトと長さしか確認しないため、残った端数に次の断片を連結すると、混成パケットを出力する。
 * 端数を捨てて、次の境界から同期し直す。欠落のない短い転送では、端数を保持する必要があるため、呼ばない。
 */
static void t2hybrid_stream_gap(struct t2hybrid_stream_context *stream)
{
	unsigned long flags;

	spin_lock_irqsave(&stream->lock, flags);
	t230c_ts_sync_reset(&stream->synchronizer);
	spin_unlock_irqrestore(&stream->lock, flags);
}

static void t2hybrid_stream_flush(struct t2hybrid_stream_context *stream)
{
	unsigned long flags;

	spin_lock_irqsave(&stream->lock, flags);
	if (stream->output_size) {
		ptx_chrdev_put_stream(stream->chrdev, stream->output_buffer, stream->output_size);
		stream->output_size = 0;
	}
	spin_unlock_irqrestore(&stream->lock, flags);
}

static void t2hybrid_iso_complete(struct urb *urb)
{
	struct t2hybrid_iso_urb *iso = urb->context;
	struct t2hybrid_device *device = iso->device;
	unsigned int i;
	int ret;

	/* 取り消しと切断では出し直さない。それ以外の失敗は、パケットごとの状態で数えて続ける。 */
	if (urb->status == -ENOENT || urb->status == -ECONNRESET || urb->status == -ESHUTDOWN ||
	    urb->status == -ENODEV)
		return;
	if (urb->status) {
		atomic_inc(&device->iso_errors);
		t2hybrid_stream_gap(&device->stream);
	}
	for (i = 0; i < (unsigned int)urb->number_of_packets; i++) {
		struct usb_iso_packet_descriptor *desc = &urb->iso_frame_desc[i];

		if (desc->status) {
			atomic_inc(&device->iso_errors);
			t2hybrid_stream_gap(&device->stream);
		} else if (desc->actual_length) {
			t2hybrid_stream_feed(&device->stream, (u8 *)urb->transfer_buffer + desc->offset,
					     desc->actual_length);
		}
		desc->status = 0;
		desc->actual_length = 0;
	}
	t2hybrid_stream_flush(&device->stream);
	if (!atomic_read(&device->iso_running))
		return;
	ret = usb_submit_urb(urb, GFP_ATOMIC);
	if (ret && ret != -ENODEV && ret != -ESHUTDOWN) {
		atomic_inc(&device->iso_resubmit_failures);
		/*
		 * 完了処理から出し直せない URB は、この URB が戻らない限り次の完了処理が来ない。4 本すべてが失敗すると
		 * 受信が止まったまま、受信中の状態だけが残るため、ワークで出し直す。
		 */
		atomic_set(&iso->need_resubmit, 1);
		schedule_delayed_work(&device->resubmit_work, msecs_to_jiffies(T2HYBRID_RESUBMIT_RETRY_MS));
	}
}

static void t2hybrid_iso_resubmit_work(struct work_struct *work)
{
	struct t2hybrid_device *device = container_of(to_delayed_work(work), struct t2hybrid_device, resubmit_work);
	bool retry = false;
	unsigned int i;

	for (i = 0; i < T2HYBRID_ISO_URB_NUM; i++) {
		struct t2hybrid_iso_urb *iso = &device->iso[i];
		int ret;

		/* 停止の処理が iso_running を 0 にした後は、新しい URB を出さない (停止側がこのワークの終了を待つ) */
		if (!atomic_read(&device->iso_running))
			return;
		/*
		 * 要求は送信の前に取り出す。送信が成功した直後に完了処理が走り、出し直しに失敗して要求を立てることがあり、
		 * 送信の後に 0 へ戻すと、その要求が消えて、予約済みのワークが何も出さず、この URB が失われる。
		 * 失敗して戻っていない URB の要求だけを、再試行のために 1 へ戻す (成功時と切断では変更しない)。
		 */
		if (!atomic_xchg(&iso->need_resubmit, 0))
			continue;
		ret = usb_submit_urb(iso->urb, GFP_KERNEL);
		if (ret && ret != -ENODEV && ret != -ESHUTDOWN) {
			atomic_set(&iso->need_resubmit, 1);
			atomic_inc(&device->iso_resubmit_failures);
			retry = true;
		}
	}
	if (retry && atomic_read(&device->iso_running)) {
		dev_warn_ratelimited(device->dev, "T2hybrid: ISO URB の出し直しに失敗しています。再試行します\n");
		schedule_delayed_work(&device->resubmit_work, msecs_to_jiffies(T2HYBRID_RESUBMIT_RETRY_MS));
	}
}

static void t2hybrid_iso_free(struct t2hybrid_device *device)
{
	unsigned int i;

	for (i = 0; i < T2HYBRID_ISO_URB_NUM; i++) {
		struct t2hybrid_iso_urb *iso = &device->iso[i];

		usb_free_urb(iso->urb);
		iso->urb = NULL;
		kfree(iso->buffer);
		iso->buffer = NULL;
	}
}

static void t2hybrid_iso_kill(struct t2hybrid_device *device)
{
	unsigned int i;

	atomic_set(&device->iso_running, 0);
	for (i = 0; i < T2HYBRID_ISO_URB_NUM; i++)
		usb_kill_urb(device->iso[i].urb);
	/*
	 * 完了処理が出し直しワークを予約した後に、URB を解放してはならない。URB を止めて完了処理の終了を待ってから、
	 * ワークの終了を待ち、ワークが出した URB をもう一度止める (ワークは iso_running が 0 なら新しく出さない)。
	 */
	cancel_delayed_work_sync(&device->resubmit_work);
	for (i = 0; i < T2HYBRID_ISO_URB_NUM; i++) {
		atomic_set(&device->iso[i].need_resubmit, 0);
		usb_kill_urb(device->iso[i].urb);
	}
}

/* 呼び出し側は operation_lock を持つ。代替設定を切り替えた後で呼ぶ。 */
static int t2hybrid_iso_start(struct t2hybrid_device *device)
{
	struct usb_host_endpoint *ep;
	unsigned int pipe = usb_rcvisocpipe(device->usb_dev, CX23102_TS_ENDPOINT & 0x0f);
	unsigned int i, j;
	int ret;

	ep = usb_pipe_endpoint(device->usb_dev, pipe);
	if (!ep)
		return -ENODEV;
	atomic_set(&device->iso_errors, 0);
	atomic_set(&device->iso_resubmit_failures, 0);
	for (i = 0; i < T2HYBRID_ISO_URB_NUM; i++) {
		struct t2hybrid_iso_urb *iso = &device->iso[i];
		struct urb *urb;

		iso->device = device;
		atomic_set(&iso->need_resubmit, 0);
		iso->buffer = kmalloc(T2HYBRID_ISO_PACKETS * T2HYBRID_ISO_PACKET_SIZE, GFP_KERNEL);
		urb = usb_alloc_urb(T2HYBRID_ISO_PACKETS, GFP_KERNEL);
		if (!iso->buffer || !urb) {
			usb_free_urb(urb);
			ret = -ENOMEM;
			goto fail;
		}
		iso->urb = urb;
		urb->dev = device->usb_dev;
		urb->pipe = pipe;
		urb->interval = ep->desc.bInterval;
		urb->transfer_flags = URB_ISO_ASAP;
		urb->transfer_buffer = iso->buffer;
		urb->transfer_buffer_length = T2HYBRID_ISO_PACKETS * T2HYBRID_ISO_PACKET_SIZE;
		urb->number_of_packets = T2HYBRID_ISO_PACKETS;
		urb->complete = t2hybrid_iso_complete;
		urb->context = iso;
		for (j = 0; j < T2HYBRID_ISO_PACKETS; j++) {
			urb->iso_frame_desc[j].offset = j * T2HYBRID_ISO_PACKET_SIZE;
			urb->iso_frame_desc[j].length = T2HYBRID_ISO_PACKET_SIZE;
		}
	}
	t230c_ts_sync_reset(&device->stream.synchronizer);
	device->stream.output_size = 0;
	atomic_set(&device->iso_running, 1);
	for (i = 0; i < T2HYBRID_ISO_URB_NUM; i++) {
		ret = usb_submit_urb(device->iso[i].urb, GFP_KERNEL);
		if (ret)
			goto fail_running;
	}
	return 0;

fail_running:
	t2hybrid_iso_kill(device);
fail:
	t2hybrid_iso_free(device);
	return ret;
}

/* 受信を始める。代替設定を 4 にして、ストリームのレジスタを設定してから、URB を出す。呼び出し側は operation_lock を持つ。 */
static int t2hybrid_start_stream(struct t2hybrid_device *device)
{
	int ret;

	if (device->streaming)
		return 0;
	if (!atomic_read(&device->available) || !device->started)
		return -ENODEV;
	ret = usb_set_interface(device->usb_dev, device->interface_number, CX23102_TS_ALT_OFFICIAL);
	if (ret)
		return ret;
	device->alt_restore_pending = false;
	ret = cx23102_ts_start(&device->core.bridge);
	if (ret)
		goto fail_alt;
	ret = t2hybrid_iso_start(device);
	if (ret)
		goto fail_alt;
	device->streaming = true;
	return 0;

fail_alt:
	if (atomic_read(&device->available))
		usb_set_interface(device->usb_dev, device->interface_number, 0);
	return ret;
}

/* URB を止め、代替設定を 0 へ戻す。切断の後は、機器へ書かない。 */
static int t2hybrid_stop_stream(struct t2hybrid_device *device)
{
	int ret = 0;

	if (!device->streaming && !device->alt_restore_pending)
		return 0;
	if (device->streaming) {
		t2hybrid_iso_kill(device);
		if (atomic_read(&device->iso_errors) || atomic_read(&device->iso_resubmit_failures))
			dev_info(device->dev, "T2hybrid: ISO errors %d, resubmit failures %d\n",
				 atomic_read(&device->iso_errors), atomic_read(&device->iso_resubmit_failures));
		t2hybrid_iso_free(device);
		device->streaming = false;
	}
	/*
	 * 代替設定 0 への切り替えに失敗すると、失敗後にどの代替設定が有効かは保証されない。URB は回収済みなので、
	 * 次の停止の要求では、切り替えだけをやり直す。切断済みなら、機器へ書けないため、やり直しは不要。
	 */
	if (atomic_read(&device->available)) {
		ret = usb_set_interface(device->usb_dev, device->interface_number, 0);
		device->alt_restore_pending = ret != 0;
	} else {
		device->alt_restore_pending = false;
	}
	return ret;
}

/* ---- ptx_chrdev ---- */

static int t2hybrid_chrdev_init(struct ptx_chrdev *chrdev)
{
	(void)chrdev;
	return 0;
}

static int t2hybrid_chrdev_term(struct ptx_chrdev *chrdev)
{
	(void)chrdev;
	return 0;
}

static int t2hybrid_chrdev_open(struct ptx_chrdev *chrdev)
{
	struct t2hybrid_device *device = chrdev->priv;
	int ret;

	mutex_lock(&device->operation_lock);
	ret = atomic_read(&device->available) ? 0 : -ENODEV;
	mutex_unlock(&device->operation_lock);
	if (!ret)
		kref_get(&device->kref);
	return ret;
}

static int t2hybrid_chrdev_release(struct ptx_chrdev *chrdev)
{
	struct t2hybrid_device *device = chrdev->priv;

	mutex_lock(&device->operation_lock);
	WRITE_ONCE(device->capture_enabled, false);
	t2hybrid_stop_stream(device);
	mutex_unlock(&device->operation_lock);
	kref_put(&device->kref, t2hybrid_device_release);
	return 0;
}

static int t2hybrid_chrdev_tune(struct ptx_chrdev *chrdev, struct ptx_tune_params *params)
{
	struct t2hybrid_device *device = chrdev->priv;
	bool resume;
	int ret;

	if (!params || params->system != PTX_ISDB_C_SYSTEM)
		return -EINVAL;
	if (params->freq < T2HYBRID_MIN_FREQ_KHZ || params->freq > T2HYBRID_MAX_FREQ_KHZ)
		return -EINVAL;
	mutex_lock(&device->operation_lock);
	if (!atomic_read(&device->available)) {
		ret = -ENODEV;
		goto out;
	}
	/* 受信中の選局は、前のチャンネルの TS と端数を引き継がないよう、いったん止めてから行う */
	/*
	 * 再開の判断は、URB が動いているかではなく、上位層が受信を求めているか (capture_enabled) で行う。
	 * 選局に失敗した後は URB が止まったまま受信の要求だけが残るため、同じ選局の再試行で URB を再開できなければ、
	 * チューナーがロックしても TS が届かず、再試行は EAGAIN になり続ける。
	 */
	resume = READ_ONCE(device->capture_enabled);
	if (device->streaming) {
		t2hybrid_stop_stream(device);
		/* 止めるまでに溜まった未読の TS は前のチャンネルのものなので、次の read() で捨てさせる。
		 * 再開の後に記録すると、新しいチャンネルの TS まで捨てる */
		ptx_chrdev_discard_pending(chrdev);
	}
	t2hybrid_set_deadline(&device->core, t2hybrid_now_ms() + T2HYBRID_TUNE_DEADLINE_MS);
	if (!device->started) {
		ret = t2hybrid_start(&device->core, params->freq, T2HYBRID_INIT_IMR_GAIN, T2HYBRID_INIT_IMR_PHASE,
				     T2HYBRID_TUNE_IMR_GAIN, T2HYBRID_TUNE_IMR_PHASE);
		device->started = !ret;
	} else {
		ret = t2hybrid_tune(&device->core, params->freq);
	}
	t2hybrid_set_deadline(&device->core, ~(u64)0);
	/* 選局の途中で失敗すると、チューナーの状態が分からない。次の選局は、初期化から始める。 */
	if (ret) {
		device->started = false;
		if (ret == -ENODEV)
			atomic_set(&device->available, 0);
	}
	if (resume) {
		const int restart_ret = t2hybrid_start_stream(device);

		if (!ret)
			ret = restart_ret;
	}
out:
	mutex_unlock(&device->operation_lock);
	return ret;
}

static int t2hybrid_chrdev_check_lock(struct ptx_chrdev *chrdev, bool *locked)
{
	struct t2hybrid_device *device = chrdev->priv;
	int ret;

	if (!locked)
		return -EINVAL;
	*locked = false;
	mutex_lock(&device->operation_lock);
	if (!atomic_read(&device->available) || !device->started) {
		ret = -ENODEV;
		goto out;
	}
	ret = t2hybrid_read_lock(&device->core, locked);
out:
	mutex_unlock(&device->operation_lock);
	return ret;
}

static int t2hybrid_chrdev_set_capture(struct ptx_chrdev *chrdev, bool capture)
{
	struct t2hybrid_device *device = chrdev->priv;
	int ret = 0;

	mutex_lock(&device->operation_lock);
	if (capture) {
		if (!atomic_read(&device->available) || !device->started) {
			ret = -ENODEV;
			goto out;
		}
		WRITE_ONCE(device->capture_enabled, true);
		ret = t2hybrid_start_stream(device);
		if (ret)
			WRITE_ONCE(device->capture_enabled, false);
	} else {
		WRITE_ONCE(device->capture_enabled, false);
		ret = t2hybrid_stop_stream(device);
	}
out:
	mutex_unlock(&device->operation_lock);
	return ret;
}

/* C/N を、0.001 dB 単位の値のまま返す (ISDB-C のロールオフで成り立つかは未確認の暫定値なので、表示用)。 */
static int t2hybrid_chrdev_read_cnr_raw(struct ptx_chrdev *chrdev, u32 *value)
{
	struct t2hybrid_device *device = chrdev->priv;
	bool locked = false;
	s32 cnr = 0;
	int ret;

	if (!value)
		return -EINVAL;
	*value = 0;
	mutex_lock(&device->operation_lock);
	if (!atomic_read(&device->available) || !device->started) {
		ret = -ENODEV;
		goto out;
	}
	ret = t2hybrid_read_lock(&device->core, &locked);
	if (!ret && !locked)
		ret = -EAGAIN;
	if (!ret)
		ret = t2hybrid_read_cnr(&device->core, &cnr);
	if (!ret)
		*value = cnr > 0 ? (u32)cnr : 0;
out:
	mutex_unlock(&device->operation_lock);
	return ret;
}

static const struct ptx_chrdev_operations t2hybrid_chrdev_ops = {
	.init = t2hybrid_chrdev_init,
	.term = t2hybrid_chrdev_term,
	.open = t2hybrid_chrdev_open,
	.release = t2hybrid_chrdev_release,
	.tune = t2hybrid_chrdev_tune,
	.check_lock = t2hybrid_chrdev_check_lock,
	.set_stream_id = NULL,
	.set_lnb_voltage = NULL,
	.set_capture = t2hybrid_chrdev_set_capture,
	.read_signal_strength = NULL,
	.read_cnr = NULL,
	.read_cnr_raw = t2hybrid_chrdev_read_cnr_raw,
};

/* ---- 寿命 ---- */

static void t2hybrid_device_release(struct kref *kref)
{
	struct t2hybrid_device *device = container_of(kref, struct t2hybrid_device, kref);

	if (device->streaming) {
		t2hybrid_iso_kill(device);
		t2hybrid_iso_free(device);
	}
	mutex_destroy(&device->operation_lock);
	put_device(device->dev);
	complete(device->quit_completion);
}

int t2hybrid_device_init(struct t2hybrid_device *device, struct device *dev, struct usb_interface *intf,
			 struct ptx_chrdev_context *chrdev_ctx, struct completion *quit_completion)
{
	struct ptx_chrdev_config chrdev_config = { 0 };
	struct ptx_chrdev_group_config group_config = { 0 };
	struct ptx_chrdev_group *chrdev_group;
	const struct firmware *firmware = NULL;
	struct usb_device *usb_dev;
	int ret;

	if (!device || !dev || !intf || !chrdev_ctx || !quit_completion)
		return -EINVAL;
	usb_dev = interface_to_usbdev(intf);
	/* 受け持つのは、TS の isochronous エンドポイントを持つインターフェース 2 だけ */
	if (intf->cur_altsetting->desc.bInterfaceNumber != CX23102_TS_INTERFACE)
		return -ENODEV;
	ret = usb_set_interface(usb_dev, CX23102_TS_INTERFACE, 0);
	if (ret)
		return ret;
	memset(device, 0, sizeof(*device));
	get_device(dev);
	kref_init(&device->kref);
	atomic_set(&device->available, 0);
	atomic_set(&device->iso_running, 0);
	INIT_DELAYED_WORK(&device->resubmit_work, t2hybrid_iso_resubmit_work);
	device->dev = dev;
	device->usb_dev = usb_dev;
	device->interface_number = CX23102_TS_INTERFACE;
	device->quit_completion = quit_completion;
	mutex_init(&device->operation_lock);
	device->stream.device = device;
	spin_lock_init(&device->stream.lock);
	ret = t230c_ts_sync_init(&device->stream.synchronizer, device->stream.sync_buffer,
				 sizeof(device->stream.sync_buffer));
	if (ret)
		goto fail_device_ref;
	t2hybrid_init(&device->core, &t2hybrid_operations, device, T2HYBRID_CTRL_TIMEOUT_MS);

	ret = request_firmware(&firmware, T2HYBRID_DEMOD_FIRMWARE, dev);
	if (ret) {
		dev_err(dev, "T2hybrid: request_firmware(%s) failed (%d)\n", T2HYBRID_DEMOD_FIRMWARE, ret);
		goto fail_device_ref;
	}
	atomic_set(&device->available, 1);
	mutex_lock(&device->operation_lock);
	t2hybrid_set_deadline(&device->core, t2hybrid_now_ms() + T2HYBRID_TUNE_DEADLINE_MS);
	ret = t2hybrid_load_demod_firmware(&device->core, firmware->data, firmware->size);
	t2hybrid_set_deadline(&device->core, ~(u64)0);
	mutex_unlock(&device->operation_lock);
	release_firmware(firmware);
	if (ret) {
		dev_err(dev, "T2hybrid: demodulator initialization failed (%d)\n", ret);
		goto fail_available;
	}

	chrdev_config.system_cap = PTX_ISDB_C_SYSTEM;
	chrdev_config.ops = &t2hybrid_chrdev_ops;
	chrdev_config.ringbuf_size = 188 * px4_device_params.tsdev_max_packets;
	chrdev_config.ringbuf_threshold_size = chrdev_config.ringbuf_size / 10;
	chrdev_config.priv = device;
	group_config.owner_kref = &device->kref;
	group_config.owner_kref_release = t2hybrid_device_release;
	group_config.reserved = false;
	group_config.minor_base = 0;
	group_config.chrdev_num = T2HYBRID_CHRDEV_NUM;
	group_config.chrdev_config = &chrdev_config;
	/*
	 * デバイスファイルは add_group の中で公開される。公開の直後に別の CPU が開いて選局すると、
	 * stream.chrdev を設定する前に TS の受信が始まり、完了処理が NULL を逆参照する。open、tune、set_capture は
	 * operation_lock を取るため、設定が終わるまでこのロックを保持して、それらを待たせる。
	 */
	mutex_lock(&device->operation_lock);
	ret = ptx_chrdev_context_add_group(chrdev_ctx, dev, &group_config, &chrdev_group);
	if (ret) {
		mutex_unlock(&device->operation_lock);
		goto fail_available;
	}
	device->chrdev_group = chrdev_group;
	device->chrdev = &chrdev_group->chrdev[0];
	device->stream.chrdev = device->chrdev;
	mutex_unlock(&device->operation_lock);
	dev_info(dev, "Astrometa T2hybrid receiver registered (ISDB-C, isochronous IN 0x81)\n");
	return 0;

fail_available:
	atomic_set(&device->available, 0);
fail_device_ref:
	mutex_destroy(&device->operation_lock);
	put_device(dev);
	return ret;
}

void t2hybrid_device_term(struct t2hybrid_device *device)
{
	/*
	 * 新しい要求の受付を止め、受信を止めてから、デバイスファイルを閉じる。
	 * 切断のときは、USB コアが転送を速やかに失敗させるので、制御転送は短時間で終わる。
	 */
	mutex_lock(&device->operation_lock);
	WRITE_ONCE(device->capture_enabled, false);
	atomic_xchg(&device->available, 0);
	t2hybrid_set_available(&device->core, false);
	t2hybrid_stop_stream(device);
	mutex_unlock(&device->operation_lock);
	ptx_chrdev_group_destroy(device->chrdev_group);
	kref_put(&device->kref, t2hybrid_device_release);
}

MODULE_FIRMWARE(T2HYBRID_DEMOD_FIRMWARE);
