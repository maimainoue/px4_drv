// SPDX-License-Identifier: GPL-2.0-only
/*
 * 慶安 KTV-FSUSB2N / KTV-FSPCIE (EM2874、MB86A20S、TDA18211HD/C2、内蔵 B-CAS スロット。USB 0511:0029) の Linux バックエンド。
 *
 * 機器の仕組みと検証の範囲は docs/20261206_fsusb2n_receiver_design.md。USB の制御転送は共通層 (driver/common/bridge/em2874.h、
 * driver/common/fsusb2n/) へ ops で渡し、このファイルは、制御転送、時刻、待ち、TS の受信 (インターフェース 0 の代替設定 1 の
 * bulk IN 0x84)、ptx_chrdev、内蔵カードの公開を受け持つ。受信できるのは UHF 13〜62ch の 1 系統。
 * ホスト (host/devices/fsusb2n_device.cpp) と同じ順序と契約で動く。
 */

#include "print_format.h"
#include "fsusb2n_device.h"

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/sched/signal.h>
#include <linux/math64.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/usb.h>
#include <linux/vmalloc.h>

#include "px4_device_params.h"
#include "px4_usb_params.h"

#define FSUSB2N_CTRL_TIMEOUT_MS 1000U
#define FSUSB2N_CTRL_MAX_LENGTH 256U
/* TS のインターフェースと、開始、停止の代替設定 (観測) */
#define FSUSB2N_TS_INTERFACE 0
#define FSUSB2N_TS_ALT_START 1
#define FSUSB2N_TS_ALT_STOP 0
#define FSUSB2N_STREAM_ENDPOINT 0x84
/* ロックを確認した直後の安定を待つ時間 (ミリ秒)。実測は設計文書 (Fsusb2nLockSettleMs) */
#define FSUSB2N_LOCK_SETTLE_MS 300U

static void fsusb2n_device_release(struct kref *kref);

/* ---- 制御転送 ---- */

static u64 fsusb2n_now_ms(void)
{
	return div_u64(ktime_get_ns(), NSEC_PER_MSEC);
}

/* 呼び出し側は bus_lock を持つ */
static int fsusb2n_ops_control(void *priv, u8 request_type, u8 request, u16 value, u16 index, void *buffer, u16 length,
			       u32 timeout_ms)
{
	struct fsusb2n_device *device = priv;
	unsigned int pipe;
	u8 *bounce = NULL;
	int ret;

	if (!device || !device->usb_dev || !atomic_read(&device->available))
		return -ENODEV;
	if (length > FSUSB2N_CTRL_MAX_LENGTH || (length && !buffer))
		return -EINVAL;
	if (!timeout_ms)
		timeout_ms = FSUSB2N_CTRL_TIMEOUT_MS;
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

static void fsusb2n_ops_msleep(void *priv, u32 milliseconds)
{
	(void)priv;
	msleep(milliseconds);
}

static u64 fsusb2n_ops_now_ms(void *priv)
{
	(void)priv;
	return fsusb2n_now_ms();
}

static void fsusb2n_ops_log(void *priv, int level, const char *format, ...)
{
	struct fsusb2n_device *device = priv;
	struct va_format vaf;
	va_list args;

	va_start(args, format);
	vaf.fmt = format;
	vaf.va = &args;
	if (level <= EM2874_LOG_ERR && READ_ONCE(device->stopping))
		dev_dbg(device->dev, "%pV\n", &vaf);
	else if (level <= EM2874_LOG_ERR)
		dev_err(device->dev, "%pV\n", &vaf);
	else if (level == EM2874_LOG_INFO)
		dev_info(device->dev, "%pV\n", &vaf);
	else
		dev_dbg(device->dev, "%pV\n", &vaf);
	va_end(args);
}

static const struct em2874_ops fsusb2n_operations = {
	.control = fsusb2n_ops_control,
	.now_ms = fsusb2n_ops_now_ms,
	.msleep = fsusb2n_ops_msleep,
	.log = fsusb2n_ops_log,
};

/*
 * bus_lock を取る。眠って待ち、シグナルで中断されたときは、機器へ触れる前に -ERESTARTSYS を返す。
 * 切断の後や、機器を閉じた後は、取らずに -ENODEV を返す。
 */
static int fsusb2n_bus_lock(struct fsusb2n_device *device)
{
	if (mutex_lock_interruptible(&device->bus_lock))
		return -ERESTARTSYS;
	if (!atomic_read(&device->available) || !device->bridge_open) {
		mutex_unlock(&device->bus_lock);
		return -ENODEV;
	}
	return 0;
}

/* ---- カード ---- */

static int fsusb2n_card_power_on(void *context)
{
	struct fsusb2n_device *device = context;

	/* 終了処理の開始後は、開いたままのカード FD からの電源投入も受け付けない (カード層が powered を記録して残す)。 */
	return atomic_read(&device->available) && device->bridge_open && !READ_ONCE(device->stopping) ? 0 : -ENODEV;
}

/*
 * 共通層には、カードだけの電源断がない (終了の手順がチューナーと共有する GPIO を使う)。受信バッファと期限だけを捨てる。
 * 切断後は、機器へ触れない。
 */
static int fsusb2n_card_power_off(void *context)
{
	struct fsusb2n_device *device = context;

	mutex_lock(&device->bus_lock);
	memset(&device->em2874.card, 0, sizeof(device->em2874.card));
	atomic64_set(&device->card_deadline_ms, 0);
	atomic_set(&device->card_rx_stale, 0);
	atomic_set(&device->card_session_stale, 0);
	mutex_unlock(&device->bus_lock);
	return 0;
}

/*
 * 期限は bus_lock を取らずに保存する。選局は bus_lock を約 1.4 秒保持するため、取ってから保存すると、
 * 選局の最中の SET_TIMEOUT (PC/SC の検出は 1 秒) が期限で戻れず、続く操作も失敗する。
 * 期限を使う操作が、ロックの待ちと取得後の確認で、この絶対期限を守る。
 */
static int fsusb2n_backend_card_set_timeout(void *context, u32 timeout_ms)
{
	struct fsusb2n_device *device = context;

	if (!atomic_read(&device->available))
		return -ENODEV;
	atomic64_set(&device->card_deadline_ms, fsusb2n_now_ms() + timeout_ms);
	return 0;
}

/* カードの有無を知るレジスターは未確認。内蔵のカードがあるものとして扱い、不在は、リセットの失敗 (-EIO) で現れる。 */
static int fsusb2n_backend_card_detect(void *context, bool *present)
{
	struct fsusb2n_device *device = context;

	if (!present)
		return -EINVAL;
	/* 終了処理 (stopping) に入った後は、カード層が切断を記録する前でも、カードありを返さない */
	if (!atomic_read(&device->available) || !device->bridge_open || READ_ONCE(device->stopping))
		return -ENODEV;
	*present = true;
	return 0;
}

/*
 * 期限つきの bus_lock。選局が長く保持している間も、期限で -ETIMEDOUT を返す (mutex には時間切れ付きの取得がないため、
 * 短い間隔で取り直す。カードの I/O は 10 ms 以上かかる操作で、この待ちは問題にならない)。
 */
static int fsusb2n_bus_lock_until(struct fsusb2n_device *device, u64 deadline_ms)
{
	if (!deadline_ms)
		return fsusb2n_bus_lock(device);
	while (!mutex_trylock(&device->bus_lock)) {
		if (fsusb2n_now_ms() >= deadline_ms)
			return -ETIMEDOUT;
		if (signal_pending(current))
			return -ERESTARTSYS;
		usleep_range(500, 1000);
	}
	/* 期限の直前の取得が失敗し、期限の後の取得が成功することがある。期限の後は、状態を変える前に断る */
	if (fsusb2n_now_ms() >= deadline_ms) {
		mutex_unlock(&device->bus_lock);
		return -ETIMEDOUT;
	}
	if (!atomic_read(&device->available) || !device->bridge_open) {
		mutex_unlock(&device->bus_lock);
		return -ENODEV;
	}
	return 0;
}

/*
 * カードの I/O のための bus_lock。保存済みの期限までだけ待つ。
 * consume が真 (RESET と WRITE) のときは、PX4_CARD_SET_TIMEOUT を次の 1 回分として取り出して消す。
 * 終了処理 (stopping) の後は、開いたままのカード FD からの要求でも、機器へ触れない (stop_check)。
 * stopping は bus_lock を取った後に確かめる (取る前に確かめると、待っている間に始まった終了処理を見逃す)。
 */
static int fsusb2n_card_lock(struct fsusb2n_device *device, bool consume, bool stop_check, u64 *deadline_ms)
{
	const u64 deadline = consume ? (u64)atomic64_xchg(&device->card_deadline_ms, 0) :
					(u64)atomic64_read(&device->card_deadline_ms);
	int ret = fsusb2n_bus_lock_until(device, deadline);

	if (ret == -ETIMEDOUT && !consume)
		atomic64_cmpxchg(&device->card_deadline_ms, deadline, 0);
	if (ret == -ERESTARTSYS && consume) {
		/*
		 * シグナルで中断された操作は、同じ ioctl として再実行される。PC/SC は再実行で SET_TIMEOUT を送り直さないため、
		 * 取り出した期限を戻さないと、再実行は無期限になる。待つ間に届いた新しい SET_TIMEOUT (0 でない値) は上書きしない。
		 */
		atomic64_cmpxchg(&device->card_deadline_ms, 0, deadline);
	}
	if (ret) {
		/* RESET と WRITE の失敗は、共通層が前の応答を捨てる前に戻る。次の操作が捨てる */
		if (consume)
			atomic_set(&device->card_rx_stale, 1);
		return ret;
	}
	if (atomic_xchg(&device->card_rx_stale, 0)) {
		device->em2874.card.rx_len = 0;
		device->em2874.card.rx_pos = 0;
	}
	if (atomic_xchg(&device->card_session_stale, 0)) {
		device->em2874.card.rx_len = 0;
		device->em2874.card.rx_pos = 0;
		device->em2874.card.ready = false;
	}
	if (stop_check && READ_ONCE(device->stopping)) {
		mutex_unlock(&device->bus_lock);
		return -ENODEV;
	}
	*deadline_ms = deadline;
	return 0;
}

/*
 * 呼び出し側は bus_lock を持つ。保存済みの絶対期限が過ぎていれば、機器にも受信バッファにも触れず -ETIMEDOUT を返す。
 * 期限切れのときだけ消す (RX_READY と READ は、期限内なら使った後も残し、同じ操作の繰り返しへ期限を適用する)。
 */
static int fsusb2n_card_check_deadline(struct fsusb2n_device *device)
{
	const u64 deadline_ms = atomic64_read(&device->card_deadline_ms);

	if (!deadline_ms)
		return 0;
	if (fsusb2n_now_ms() < deadline_ms)
		return 0;
	atomic64_cmpxchg(&device->card_deadline_ms, deadline_ms, 0);
	return -ETIMEDOUT;
}

/* 呼び出し側は bus_lock を持つ。操作の絶対期限 (0 は期限なし) を、共通層へ渡す。 */
static void fsusb2n_set_card_deadline(struct fsusb2n_device *device, u64 deadline_ms)
{
	em2874_set_deadline(&device->em2874, deadline_ms ? deadline_ms : ~(u64)0);
}

static int fsusb2n_backend_card_reset(void *context)
{
	struct fsusb2n_device *device = context;
	u64 deadline_ms;
	int ret = fsusb2n_card_lock(device, true, true, &deadline_ms);

	if (ret) {
		/* RESET が失敗すると、前のセッションの ready が残る。次の操作が、前のセッションへ送らないよう、無効にする */
		atomic_set(&device->card_session_stale, 1);
		return ret;
	}
	fsusb2n_set_card_deadline(device, deadline_ms);
	ret = em2874_card_reset(&device->em2874);
	em2874_set_deadline(&device->em2874, ~(u64)0);
	mutex_unlock(&device->bus_lock);
	return ret;
}

/* 通信の速度は、機器が扱う (観測した IFS と APDU は、速度の指定なしで往復した)。要求は受け付けるだけ。 */
static int fsusb2n_backend_card_set_baudrate(void *context, u32 baudrate)
{
	struct fsusb2n_device *device = context;

	if (!atomic_read(&device->available))
		return -ENODEV;
	return baudrate == 9600 || baudrate == 19200 || baudrate == 38400 ? 0 : -EINVAL;
}

static int fsusb2n_backend_card_rx_ready(void *context, bool *ready)
{
	struct fsusb2n_device *device = context;
	u64 deadline_ms;
	int ret = fsusb2n_card_lock(device, false, false, &deadline_ms);

	if (ret)
		return ret;
	/* 選局が bus_lock を長く保持した後に取れたとき、期限後の応答照会を成功として返さない。 */
	ret = fsusb2n_card_check_deadline(device);
	if (!ret)
		ret = em2874_card_rx_ready(&device->em2874, ready);
	mutex_unlock(&device->bus_lock);
	return ret;
}

static int fsusb2n_backend_card_read(void *context, struct px4_card_frame *frame)
{
	struct fsusb2n_device *device = context;
	u8 length = frame->length;
	u64 deadline_ms;
	int ret = fsusb2n_card_lock(device, false, false, &deadline_ms);

	if (ret)
		return ret;
	/* 期限後は、受信バッファの位置を進めずに断る (応答は残り、次の期限つきの読み出しで取れる)。 */
	ret = fsusb2n_card_check_deadline(device);
	if (!ret)
		ret = em2874_card_read(&device->em2874, frame->data, &length);
	mutex_unlock(&device->bus_lock);
	if (!ret)
		frame->length = length;
	return ret;
}

static int fsusb2n_backend_card_write(void *context, const struct px4_card_frame *frame)
{
	struct fsusb2n_device *device = context;
	u64 deadline_ms;
	int ret = fsusb2n_card_lock(device, true, true, &deadline_ms);

	if (ret)
		return ret;
	fsusb2n_set_card_deadline(device, deadline_ms);
	ret = em2874_card_write(&device->em2874, frame->data, frame->length);
	em2874_set_deadline(&device->em2874, ~(u64)0);
	mutex_unlock(&device->bus_lock);
	return ret;
}

static int fsusb2n_backend_card_max_block(void *context, u32 *size)
{
	*size = EM2874_CARD_BLOCK_MAX;
	return 0;
}

static const struct px4_card_operations fsusb2n_card_operations = {
	.power_on = fsusb2n_card_power_on,
	.power_off = fsusb2n_card_power_off,
	.set_timeout = fsusb2n_backend_card_set_timeout,
	.detect = fsusb2n_backend_card_detect,
	.reset = fsusb2n_backend_card_reset,
	.set_baudrate = fsusb2n_backend_card_set_baudrate,
	.rx_ready = fsusb2n_backend_card_rx_ready,
	.read = fsusb2n_backend_card_read,
	.write = fsusb2n_backend_card_write,
	.max_block = fsusb2n_backend_card_max_block,
};

/* ---- TS の経路 ---- */

/* 区切った 1 パケットを、出力の領域へ貯める。領域が満杯になったら、先に渡す。stream_lock を持つ。 */
static void fsusb2n_stream_emit(void *context, const t230c_ts_u8 *packet)
{
	struct fsusb2n_device *device = context;

	memcpy(device->ts_output + device->ts_output_size, packet, T230C_TS_PACKET_SIZE);
	device->ts_output_size += T230C_TS_PACKET_SIZE;
	if (device->ts_output_size + T230C_TS_PACKET_SIZE > FSUSB2N_TS_OUTPUT_SIZE) {
		ptx_chrdev_put_stream(device->chrdev, device->ts_output, device->ts_output_size);
		device->ts_output_size = 0;
	}
}

/*
 * URB の完了処理から呼ばれる。1 回の転送は 188 バイトの境界と一致するとは限らない。端数は同期層が次の転送へ持ち越す。
 * 複数の URB の完了処理が並ぶことがあるため、同期層の状態と出力の領域は stream_lock で守る。
 */
static int fsusb2n_stream_handler(void *context, void *buffer, u32 length)
{
	struct fsusb2n_device *device = context;
	unsigned long flags;
	int ret = 0;

	if (!buffer || !length || !device || !device->chrdev)
		return 0;
	if (length > FSUSB2N_URB_SIZE)
		return -EOVERFLOW;
	spin_lock_irqsave(&device->stream_lock, flags);
	/* publish_enabled は、すべての URB の提出が成功してから立つ。提出の途中で失敗した開始の TS を、リングへ書かない。 */
	if (READ_ONCE(device->capture_enabled) && READ_ONCE(device->publish_enabled)) {
		device->ts_output_size = 0;
		/* 機器の FIFO に残った前の TS を捨てる (理由と実測は FSUSB2N_TS_START_DISCARD_BYTES) */
		if (device->start_discard_remaining) {
			const u32 discard = min(device->start_discard_remaining, length);

			device->start_discard_remaining -= discard;
			buffer = (u8 *)buffer + discard;
			length -= discard;
		}
		if (length)
			ret = t230c_ts_sync_push(&device->sync, buffer, length, fsusb2n_stream_emit, device);
		if (device->ts_output_size) {
			ptx_chrdev_put_stream(device->chrdev, device->ts_output, device->ts_output_size);
			device->ts_output_size = 0;
		}
	} else if (READ_ONCE(device->capture_enabled) && device->start_discard_remaining) {
		/*
		 * 公開の前に完了した転送も、機器の FIFO に残っていた前の TS として、破棄する量へ数える。数えないと、
		 * 公開の後に、新しいチャンネルの TS を、その分だけ余計に捨てる。リングと同期器へは書かない。
		 */
		device->start_discard_remaining -= min(device->start_discard_remaining, length);
	}
	spin_unlock_irqrestore(&device->stream_lock, flags);
	return ret;
}

static void fsusb2n_reset_stream_sync(struct fsusb2n_device *device)
{
	unsigned long flags;

	spin_lock_irqsave(&device->stream_lock, flags);
	t230c_ts_sync_reset(&device->sync);
	device->ts_output_size = 0;
	device->start_discard_remaining = FSUSB2N_TS_START_DISCARD_BYTES;
	spin_unlock_irqrestore(&device->stream_lock, flags);
}

/* 読み出しを止め、機器の TS も止める。呼び出し側は operation_lock を持つ。切断後 (available が 0) は、機器へ書かない。 */
static int fsusb2n_stop_stream(struct fsusb2n_device *device)
{
	int ret = 0, step;

	/* URB の停止が済んでいても、機器側の停止が失敗したままなら、機器側の手順をやり直す */
	if (!device->streaming && !device->stop_pending)
		return 0;
	WRITE_ONCE(device->publish_enabled, false);
	if (device->streaming) {
		if (device->bus_initialized)
			ret = itedtv_bus_stop_streaming(&device->stream_bus);
		device->streaming = false;
	}
	device->stop_pending = false;
	if (atomic_read(&device->available)) {
		step = fsusb2n_bus_lock(device);
		if (!step) {
			em2874_set_deadline(&device->em2874, ~(u64)0);
			step = em2874_ts_enable(&device->em2874, false);
			mutex_unlock(&device->bus_lock);
		}
		if (!ret)
			ret = step;
		if (step)
			device->stop_pending = true;
		step = usb_set_interface(device->usb_dev, FSUSB2N_TS_INTERFACE, FSUSB2N_TS_ALT_STOP);
		if (step)
			device->stop_pending = true;
		if (!ret)
			ret = step;
	}
	return ret;
}

/*
 * 選局の後に、TS を有効にし (0x5f)、代替設定 1 にして、転送を出す。この順序は観測による。
 * ロックを確認してから FSUSB2N_LOCK_SETTLE_MS が経つまで待つ (確認した直後の復調は安定せず、TEI の付いたパケットが続く)。
 * 呼び出し側は operation_lock を持つ。
 */
static int fsusb2n_start_stream(struct fsusb2n_device *device)
{
	int ret;

	if (device->streaming)
		return 0;
	/* 終了処理 (stopping) に入った後は、開いたままのファイルからの要求でも、URB を積まない */
	if (!atomic_read(&device->available) || !device->bridge_open || READ_ONCE(device->stopping))
		return -ENODEV;
	if (!device->tuned)
		return -EINVAL;
	/* 前の停止が機器側で完了していないときは、TS を有効にする前に、機器側の停止をやり直す。やり直せなければ開始しない */
	if (device->stop_pending) {
		ret = fsusb2n_stop_stream(device);
		if (ret)
			return ret;
	}
	/*
	 * 受信を止めている間に、信号が落ちて戻ったとき、古いロックの時刻では安定待ちが足りない。止めた後の再開は、
	 * ロックを確かめ直し、ロックしていれば、その時刻から安定を待つ。ロックしていなければ、時刻を捨てる
	 * (選局の直後の、ロックしていない搬送波を待たない扱いと同じ)。
	 */
	if (device->lock_stale) {
		u8 state = 0;

		ret = fsusb2n_bus_lock(device);
		if (ret)
			return ret;
		if (READ_ONCE(device->stopping)) {
			mutex_unlock(&device->bus_lock);
			return -ENODEV;
		}
		em2874_set_deadline(&device->em2874, ~(u64)0);
		ret = fsusb2n_rx_read_state(&device->em2874, &state);
		mutex_unlock(&device->bus_lock);
		if (ret)
			return ret;
		device->lock_seen = state >= FSUSB2N_DEMOD_STATE_LOCKED;
		if (device->lock_seen)
			device->lock_time_ms = fsusb2n_now_ms();
	}
	if (device->lock_seen) {
		const u64 until = device->lock_time_ms + FSUSB2N_LOCK_SETTLE_MS;
		const u64 now = fsusb2n_now_ms();

		if (now < until)
			msleep((unsigned int)(until - now));
	}
	/* 前のチャンネルの端数を、次へ引き継がない */
	fsusb2n_reset_stream_sync(device);
	/*
	 * ここから先の失敗は、次の開始でロックを読み直す (失敗の間に、信号が落ちて戻ることがある)。選局の直後の最初の開始が
	 * 成功するときは、選局時のロックの時刻を使う。
	 */
	device->lock_stale = true;
	ret = fsusb2n_bus_lock(device);
	if (ret)
		return ret;
	/* 安定待ちと bus_lock の待ちの間に終了処理が始まっていたら、TS を有効にしない */
	if (READ_ONCE(device->stopping)) {
		mutex_unlock(&device->bus_lock);
		return -ENODEV;
	}
	em2874_set_deadline(&device->em2874, ~(u64)0);
	ret = em2874_ts_enable(&device->em2874, true);
	mutex_unlock(&device->bus_lock);
	if (ret) {
		/* 書き込みが失敗を返しても、機器側では TS が有効になっていることがある。停止の再試行 (stop_pending) へ残す。 */
		device->stop_pending = true;
		return ret;
	}
	ret = usb_set_interface(device->usb_dev, FSUSB2N_TS_INTERFACE, FSUSB2N_TS_ALT_START);
	if (!ret)
		ret = itedtv_bus_start_streaming(&device->stream_bus, fsusb2n_stream_handler, device);
	if (ret) {
		/* 後処理も失敗したときは、機器側が動いたままになる。停止の再試行 (stop_pending) に残す */
		int cleanup = usb_set_interface(device->usb_dev, FSUSB2N_TS_INTERFACE, FSUSB2N_TS_ALT_STOP);
		int step = fsusb2n_bus_lock(device);

		if (!step) {
			step = em2874_ts_enable(&device->em2874, false);
			mutex_unlock(&device->bus_lock);
		}
		device->stop_pending = cleanup || step;
		return ret;
	}
	device->streaming = true;
	device->stop_pending = false;
	/* 開始が成功したときだけ、ロックの確認を済んだことにする */
	device->lock_stale = false;
	WRITE_ONCE(device->publish_enabled, true);
	return 0;
}

/* ---- ptx_chrdev ---- */

static int fsusb2n_chrdev_init(struct ptx_chrdev *chrdev)
{
	(void)chrdev;
	return 0;
}

static int fsusb2n_chrdev_term(struct ptx_chrdev *chrdev)
{
	(void)chrdev;
	return 0;
}

static int fsusb2n_chrdev_open(struct ptx_chrdev *chrdev)
{
	struct fsusb2n_device *device = chrdev->priv;
	int ret;

	mutex_lock(&device->operation_lock);
	/* 終了処理 (stopping) に入った後の open は、unbind がその参照の解放を待つため、受け付けない */
	ret = atomic_read(&device->available) && device->bridge_open && !READ_ONCE(device->stopping) ? 0 : -ENODEV;
	mutex_unlock(&device->operation_lock);
	if (!ret)
		kref_get(&device->kref);
	return ret;
}

static int fsusb2n_chrdev_release(struct ptx_chrdev *chrdev)
{
	struct fsusb2n_device *device = chrdev->priv;

	mutex_lock(&device->operation_lock);
	WRITE_ONCE(device->capture_enabled, false);
	fsusb2n_stop_stream(device);
	device->tuned = false;
	device->tune_failed = false;
	mutex_unlock(&device->operation_lock);
	kref_put(&device->kref, fsusb2n_device_release);
	return 0;
}

/*
 * 選局。受信中の選局は、前のチャンネルの TS を引き継がないよう、いったん止めてから行う。受信の再開は、
 * ロックを確認してから (fsusb2n_chrdev_check_lock)。ロックまでの待ちは、ptx_chrdev が check_lock を繰り返して行う。
 * 選局の列は、待ちを含めて約 1.4 秒。この間、カードの操作は bus_lock を待つ。
 */
static int fsusb2n_chrdev_tune(struct ptx_chrdev *chrdev, struct ptx_tune_params *params)
{
	struct fsusb2n_device *device = chrdev->priv;
	unsigned int channel = 0;
	int ret;

	/* tune_touched は、この要求の失敗の後処理 (tune_failed) が読む。要求ごとに、最初に落とす。 */
	mutex_lock(&device->operation_lock);
	device->tune_touched = false;
	if (!params || params->system != PTX_ISDB_T_SYSTEM) {
		ret = -EINVAL;
		goto out;
	}
	/* 周波数から UHF のチャンネルを求める。中心から外れた周波数、UHF の外 (VHF、CATV) は選局しない。受信中のチャンネルには触れない。 */
	ret = fsusb2n_tuner_channel_from_khz(params->freq, &channel);
	if (ret) {
		ret = -EINVAL;
		goto out;
	}
	if (!atomic_read(&device->available) || !device->bridge_open || READ_ONCE(device->stopping)) {
		ret = -ENODEV;
		goto out;
	}
	device->tune_touched = true;
	/* 前の停止が機器側で完了していないとき (stop_pending) も、止め直してから選局を書く。止められなければ、選局へ進まない */
	if (device->streaming || device->stop_pending) {
		ret = fsusb2n_stop_stream(device);
		if (ret)
			goto out;
	}
	/*
	 * 受信を止めた後に、リングバッファへ残った前のチャンネルの TS を、次の read() で捨てる。
	 * 残さないと、選局の成功の後に、前のチャンネルの TS が先に読み出される。
	 */
	ptx_chrdev_discard_pending(chrdev);
	device->tuned = false;
	device->tune_failed = false;
	device->lock_seen = false;
	device->lock_stale = false;
	ret = fsusb2n_bus_lock(device);
	/* bus_lock の待ちの間に終了処理が始まっていたら、選局の書き込みを始めない */
	if (!ret && READ_ONCE(device->stopping)) {
		mutex_unlock(&device->bus_lock);
		ret = -ENODEV;
	}
	if (!ret) {
		em2874_set_deadline(&device->em2874, ~(u64)0);
		/* 書き込みの途中で失敗しても、チューナーは動き出していることがあるため、閉じるときに待機を送る */
		device->tuner_active = true;
		ret = fsusb2n_rx_tune(&device->em2874, channel);
		mutex_unlock(&device->bus_lock);
	}
	if (!ret) {
		device->tuned = true;
		device->channel = channel;
	}
out:
	mutex_unlock(&device->operation_lock);
	return ret;
}

/*
 * ロックの確認。最初にロックを確認した時刻を記録する (start_stream が、そこから待つ)。
 * 受信の指定 (capture_enabled) が済んでいて、選局で止まったままのときは、ロックの確認の後に再開する。
 */
static int fsusb2n_chrdev_check_lock(struct ptx_chrdev *chrdev, bool *locked)
{
	struct fsusb2n_device *device = chrdev->priv;
	u8 state = 0;
	int ret;

	if (!locked)
		return -EINVAL;
	*locked = false;
	mutex_lock(&device->operation_lock);
	/* 失敗を返した選局は、後からロックしても確認しない (ロックの確認の呼び出しから、受信を再開しない) */
	if (!device->tuned || device->tune_failed) {
		mutex_unlock(&device->operation_lock);
		return 0;
	}
	ret = fsusb2n_bus_lock(device);
	if (!ret && READ_ONCE(device->stopping)) {
		mutex_unlock(&device->bus_lock);
		ret = -ENODEV;
	}
	if (!ret) {
		em2874_set_deadline(&device->em2874, ~(u64)0);
		ret = fsusb2n_rx_read_state(&device->em2874, &state);
		mutex_unlock(&device->bus_lock);
	}
	if (!ret) {
		*locked = state >= FSUSB2N_DEMOD_STATE_LOCKED;
		/* 未ロックを確認したら安定待ちの起点を捨てる。古い時刻のまま受信を再開すると、待たずに TS を有効にする。 */
		if (!*locked)
			device->lock_seen = false;
		if (*locked && !device->lock_seen) {
			device->lock_seen = true;
			device->lock_time_ms = fsusb2n_now_ms();
		}
		if (*locked && READ_ONCE(device->capture_enabled) && !device->streaming) {
			ret = fsusb2n_start_stream(device);
			/*
			 * ロックの後の受信の開始の失敗は、再試行しても同じ失敗を、期限つきの転送のまま最大 300 回繰り返す。
			 * ptx_chrdev に再試行させず、-ECANCELED で選局を打ち切る (元のエラーはログへ残す)。
			 */
			if (ret && ret != -ERESTARTSYS) {
				dev_warn_ratelimited(device->dev, "FSUSB2N start stream failed after lock: %d\n", ret);
				ret = -ECANCELED;
			}
		}
	}
	mutex_unlock(&device->operation_lock);
	return ret;
}

static int fsusb2n_chrdev_set_lnb_voltage(struct ptx_chrdev *chrdev, int voltage)
{
	(void)chrdev;
	return voltage == 0 ? 0 : -EOPNOTSUPP;
}

static int fsusb2n_chrdev_set_capture(struct ptx_chrdev *chrdev, bool capture)
{
	struct fsusb2n_device *device = chrdev->priv;
	int ret = 0;

	mutex_lock(&device->operation_lock);
	if (capture) {
		if (!atomic_read(&device->available) || !device->bridge_open || READ_ONCE(device->stopping)) {
			ret = -ENODEV;
			goto out;
		}
		WRITE_ONCE(device->capture_enabled, true);
		/* 選局の前の開始は、選局の完了 (ロックの確認) まで、USB の受信を始めない */
		if (device->tuned && !device->tune_failed) {
			ret = fsusb2n_start_stream(device);
			if (ret)
				WRITE_ONCE(device->capture_enabled, false);
		}
	} else {
		WRITE_ONCE(device->capture_enabled, false);
		ret = fsusb2n_stop_stream(device);
		/* 止めている間のロックの変化は見ていない。再開は、ロックを確かめ直す */
		device->lock_stale = true;
	}
out:
	mutex_unlock(&device->operation_lock);
	return ret;
}

/* 信号品質を読むレジスターは、観測した録画中の読み出し (0x45〜0x47) の意味が未確認のため、対応しない。 */
static int fsusb2n_chrdev_read_signal_strength(struct ptx_chrdev *chrdev, u32 *value)
{
	(void)chrdev;
	if (!value)
		return -EINVAL;
	*value = 0;
	return -EOPNOTSUPP;
}

/*
 * 選局の要求が失敗を返した。周波数は設定済みのことがあり (ロックの待ちの失敗)。tuned は選局の成功を表し、受信の再開の判定に使う (待機の判定は tuner_active)。
 * 後からロックした周波数の TS を、失敗した選局先の TS として流さないよう、次の選局まで受信を再開しない。
 */
static void fsusb2n_chrdev_tune_failed(struct ptx_chrdev *chrdev)
{
	struct fsusb2n_device *device = chrdev->priv;

	mutex_lock(&device->operation_lock);
	/* 周波数を拒否しただけで、前の受信にも機器にも触れていないときは、受信中のチャンネルを止めない */
	if (device->tune_touched) {
		device->tune_failed = true;
		fsusb2n_stop_stream(device);
	}
	mutex_unlock(&device->operation_lock);
}

static const struct ptx_chrdev_operations fsusb2n_chrdev_ops = {
	.init = fsusb2n_chrdev_init,
	.term = fsusb2n_chrdev_term,
	.open = fsusb2n_chrdev_open,
	.release = fsusb2n_chrdev_release,
	.tune = fsusb2n_chrdev_tune,
	.check_lock = fsusb2n_chrdev_check_lock,
	.set_stream_id = NULL,
	.set_lnb_voltage = fsusb2n_chrdev_set_lnb_voltage,
	.set_capture = fsusb2n_chrdev_set_capture,
	.read_signal_strength = fsusb2n_chrdev_read_signal_strength,
	.read_cnr = NULL,
	.read_cnr_raw = NULL,
	.tune_failed = fsusb2n_chrdev_tune_failed,
};

/* ---- 寿命 ---- */

static void fsusb2n_device_release(struct kref *kref)
{
	struct fsusb2n_device *device = container_of(kref, struct fsusb2n_device, kref);

	if (device->streaming)
		itedtv_bus_stop_streaming(&device->stream_bus);
	if (device->bus_initialized)
		itedtv_bus_term(&device->stream_bus);
	kvfree(device->ts_output);
	mutex_destroy(&device->bus_lock);
	mutex_destroy(&device->operation_lock);
	put_device(device->dev);
	complete(device->quit_completion);
}

/* 観測した順序で閉じる。停止の要求は、成否にかかわらず停止済みとして扱う。機器が消えていれば、何も送らない。 */
static void fsusb2n_close_bridge(struct fsusb2n_device *device)
{
	mutex_lock(&device->bus_lock);
	if (device->bridge_open) {
		if (atomic_read(&device->available)) {
			em2874_set_deadline(&device->em2874, ~(u64)0);
			if (device->tuner_active)
				fsusb2n_rx_standby(&device->em2874);
			device->tuner_active = false;
			em2874_shutdown(&device->em2874);
		}
		device->bridge_open = false;
	}
	memset(&device->em2874.card, 0, sizeof(device->em2874.card));
	mutex_unlock(&device->bus_lock);
}

int fsusb2n_device_init(struct fsusb2n_device *device, struct device *dev, struct usb_interface *intf,
			struct ptx_chrdev_context *chrdev_ctx, struct completion *quit_completion)
{
	/* ptx_chrdev_context_add_group は、系統の数だけの設定の配列を受け取る */
	struct ptx_chrdev_config chrdev_config[FSUSB2N_CHRDEV_NUM] = { 0 };
	struct ptx_chrdev_group_config group_config = { 0 };
	struct ptx_chrdev_group *chrdev_group;
	struct px4_card_backend card_backend;
	struct usb_device *usb_dev;
	int ret, card_ret;

	if (!device || !dev || !intf || !chrdev_ctx || !quit_completion)
		return -EINVAL;
	usb_dev = interface_to_usbdev(intf);
	if (intf->cur_altsetting->desc.bInterfaceNumber != FSUSB2N_TS_INTERFACE)
		return -ENODEV;
	ret = usb_set_interface(usb_dev, FSUSB2N_TS_INTERFACE, FSUSB2N_TS_ALT_STOP);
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
	spin_lock_init(&device->stream_lock);
	device->ts_output = kvzalloc(FSUSB2N_TS_OUTPUT_SIZE, GFP_KERNEL);
	if (!device->ts_output) {
		ret = -ENOMEM;
		goto fail_device;
	}
	ret = t230c_ts_sync_init(&device->sync, device->sync_buffer, sizeof(device->sync_buffer));
	if (ret)
		goto fail_device;
	device->stream_bus.dev = dev;
	device->stream_bus.type = ITEDTV_BUS_USB;
	device->stream_bus.usb.dev = usb_dev;
	device->stream_bus.usb.ctrl_timeout = FSUSB2N_CTRL_TIMEOUT_MS;
	device->stream_bus.usb.streaming.endpoint = FSUSB2N_STREAM_ENDPOINT;
	device->stream_bus.usb.streaming.urb_buffer_size = FSUSB2N_URB_SIZE;
	device->stream_bus.usb.streaming.urb_num = FSUSB2N_URB_COUNT;
	device->stream_bus.usb.streaming.no_dma = px4_usb_params.no_dma;
	ret = itedtv_bus_init(&device->stream_bus);
	if (ret)
		goto fail_device;
	device->bus_initialized = true;

	em2874_init(&device->em2874, &fsusb2n_operations, device, 0);
	atomic_set(&device->available, 1);
	mutex_lock(&device->bus_lock);
	ret = em2874_init_bridge(&device->em2874);
	if (ret) {
		dev_err(dev, "FSUSB2N bridge setup failed: %d\n", ret);
		mutex_unlock(&device->bus_lock);
		goto fail_board;
	}
	device->bridge_open = true;
	/*
	 * 観測した順序では、カードのリセット (GPIO を 7e にする手順を含む) が、チューナーの識別より前にある。
	 * カードを使わなくても省略できるかは未確認のため、カードの失敗 (抜去など) は、受信を妨げず、記録だけにする。
	 */
	card_ret = em2874_card_reset(&device->em2874);
	if (card_ret)
		dev_warn(dev, "FSUSB2N card reset at start failed: %d\n", card_ret);
	else
		device->em2874.card.rx_len = device->em2874.card.rx_pos = 0;
	ret = fsusb2n_rx_identify(&device->em2874);
	mutex_unlock(&device->bus_lock);
	if (ret) {
		dev_err(dev, "FSUSB2N identify failed: %d\n", ret);
		goto fail_bridge;
	}

	chrdev_config[0].system_cap = PTX_ISDB_T_SYSTEM;
	chrdev_config[0].ops = &fsusb2n_chrdev_ops;
	chrdev_config[0].ringbuf_size = 188 * px4_device_params.tsdev_max_packets;
	chrdev_config[0].ringbuf_threshold_size = chrdev_config[0].ringbuf_size / 10;
	chrdev_config[0].priv = device;
	group_config.owner_kref = &device->kref;
	group_config.owner_kref_release = fsusb2n_device_release;
	group_config.reserved = false;
	group_config.minor_base = 0;
	group_config.chrdev_num = FSUSB2N_CHRDEV_NUM;
	group_config.chrdev_config = chrdev_config;
	/*
	 * add_group でノードが公開された直後に、open と選局と開始が完了すると、stream_handler が device->chrdev (NULL) を読む。
	 * open、tune、set_capture は operation_lock を取るため、device->chrdev の設定が済むまでこのロックを保持して待たせる。
	 */
	mutex_lock(&device->operation_lock);
	ret = ptx_chrdev_context_add_group(chrdev_ctx, dev, &group_config, &chrdev_group);
	if (ret) {
		mutex_unlock(&device->operation_lock);
		goto fail_bridge;
	}
	device->chrdev_group = chrdev_group;
	device->chrdev = &chrdev_group->chrdev[0];
	mutex_unlock(&device->operation_lock);

	card_backend = (struct px4_card_backend){
		.it930x = NULL,
		.operations = &fsusb2n_card_operations,
		.lock = &device->operation_lock,
		.available = &device->available,
		.context = device,
	};
	ret = px4_card_register(dev, &card_backend, &device->card_dev);
	if (ret)
		dev_warn(dev, "Card reader registration failed: %d\n", ret);
	dev_info(dev, "FSUSB2N receiver registered (UHF 13-62ch, bulk IN 0x84)\n");
	return 0;

fail_bridge:
	fsusb2n_close_bridge(device);
fail_board:
	atomic_set(&device->available, 0);
fail_device:
	if (device->bus_initialized) {
		itedtv_bus_term(&device->stream_bus);
		device->bus_initialized = false;
	}
	kvfree(device->ts_output);
	mutex_destroy(&device->bus_lock);
	mutex_destroy(&device->operation_lock);
	put_device(dev);
	return ret;
}

void fsusb2n_device_term(struct fsusb2n_device *device)
{
	/*
	 * カードを外し、受信を止めて、観測した順序で閉じてから、受付を閉じる。
	 * 機器が取り外されたときは、USB コアが転送を速やかに失敗させるので、手順は短時間で終わる。
	 */
	WRITE_ONCE(device->stopping, true);
	px4_card_unregister(device->card_dev);
	device->card_dev = NULL;
	mutex_lock(&device->operation_lock);
	WRITE_ONCE(device->capture_enabled, false);
	fsusb2n_stop_stream(device);
	mutex_unlock(&device->operation_lock);
	fsusb2n_close_bridge(device);
	mutex_lock(&device->operation_lock);
	atomic_xchg(&device->available, 0);
	mutex_unlock(&device->operation_lock);
	ptx_chrdev_group_destroy(device->chrdev_group);
	kref_put(&device->kref, fsusb2n_device_release);
}
