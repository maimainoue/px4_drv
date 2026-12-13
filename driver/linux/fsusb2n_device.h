// SPDX-License-Identifier: GPL-2.0-only
#ifndef __FSUSB2N_DEVICE_H__
#define __FSUSB2N_DEVICE_H__

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/usb.h>

#include "em2874.h"
#include "fsusb2n_rx.h"
#include "fsusb2n_tuner.h"
#include "itedtv_bus.h"
#include "px4_card.h"
#include "ptx_chrdev.h"
#include "t230c_ts_sync.h"

/* 地上波 (ISDB-T) の 1 系統 */
#define FSUSB2N_CHRDEV_NUM 1

/* TS の 1 回の転送の長さと本数。ホスト (DriverHost_PX4) の既定値と同じで、実測で決め直す。 */
#define FSUSB2N_URB_SIZE 32768U
#define FSUSB2N_URB_COUNT 8U
/* 区切った TS を 1 回で渡す領域。1 回の転送 + 前回の端数 (最大 3 パケット) を収める。 */
#define FSUSB2N_TS_OUTPUT_SIZE (FSUSB2N_URB_SIZE + T230C_TS_PACKET_SIZE * T230C_TS_SYNC_COUNT)

struct task_struct;
struct fsusb2n_device;

struct fsusb2n_device {
	struct kref kref;
	atomic_t available;
	struct device *dev;
	struct usb_device *usb_dev;
	struct completion *quit_completion;
	struct ptx_chrdev_group *chrdev_group;
	struct ptx_chrdev *chrdev;
	/* ptx_chrdev の open / release / tune / set_capture (受信の状態の変更) を直列化する。カードの操作はこのロックを取らない */
	struct mutex operation_lock;
	/*
	 * 共通層 (em2874) への呼び出しを 1 つずつ通す。em2874 は、スレッド間で共有できない。カード I/O と選局 (約 1.4 秒の待ちを含む) が
	 * 共有する排他は、このロックだけ。カードの操作は、保存済みの期限までだけ待つ。選局側は operation_lock より内側で取る
	 * (取る順は operation_lock、bus_lock)。
	 */
	struct mutex bus_lock;
	/*
	 * RESET か WRITE がロック待ちで失敗した。共通層の応答の破棄に届かなかったため、次にロックを取った操作が、
	 * 前の応答を捨てる (捨てないと、失敗した要求の後の READ が、前の要求の応答を返す)。
	 */
	atomic_t card_rx_stale;
	/* RESET がロック待ちで失敗した。次にロックを取った操作が、カードの準備完了 (ready) も無効にする。成功した RESET で復旧する。 */
	atomic_t card_session_stale;
	struct em2874 em2874;
	struct px4_card *card_dev;

	struct itedtv_bus stream_bus;
	bool bus_initialized;
	/* URB の完了処理が使う。stream_lock が守る。 */
	spinlock_t stream_lock;
	struct t230c_ts_sync sync;
	u8 sync_buffer[T230C_TS_PACKET_SIZE * T230C_TS_SYNC_COUNT];
	u8 *ts_output;
	/* TS を有効にした直後に、まだ捨てていないバイト数 (FSUSB2N_TS_START_DISCARD_BYTES)。stream_lock が守る。 */
	u32 start_discard_remaining;
	size_t ts_output_size;

	/* 選局したチャンネル (UHF の 13〜62) */
	unsigned int channel;
	bool bridge_open;
	bool capture_enabled;
	bool streaming;
	bool tuned;
	/* 選局の要求が失敗を返した後、次の選局まで真。周波数が設定済みのまま、後からロックした TS を、失敗した選局先の TS として流さない。 */
	bool tune_failed;
	/* 今回の選局の要求が、前の受信を止めたか、機器へ書き始めた。周波数を拒否しただけの失敗では、受信中のチャンネルを止めない。 */
	bool tune_touched;
	/*
	 * チューナーへ選局の書き込みを始めた後、待機 (standby) を送るまで真。tuned は次のセッションの再選局のために release が消すが、
	 * チューナーが待機を必要とする状態は、ブリッジを閉じるまで保つ。
	 */
	bool tuner_active;
	/* URB の停止は済んだが、機器側の停止 (TS の無効化、alt 0) が失敗した。停止の再試行で、機器側だけをやり直す。 */
	bool stop_pending;
	/* 開始の URB の提出がすべて成功した後だけ、TS をリングへ書く。stream_handler が読む */
	bool publish_enabled;
	/*
	 * ロックを確認した直後の復調は安定せず、TEI が付いた乱れたパケットが続く。start_stream は、最初にロックを確認してから
	 * FSUSB2N_LOCK_SETTLE_MS が経つまで、TS を有効にしない。
	 */
	bool lock_seen;
	/* 受信を止めた。止めている間に信号が落ちて戻ることがあり、lock_time_ms を再開に使えない (再開の前に、ロックを確かめ直す) */
	bool lock_stale;
	u64 lock_time_ms;
	/* SetCardIoTimeout で渡された絶対期限 (fsusb2n_now_ms と同じ時計)。0 は、期限なし。 */
	atomic64_t card_deadline_ms;
	/* 切断または unbind の処理に入った。止める最中の転送の失敗は想定内なので、エラーとして記録しない。 */
	bool stopping;
};

int fsusb2n_device_init(struct fsusb2n_device *device, struct device *dev, struct usb_interface *intf,
			struct ptx_chrdev_context *chrdev_ctx, struct completion *quit_completion);
void fsusb2n_device_term(struct fsusb2n_device *device);

#endif
