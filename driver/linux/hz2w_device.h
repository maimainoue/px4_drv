// SPDX-License-Identifier: GPL-2.0-only
#ifndef __HZ2W_DEVICE_H__
#define __HZ2W_DEVICE_H__

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/usb.h>

#include "asie5606_stream.h"
#include "hz2w_core.h"
#include "hz2w_rx.h"
#include "itedtv_bus.h"
#include "px4_card.h"
#include "ptx_chrdev.h"

/* 地上波 2 系統 (チューナー 0 は bulk IN 0x81、チューナー 1 は 0x82) */
#define HZ2W_CHRDEV_NUM HZ2W_RX_TUNERS

struct task_struct;
struct hz2w_device;

/* 1 系統の受信の状態。URB の完了処理の文脈 (stream_handler の context) は、この構造体。 */
struct hz2w_rx_state {
	struct hz2w_device *device;
	unsigned int tuner;
	struct ptx_chrdev *chrdev;
	struct itedtv_bus stream_bus;
	/* 復号の表を含み 40 KB を超えるため、ヒープに置く */
	struct asie5606_aligner *aligner;
	u8 *ts_output;
	bool bus_initialized;
	bool capture_enabled;
	bool streaming;
	/* 機器へ 0x06 (開始) を送り、停止命令をまだ送れていない。停止命令の送信が中断されたときも残り、次の停止で再び送る。 */
	bool hw_streaming;
	/* 選局が済んだ (受信を始められる) */
	bool tuned;
	/*
	 * ストリームを始めた後、ロックを再確認するまでは、届いた TS を捨てる (機器の中の古い TS と、フィルタのリセットの直後の
	 * 乱れを出さない)。URB の完了処理が読み、operation_lock の中で書く。
	 */
	bool accept;
};

struct hz2w_device {
	struct kref kref;
	atomic_t available;
	struct device *dev;
	struct usb_device *usb_dev;
	struct completion *quit_completion;
	struct ptx_chrdev_group *chrdev_group;
	/* ptx_chrdev の open / release / tune / set_capture / 読み出しと、カードの操作を直列化する */
	struct mutex operation_lock;
	/*
	 * 機器への制御転送の組 (カードの 1 命令や、起動の手順、選局) と、周期処理を直列化する。
	 * 制御転送を 1 つずつ通すだけでは足りない。カードの命令は、複数の転送の組が 1 つの操作で、間に別の転送が入ると壊れる。
	 * operation_lock より内側で取る (取る順は operation_lock、bus_lock)。
	 */
	struct mutex bus_lock;
	struct asv5211_bridge bridge;
	struct hz2w_card card;
	struct px4_card *card_dev;
	struct hz2w_rx_state rx[HZ2W_CHRDEV_NUM];
	/* 周期処理 (0x4a のレジスタ 4 の読み出しと要求 0x22)。止まると、約 20 秒で機器が USB から消える。 */
	struct task_struct *keepalive_task;
	bool board_open;
	/* カードの 1 命令の最中は、制御転送の期限を命令の残り時間で打ち切る (bus_lock の中で設定する) */
	bool card_op_active;
	/* 切断または unbind の処理に入った。止める最中の転送の失敗は想定内なので、エラーとして記録しない。 */
	bool stopping;
};

int hz2w_device_init(struct hz2w_device *device, struct device *dev, struct usb_interface *intf,
		     struct ptx_chrdev_context *chrdev_ctx, struct completion *quit_completion);
void hz2w_device_term(struct hz2w_device *device);

#endif
