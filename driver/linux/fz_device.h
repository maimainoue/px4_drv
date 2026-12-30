/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __FZ_DEVICE_H__
#define __FZ_DEVICE_H__

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/usb.h>

#include "mb86_core.h"
#include "itedtv_bus.h"
#include "px4_card.h"
#include "ptx_chrdev.h"
#include "torne_card.h"
#include "torne_core.h"

#define FZ_CHRDEV_NUM 1U

struct task_struct;

struct fz_device {
	struct kref kref;
	atomic_t available;
	struct device *dev;
	struct usb_device *usb_dev;
	struct completion *quit_completion;
	struct ptx_chrdev_group *chrdev_group;
	struct ptx_chrdev *chrdev;
	/* ptx_chrdev の open / release / tune / set_capture / 読み出しを直列化する */
	struct mutex operation_lock;
	/*
	 * USB 制御転送を 1 つずつ通す。パケット交換の組の間は、mb86 ops の lock で保持する
	 * (組の最後の書き込みと応答の読みの間に別の読みが入ると、本体が staging の先頭語を
	 * 通常コピーの対象として上書きし、交換が壊れるため)。カードの転送は組の外で割り込める。
	 */
	struct mutex control_lock;
	/* 制御ロックを待っている数 (ポンプのスレッドが譲れるように数える) */
	atomic_t control_waiters;
	/* パケット交換の組の間、control_lock を持っているスレッド (mb86 ops の lock 用) */
	struct task_struct *control_owner;
	struct mutex card_uart_lock;
	struct itedtv_bus stream_bus;
	struct mb86_bridge bridge;
	struct torne_card_port card_port;
	struct px4_card *card;
	struct torne_framer *framer;
	u8 *ts_output;
	spinlock_t stream_lock;
	struct task_struct *pump_task;
	bool bus_initialized;
	bool board_up;
	bool ready;
	bool capture_enabled;
	bool stream_requested;
	bool streaming;
	/* 切断または unbind の処理に入った (xz_device と同じ理由で、止める最中の失敗をエラーとして記録しない) */
	bool stopping;
	/* 停止と復元の処理中。制御ロックをシグナルで中断しない形で取る */
	bool in_stop;
	/* hook を元へ戻せなかった。機材を挿し直すまで、受信を開始しない */
	bool needs_replug;
	/* 選局の後、最初にロックを確認した時刻 (復調が安定するまで受信の開始を遅らせる) */
	bool lock_seen;
	unsigned long lock_time;
};

int fz_device_init(struct fz_device *device, struct device *dev, struct usb_interface *intf,
		   struct ptx_chrdev_context *chrdev_ctx, struct completion *quit_completion);
void fz_device_term(struct fz_device *device);

#endif
