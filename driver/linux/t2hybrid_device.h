// SPDX-License-Identifier: GPL-2.0-only
#ifndef __T2HYBRID_DEVICE_H__
#define __T2HYBRID_DEVICE_H__

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/usb.h>

#include "cx23102.h"
#include "ptx_chrdev.h"
#include "t230c_ts_sync.h"
#include "t2hybrid_core.h"

#define T2HYBRID_CHRDEV_NUM 1U
/* TS の isochronous 転送 (公式の採取の値。長さと本数は、実測まで仮置き) */
#define T2HYBRID_ISO_URB_NUM CX23102_TS_URBS_IN_FLIGHT
#define T2HYBRID_ISO_PACKETS CX23102_TS_ISO_PACKETS_PER_URB
#define T2HYBRID_ISO_PACKET_SIZE CX23102_TS_ISO_PACKET_SIZE
#define T2HYBRID_TS_SYNC_BUFFER_SIZE (T230C_TS_PACKET_SIZE * T230C_TS_SYNC_COUNT)
#define T2HYBRID_TS_OUTPUT_SIZE (T230C_TS_PACKET_SIZE * 16U)

struct t2hybrid_device;

struct t2hybrid_iso_urb {
	struct t2hybrid_device *device;
	struct urb *urb;
	u8 *buffer;
	/* 完了処理の中で出し直せなかった (GFP_ATOMIC の確保に失敗した) URB。ワークが GFP_KERNEL で出し直す。 */
	atomic_t need_resubmit;
};

struct t2hybrid_stream_context {
	struct t2hybrid_device *device;
	struct ptx_chrdev *chrdev;
	spinlock_t lock;
	struct t230c_ts_sync synchronizer;
	u8 sync_buffer[T2HYBRID_TS_SYNC_BUFFER_SIZE];
	u8 output_buffer[T2HYBRID_TS_OUTPUT_SIZE];
	size_t output_size;
};

struct t2hybrid_device {
	struct kref kref;
	atomic_t available;
	struct device *dev;
	struct usb_device *usb_dev;
	u8 interface_number;
	struct completion *quit_completion;
	struct ptx_chrdev_group *chrdev_group;
	struct ptx_chrdev *chrdev;
	/*
	 * ptx_chrdev の open / release / tune / set_capture / 読み出しと、機器への制御転送の組を直列化する。
	 * 制御転送は、選局 1 回で 100 件を超える組が 1 つの操作で、間に別の転送が入ると状態が壊れる。
	 */
	struct mutex operation_lock;
	struct t2hybrid core;
	/* 冷えた状態から選局したか (初期化と校正を含む選局は、機器の電源投入後の最初の 1 回だけ) */
	bool started;
	bool capture_enabled;
	bool streaming;
	/* URB を回収した後の、代替設定 0 への切り替えに失敗した。停止の再試行でやり直す (operation_lock の下)。 */
	bool alt_restore_pending;
	/* 受信を止める最中は、完了処理から URB を出し直さない */
	atomic_t iso_running;
	struct t2hybrid_iso_urb iso[T2HYBRID_ISO_URB_NUM];
	/* 出し直しに失敗した URB を、完了処理の外で出し直す。全 URB が失敗しても、次の完了処理は来ないため必要になる。 */
	struct delayed_work resubmit_work;
	struct t2hybrid_stream_context stream;
	/* 診断用の計数 (受信ごとに止めるときに記録する) */
	atomic_t iso_errors;
	atomic_t iso_resubmit_failures;
};

int t2hybrid_device_init(struct t2hybrid_device *device, struct device *dev, struct usb_interface *intf,
			 struct ptx_chrdev_context *chrdev_ctx, struct completion *quit_completion);
void t2hybrid_device_term(struct t2hybrid_device *device);

#endif
