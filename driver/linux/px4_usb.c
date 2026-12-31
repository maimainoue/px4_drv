// SPDX-License-Identifier: GPL-2.0-only
/*
 * PTX driver for USB devices (px4_usb.c)
 *
 * Copyright (c) 2018-2021 nns779
 */

#include "print_format.h"
#include "px4_usb.h"

#include <linux/types.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/completion.h>
#include <linux/slab.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/usb.h>
#include <linux/version.h>

#include "px4_usb_params.h"
#include "px4_device_params.h"
#include "ptx_chrdev.h"
#include "px4_card.h"
#include "px4_device.h"
#include "pxmlt_device.h"
#include "isdb2056_device.h"
#include "isdbt2071_device.h"
#include "t230c_device.h"
#include "siano_device.h"
#include "torne_device.h"
#include "dt295_device.h"
#include "xz_device.h"
#include "fz_device.h"
#include "tbs5530_device.h"
#include "ut100b_device.h"
#include "hz2w_device.h"
#include "mactv_device.h"
#include "t2hybrid_device.h"
#include "fsusb2n_device.h"

/*
 * fallthrough は Linux 5.4 で追加されたため、それより古いカーネルでは 5.4 と同じ定義を置く
 * 5.3 は case の落ち込みの警告が有効なので、コンパイラーが対応していれば属性を使う
 */
#ifndef fallthrough
#if defined(__has_attribute)
#if __has_attribute(__fallthrough__)
#define fallthrough __attribute__((__fallthrough__))
#endif
#endif
#ifndef fallthrough
#define fallthrough do {} while (0)
#endif
#endif

#ifndef PX4_USB_MAX_DEVICE
#define PX4_USB_MAX_DEVICE	16
#endif
#define PX4_USB_MAX_CHRDEV	(PX4_USB_MAX_DEVICE * PX4_CHRDEV_NUM)

#ifndef PXMLT5_USB_MAX_DEVICE
#define PXMLT5_USB_MAX_DEVICE	14
#endif
#define PXMLT5_USB_MAX_CHRDEV	(PXMLT5_USB_MAX_DEVICE * PXMLT5_CHRDEV_NUM)

#ifndef PXMLT8_USB_MAX_DEVICE
#define PXMLT8_USB_MAX_DEVICE	8
#endif
#define PXMLT8_USB_MAX_CHRDEV	(PXMLT8_USB_MAX_DEVICE * PXMLT8_CHRDEV_NUM)

#ifndef ISDB2056_USB_MAX_DEVICE
#define ISDB2056_USB_MAX_DEVICE		64
#endif
#define ISDB2056_USB_MAX_CHRDEV		(ISDB2056_USB_MAX_DEVICE * ISDB2056_CHRDEV_NUM)

#ifndef ISDB6014_4TS_USB_MAX_DEVICE
#define ISDB6014_4TS_USB_MAX_DEVICE	16
#endif
#define ISDB6014_4TS_USB_MAX_CHRDEV	(ISDB6014_4TS_USB_MAX_DEVICE * ISDB6014_4TS_CHRDEV_NUM)

#ifndef PXM1UR_USB_MAX_DEVICE
#define PXM1UR_USB_MAX_DEVICE	64
#endif
#define PXM1UR_USB_MAX_CHRDEV	(PXM1UR_USB_MAX_DEVICE * ISDB2056_CHRDEV_NUM)

#ifndef PXS1UR_USB_MAX_DEVICE
#define PXS1UR_USB_MAX_DEVICE	64
#endif
#define PXS1UR_USB_MAX_CHRDEV	(PXS1UR_USB_MAX_DEVICE * ISDB2056_CHRDEV_NUM)

#ifndef ISDBT2071_USB_MAX_DEVICE
#define ISDBT2071_USB_MAX_DEVICE	64
#endif
#define ISDBT2071_USB_MAX_CHRDEV	(ISDBT2071_USB_MAX_DEVICE * ISDBT2071_CHRDEV_NUM)

#ifndef TORNE_USB_MAX_DEVICE
#define TORNE_USB_MAX_DEVICE	16
#endif
#define TORNE_USB_MAX_CHRDEV	(TORNE_USB_MAX_DEVICE * TORNE_CHRDEV_NUM)

#ifndef DT295_USB_MAX_DEVICE
#define DT295_USB_MAX_DEVICE	16
#endif
#define DT295_USB_MAX_CHRDEV	(DT295_USB_MAX_DEVICE * DT295_CHRDEV_NUM)

#ifndef XZ_USB_MAX_DEVICE
#define XZ_USB_MAX_DEVICE	16
#endif
#define XZ_USB_MAX_CHRDEV	(XZ_USB_MAX_DEVICE * XZ_CHRDEV_NUM)

#ifndef FZ_USB_MAX_DEVICE
#define FZ_USB_MAX_DEVICE	16
#endif
#define FZ_USB_MAX_CHRDEV	(FZ_USB_MAX_DEVICE * FZ_CHRDEV_NUM)

#ifndef TBS5530_USB_MAX_DEVICE
#define TBS5530_USB_MAX_DEVICE	16
#endif
#define TBS5530_USB_MAX_CHRDEV	(TBS5530_USB_MAX_DEVICE * TBS5530_CHRDEV_NUM)

#ifndef UT100B_USB_MAX_DEVICE
#define UT100B_USB_MAX_DEVICE	16
#endif
#define UT100B_USB_MAX_CHRDEV	(UT100B_USB_MAX_DEVICE * UT100B_CHRDEV_NUM)

#ifndef HZ2W_USB_MAX_DEVICE
#define HZ2W_USB_MAX_DEVICE	16
#endif
#define HZ2W_USB_MAX_CHRDEV	(HZ2W_USB_MAX_DEVICE * HZ2W_CHRDEV_NUM)

#ifndef MACTV_USB_MAX_DEVICE
#define MACTV_USB_MAX_DEVICE	16
#endif
#define MACTV_USB_MAX_CHRDEV	(MACTV_USB_MAX_DEVICE * MACTV_CHRDEV_NUM)

#ifndef T2HYBRID_USB_MAX_DEVICE
#define T2HYBRID_USB_MAX_DEVICE	16
#endif
#define T2HYBRID_USB_MAX_CHRDEV	(T2HYBRID_USB_MAX_DEVICE * T2HYBRID_CHRDEV_NUM)

/* PX-Q1UD は USB function ごとに 1 受信機を持つため、4 受信機分の USB デバイスが接続される。 */
#ifndef SIANO_USB_MAX_DEVICE
#define SIANO_USB_MAX_DEVICE	64
#endif
#define SIANO_USB_MAX_CHRDEV	(SIANO_USB_MAX_DEVICE * SIANO_CHRDEV_NUM)

#ifndef FSUSB2N_USB_MAX_DEVICE
#define FSUSB2N_USB_MAX_DEVICE	16
#endif
#define FSUSB2N_USB_MAX_CHRDEV	(FSUSB2N_USB_MAX_DEVICE * FSUSB2N_CHRDEV_NUM)


struct px4_usb_context {
	enum px4_usb_device_type type;
	struct completion quit_completion;
	/* interface 属性を作成した場合だけ保持する */
	char *reader_id;
	union {
		struct px4_device px4;
		struct pxmlt_device pxmlt;
		struct isdb2056_device isdb2056;
		struct isdbt2071_device isdbt2071;
		struct t230c_device t230c;
		struct siano_device siano;
		struct torne_device torne;
		struct dt295_device dt295;
		struct xz_device xz;
		struct fz_device fz;
		struct tbs5530_device tbs5530;
		struct ut100b_device ut100b;
		struct hz2w_device hz2w;
		struct mactv_device mactv;
		struct t2hybrid_device t2hybrid;
		struct fsusb2n_device fsusb2n;
	} ctx;
};

static struct ptx_chrdev_context *px4_usb_chrdev_ctx[MAX_USB_DEVICE_TYPE];

static ssize_t interface_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct px4_usb_context *ctx = usb_get_intfdata(to_usb_interface(dev));

	return scnprintf(buf, PAGE_SIZE, "ID: %s\n", ctx->reader_id);
}

static DEVICE_ATTR_RO(interface);

static int px4_usb_init_bridge(struct device *dev, struct usb_device *usb_dev,
			       struct it930x_bridge *it930x)
{
	struct itedtv_bus *bus = &it930x->bus;

	bus->dev = dev;
	bus->type = ITEDTV_BUS_USB;
	bus->usb.dev = usb_dev;
	bus->usb.ctrl_timeout = px4_usb_params.ctrl_timeout;
	bus->usb.streaming.urb_buffer_size = 188 * px4_usb_params.urb_max_packets;
	bus->usb.streaming.urb_num = px4_usb_params.max_urbs;
	bus->usb.streaming.no_dma = px4_usb_params.no_dma;

	it930x->dev = dev;
	it930x->config.xfer_size = 188 * px4_usb_params.xfer_packets;
	it930x->config.i2c_speed = 0x07;

	return 0;
}

static int px4_usb_probe(struct usb_interface *intf,
			 const struct usb_device_id *id)
{
	int ret = 0;
	struct device *dev;
	struct usb_device *usb_dev;
	struct px4_usb_context *ctx;

	dev = &intf->dev;
	usb_dev = interface_to_usbdev(intf);

	if (usb_dev->speed < USB_SPEED_HIGH)
		dev_warn(dev, "This device is operating as USB 1.1.\n");

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		dev_err(dev, "px4_usb_probe: kzalloc(sizeof(*ctx)) failed.\n");
		return -ENOMEM;
	}

	init_completion(&ctx->quit_completion);
	usb_set_intfdata(intf, ctx);

	/*
	 * pcscd は USB インターフェースの interface 属性を角括弧で囲んでリーダー名に加える
	 * USB デバイス追加の通知で ID を読めるよう、ファームウェアの読み込みなど時間のかかる初期化より先に公開する
	 * カードリーダーの有無は機種別の初期化処理で判定するため、ここではインターフェース名のない全機器に属性を作る
	 */
	if (!intf->cur_altsetting->string) {
		char *reader_id = px4_card_reader_id(usb_dev);

		if (IS_ERR(reader_id)) {
			if (PTR_ERR(reader_id) != -EINVAL)
				dev_warn(dev, "Card reader ID allocation failed: %ld\n",
					 PTR_ERR(reader_id));
		} else {
			ctx->reader_id = reader_id;
			ret = device_create_file(dev, &dev_attr_interface);
			if (ret) {
				/* 属性の作成に失敗しても、チューナーの初期化は続ける */
				dev_warn(dev, "USB interface attribute creation failed: %d\n", ret);
				kfree(ctx->reader_id);
				ctx->reader_id = NULL;
			}
		}
	}

	switch (id->idVendor) {
	case 0x0511:
	{
		bool px4_multi_device = false;
		bool px4_use_mldev = false;
		enum pxmlt_model pxmlt5_model = PXMLT5PE_MODEL;
		enum pxmlt_model pxmlt8_model = PXMLT8PE5_MODEL;

		switch (id->idProduct) {
		case USB_PID_PX_Q3U4:
		case USB_PID_PX_Q3PE4:
		case USB_PID_PX_Q3PE5:
			px4_multi_device = true;
			if (!px4_device_params.disable_multi_device_power_control)
				px4_use_mldev = true;

			dev_info(dev, "Multi-device power control: %s\n",
				 (px4_use_mldev) ? "enabled" : "disabled");
			fallthrough;
		case USB_PID_PX_W3U4:
		case USB_PID_PX_W3PE4:
		case USB_PID_PX_W3PE5:
			ret = px4_usb_init_bridge(dev, usb_dev,
						  &ctx->ctx.px4.it930x);
			if (ret)
				break;

			ctx->type = PX4_USB_DEVICE;
			ret = px4_device_init(&ctx->ctx.px4, dev,
					      usb_dev->serial, px4_multi_device,
					      px4_use_mldev,
					      px4_usb_chrdev_ctx[PX4_USB_DEVICE],
					      &ctx->quit_completion);
			break;

		case USB_PID_PX_MLT5U:
			pxmlt5_model = PXMLT5U_MODEL;
			fallthrough;
		/* DTV02A-5TS-P は PX-MLT5PE のリブランド品で、PID の差異以外は同一デバイス */
		case USB_PID_PX_MLT5PE:
		case USB_PID_EBETTER_DTV02A_5TS_P:
			ret = px4_usb_init_bridge(dev, usb_dev,
						  &ctx->ctx.pxmlt.it930x);
			if (ret)
				break;

			ctx->type = PXMLT5_USB_DEVICE;
			ret = pxmlt_device_init(&ctx->ctx.pxmlt, dev, pxmlt5_model,
						px4_usb_chrdev_ctx[PXMLT5_USB_DEVICE],
						&ctx->quit_completion);
			break;

		case USB_PID_PX_MLT8PE3:
			pxmlt8_model = PXMLT8PE3_MODEL;
			fallthrough;
		case USB_PID_PX_MLT8PE5:
			ret = px4_usb_init_bridge(dev, usb_dev,
						  &ctx->ctx.pxmlt.it930x);
			if (ret)
				break;

			ctx->type = PXMLT8_USB_DEVICE;
			ret = pxmlt_device_init(&ctx->ctx.pxmlt, dev, pxmlt8_model,
						px4_usb_chrdev_ctx[PXMLT8_USB_DEVICE],
						&ctx->quit_completion);
			break;

		case USB_PID_DIGIBEST_ISDB2056:
			ret = px4_usb_init_bridge(dev, usb_dev,
						  &ctx->ctx.isdb2056.it930x);
			if (ret)
				break;

			ctx->type = ISDB2056_USB_DEVICE;
			ret = isdb2056_device_init(&ctx->ctx.isdb2056, dev, ISDB2056_MODEL,
						   px4_usb_chrdev_ctx[ISDB2056_USB_DEVICE],
						   &ctx->quit_completion);
			break;

		case USB_PID_DIGIBEST_ISDB2056N:
			ret = px4_usb_init_bridge(dev, usb_dev,
						  &ctx->ctx.isdb2056.it930x);
			if (ret)
				break;

			ctx->type = ISDB2056_USB_DEVICE;
			ret = isdb2056_device_init(&ctx->ctx.isdb2056, dev, ISDB2056N_MODEL,
						   px4_usb_chrdev_ctx[ISDB2056_USB_DEVICE],
						   &ctx->quit_completion);
			break;

		case USB_PID_DIGIBEST_ISDB6014_4TS:
			ret = px4_usb_init_bridge(dev, usb_dev,
						  &ctx->ctx.pxmlt.it930x);
			if (ret)
				break;

			ctx->type = ISDB6014_4TS_USB_DEVICE;
			ret = pxmlt_device_init(&ctx->ctx.pxmlt, dev, ISDB6014_4TS_MODEL,
						px4_usb_chrdev_ctx[ISDB6014_4TS_USB_DEVICE],
						&ctx->quit_completion);
			break;

		case USB_PID_PX_M1UR:
			ret = px4_usb_init_bridge(dev, usb_dev,
						  &ctx->ctx.isdb2056.it930x);
			if (ret)
				break;

			/* ISDB2056 と同じ処理で動かし、デバイスファイル名 (pxm1urvideo) だけを分ける */
			ctx->type = PXM1UR_USB_DEVICE;
			ret = isdb2056_device_init(&ctx->ctx.isdb2056, dev, PXM1UR_MODEL,
						   px4_usb_chrdev_ctx[PXM1UR_USB_DEVICE],
						   &ctx->quit_completion);
			break;

		case USB_PID_PX_S1UR:
			ret = px4_usb_init_bridge(dev, usb_dev,
						  &ctx->ctx.isdb2056.it930x);
			if (ret)
				break;

			ctx->type = PXS1UR_USB_DEVICE;
			ret = isdb2056_device_init(&ctx->ctx.isdb2056, dev, PXS1UR_MODEL,
						   px4_usb_chrdev_ctx[PXS1UR_USB_DEVICE],
						   &ctx->quit_completion);
			break;

		case USB_PID_DIGIBEST_ISDBT2071:
			ret = px4_usb_init_bridge(dev, usb_dev,
						&ctx->ctx.isdbt2071.it930x);
			if (ret)
				break;

			ctx->type = ISDBT2071_USB_DEVICE;
			ret = isdbt2071_device_init(&ctx->ctx.isdbt2071, dev,
						px4_usb_chrdev_ctx[ISDBT2071_USB_DEVICE],
						&ctx->quit_completion);
			break;

		case USB_PID_KEIAN_KTV_FSUSB2N:
			/* EM2874 のブリッジ。IT930x ではないため、px4_usb_init_bridge は使わない */
			ctx->type = FSUSB2N_USB_DEVICE;
			ret = fsusb2n_device_init(&ctx->ctx.fsusb2n, dev, intf,
						  px4_usb_chrdev_ctx[FSUSB2N_USB_DEVICE],
						  &ctx->quit_completion);
			break;

		default:
			ret = -EINVAL;
			break;
		}

		break;
	}

	case USB_VID_SIANO:
		/* Quixun QRS-UT100B (3275:7020) は、Siano RIO と USB の VID が同じ */
		if (id->idProduct == USB_PID_QUIXUN_QRS_UT100B) {
			ctx->type = UT100B_USB_DEVICE;
			ret = ut100b_device_init(&ctx->ctx.ut100b, dev, intf,
						 px4_usb_chrdev_ctx[UT100B_USB_DEVICE],
						 &ctx->quit_completion);
			break;
		}
		if (id->idProduct != USB_PID_SIANO_RIO) {
			ret = -EINVAL;
			break;
		}

		ctx->type = SIANO_USB_DEVICE;
		ret = siano_device_init(&ctx->ctx.siano, dev, intf,
					px4_usb_chrdev_ctx[SIANO_USB_DEVICE],
					&ctx->quit_completion);
		break;

	case USB_VID_MYGICA:
		if (id->idProduct != USB_PID_MYGICA_T230C2 && id->idProduct != USB_PID_MYGICA_T230A) {
			ret = -EINVAL;
			break;
		}

		ctx->type = T230C_USB_DEVICE;
		ret = t230c_device_init(&ctx->ctx.t230c, dev, intf,
					px4_usb_chrdev_ctx[PX4_USB_DEVICE],
					&ctx->quit_completion);
		break;

	case USB_VID_SONY:
		if (id->idProduct != USB_PID_TORNE) {
			ret = -EINVAL;
			break;
		}

		ctx->type = TORNE_USB_DEVICE;
		ret = torne_device_init(&ctx->ctx.torne, dev, intf,
					px4_usb_chrdev_ctx[TORNE_USB_DEVICE],
					&ctx->quit_completion);
		break;

	case USB_VID_PIXELA:
		if (id->idProduct != USB_PID_PIX_DT295_REV01 &&
		    id->idProduct != USB_PID_PIX_DT295_REV02 &&
		    id->idProduct != USB_PID_PIX_DT195) {
			ret = -EINVAL;
			break;
		}

		ctx->type = DT295_USB_DEVICE;
		ret = dt295_device_init(&ctx->ctx.dt295, dev, intf,
					px4_usb_chrdev_ctx[DT295_USB_DEVICE],
					&ctx->quit_completion);
		break;

	case USB_VID_IODATA:
		/* GV-MACTV は、地上波 1 系統と内蔵カード (firmware 送信後の warm だけ) */
		if (id->idProduct == USB_PID_IODATA_GV_MACTV) {
			ctx->type = MACTV_USB_DEVICE;
			ret = mactv_device_init(&ctx->ctx.mactv, dev, intf,
					       px4_usb_chrdev_ctx[MACTV_USB_DEVICE],
					       &ctx->quit_completion);
			break;
		}
		/* GV-MVP/HZ2W は、地上波 2 系統と内蔵カード (firmware 送信後の warm だけ) */
		if (id->idProduct == USB_PID_IODATA_GV_MVP_HZ2W) {
			ctx->type = HZ2W_USB_DEVICE;
			ret = hz2w_device_init(&ctx->ctx.hz2w, dev, intf,
					       px4_usb_chrdev_ctx[HZ2W_USB_DEVICE],
					       &ctx->quit_completion);
			break;
		}
		/* GV-MVP/FZ 系は、mb86 共通層の boot0 直接方式 (純正ファームウェアを使わない) */
		if (id->idProduct == USB_PID_IODATA_GV_MVP_FZ ||
		    id->idProduct == USB_PID_IODATA_GV_MVP_FZ_WH ||
		    id->idProduct == USB_PID_IODATA_GV_MVP_FZ_LO ||
		    id->idProduct == USB_PID_IODATA_GV_DTX051 ||
		    id->idProduct == USB_PID_IODATA_GV_M2TV) {
			ctx->type = FZ_USB_DEVICE;
			ret = fz_device_init(&ctx->ctx.fz, dev, intf,
					     px4_usb_chrdev_ctx[FZ_USB_DEVICE],
					     &ctx->quit_completion);
			break;
		}
		if (id->idProduct != USB_PID_IODATA_GV_MVP_XZ) {
			ret = -EINVAL;
			break;
		}

		ctx->type = XZ_USB_DEVICE;
		ret = xz_device_init(&ctx->ctx.xz, dev, intf,
				     px4_usb_chrdev_ctx[XZ_USB_DEVICE],
				     &ctx->quit_completion);
		break;

	case USB_VID_ASTROMETA:
		if (id->idProduct != USB_PID_ASTROMETA_T2HYBRID) {
			ret = -EINVAL;
			break;
		}

		ctx->type = T2HYBRID_USB_DEVICE;
		ret = t2hybrid_device_init(&ctx->ctx.t2hybrid, dev, intf,
					   px4_usb_chrdev_ctx[T2HYBRID_USB_DEVICE],
					   &ctx->quit_completion);
		break;

	case USB_VID_TBS:
		if (id->idProduct != USB_PID_TBS_5530) {
			ret = -EINVAL;
			break;
		}

		ctx->type = TBS5530_USB_DEVICE;
		ret = tbs5530_device_init(&ctx->ctx.tbs5530, dev, intf,
					  px4_usb_chrdev_ctx[TBS5530_USB_DEVICE],
					  &ctx->quit_completion);
		break;

	default:
		ret = -EINVAL;
		break;
	}

	if (ret)
		goto fail;

	get_device(dev);

	return 0;

fail:
	if (ctx->reader_id)
		device_remove_file(dev, &dev_attr_interface);
	usb_set_intfdata(intf, NULL);
	kfree(ctx->reader_id);
	kfree(ctx);

	return ret;
}

static void px4_usb_disconnect(struct usb_interface *intf)
{
	struct px4_usb_context *ctx;

	ctx = usb_get_intfdata(intf);
	if (!ctx) {
		pr_err("px4_usb_disconnect: ctx is NULL.\n");
		return;
	}

	/* unbind でもモジュールの関数への参照が残るため、属性を削除して interface_show() の完了を待ってから ctx を解放する */
	if (ctx->reader_id)
		device_remove_file(&intf->dev, &dev_attr_interface);
	usb_set_intfdata(intf, NULL);

	switch (ctx->type) {
	case PX4_USB_DEVICE:
		px4_device_term(&ctx->ctx.px4);
		wait_for_completion(&ctx->quit_completion);
		break;

	case PXMLT5_USB_DEVICE:
	case PXMLT8_USB_DEVICE:
	case ISDB6014_4TS_USB_DEVICE:
		pxmlt_device_term(&ctx->ctx.pxmlt);
		wait_for_completion(&ctx->quit_completion);
		break;

	case ISDB2056_USB_DEVICE:
	case PXM1UR_USB_DEVICE:
	case PXS1UR_USB_DEVICE:
		isdb2056_device_term(&ctx->ctx.isdb2056);
		wait_for_completion(&ctx->quit_completion);
		break;

	case ISDBT2071_USB_DEVICE:
		isdbt2071_device_term(&ctx->ctx.isdbt2071);
		wait_for_completion(&ctx->quit_completion);
		break;

	case SIANO_USB_DEVICE:
		siano_device_term(&ctx->ctx.siano);
		wait_for_completion(&ctx->quit_completion);
		break;

	case T230C_USB_DEVICE:
		t230c_device_term(&ctx->ctx.t230c);
		wait_for_completion(&ctx->quit_completion);
		break;

	case TORNE_USB_DEVICE:
		torne_device_term(&ctx->ctx.torne);
		wait_for_completion(&ctx->quit_completion);
		break;

	case DT295_USB_DEVICE:
		dt295_device_term(&ctx->ctx.dt295);
		wait_for_completion(&ctx->quit_completion);
		break;

	case XZ_USB_DEVICE:
		xz_device_term(&ctx->ctx.xz);
		wait_for_completion(&ctx->quit_completion);
		break;

	case FZ_USB_DEVICE:
		fz_device_term(&ctx->ctx.fz);
		wait_for_completion(&ctx->quit_completion);
		break;

	case TBS5530_USB_DEVICE:
		tbs5530_device_term(&ctx->ctx.tbs5530);
		wait_for_completion(&ctx->quit_completion);
		break;

	case UT100B_USB_DEVICE:
		ut100b_device_term(&ctx->ctx.ut100b);
		wait_for_completion(&ctx->quit_completion);
		break;

	case HZ2W_USB_DEVICE:
		hz2w_device_term(&ctx->ctx.hz2w);
		wait_for_completion(&ctx->quit_completion);
		break;

	case MACTV_USB_DEVICE:
		mactv_device_term(&ctx->ctx.mactv);
		wait_for_completion(&ctx->quit_completion);
		break;

	case T2HYBRID_USB_DEVICE:
		t2hybrid_device_term(&ctx->ctx.t2hybrid);
		wait_for_completion(&ctx->quit_completion);
		break;

	case FSUSB2N_USB_DEVICE:
		fsusb2n_device_term(&ctx->ctx.fsusb2n);
		wait_for_completion(&ctx->quit_completion);
		break;

	default:
		/* unknown device */
		break;
	}

	dev_dbg(&intf->dev, "px4_usb_disconnect: release\n");

	put_device(&intf->dev);
	kfree(ctx->reader_id);
	kfree(ctx);

	return;
}

static int px4_usb_suspend(struct usb_interface *intf, pm_message_t message)
{
	return -ENOSYS;
}

static int px4_usb_resume(struct usb_interface *intf)
{
	return 0;
}

static const struct usb_device_id px4_usb_ids[] = {
	{ USB_DEVICE(0x0511, USB_PID_PX_W3U4) },
	{ USB_DEVICE(0x0511, USB_PID_PX_Q3U4) },
	{ USB_DEVICE(0x0511, USB_PID_PX_W3PE4) },
	{ USB_DEVICE(0x0511, USB_PID_PX_Q3PE4) },
	{ USB_DEVICE(0x0511, USB_PID_PX_W3PE5) },
	{ USB_DEVICE(0x0511, USB_PID_PX_Q3PE5) },
	{ USB_DEVICE(0x0511, USB_PID_PX_MLT5U) },
	{ USB_DEVICE(0x0511, USB_PID_PX_MLT5PE) },
	{ USB_DEVICE(0x0511, USB_PID_EBETTER_DTV02A_5TS_P) },
	{ USB_DEVICE(0x0511, USB_PID_PX_MLT8PE3) },
	{ USB_DEVICE(0x0511, USB_PID_PX_MLT8PE5) },
	{ USB_DEVICE(0x0511, USB_PID_DIGIBEST_ISDB2056) },
	{ USB_DEVICE(0x0511, USB_PID_DIGIBEST_ISDB2056N) },
	{ USB_DEVICE(0x0511, USB_PID_DIGIBEST_ISDB6014_4TS) },
	{ USB_DEVICE(0x0511, USB_PID_PX_M1UR) },
	{ USB_DEVICE(0x0511, USB_PID_PX_S1UR) },
	{ USB_DEVICE(0x0511, USB_PID_DIGIBEST_ISDBT2071) },
	{ USB_DEVICE(USB_VID_MYGICA, USB_PID_MYGICA_T230C2) },
	{ USB_DEVICE(USB_VID_MYGICA, USB_PID_MYGICA_T230A) },
	{ USB_DEVICE(USB_VID_SIANO, USB_PID_SIANO_RIO) },
	{ USB_DEVICE(USB_VID_SONY, USB_PID_TORNE) },
	{ USB_DEVICE(USB_VID_PIXELA, USB_PID_PIX_DT295_REV01) },
	{ USB_DEVICE(USB_VID_PIXELA, USB_PID_PIX_DT295_REV02) },
	{ USB_DEVICE(USB_VID_PIXELA, USB_PID_PIX_DT195) },
	{ USB_DEVICE(USB_VID_IODATA, USB_PID_IODATA_GV_MVP_XZ) },
	{ USB_DEVICE(USB_VID_IODATA, USB_PID_IODATA_GV_MVP_FZ) },
	{ USB_DEVICE(USB_VID_IODATA, USB_PID_IODATA_GV_MVP_FZ_WH) },
	{ USB_DEVICE(USB_VID_IODATA, USB_PID_IODATA_GV_MVP_FZ_LO) },
	{ USB_DEVICE(USB_VID_IODATA, USB_PID_IODATA_GV_DTX051) },
	{ USB_DEVICE(USB_VID_IODATA, USB_PID_IODATA_GV_M2TV) },
	{ USB_DEVICE(USB_VID_IODATA, USB_PID_IODATA_GV_MVP_HZ2W) },
	{ USB_DEVICE(USB_VID_IODATA, USB_PID_IODATA_GV_MACTV) },
	{ USB_DEVICE(USB_VID_TBS, USB_PID_TBS_5530) },
	/* 複合デバイスのうち、映像の MI_00 だけを受け持つ (MI_01 はリモコン) */
	{ USB_DEVICE_INTERFACE_NUMBER(USB_VID_SIANO, USB_PID_QUIXUN_QRS_UT100B, 0) },
	/* 複合デバイスのうち、TS の isochronous エンドポイントを持つインターフェース 2 だけを受け持つ */
	{ USB_DEVICE_INTERFACE_NUMBER(USB_VID_ASTROMETA, USB_PID_ASTROMETA_T2HYBRID, 2) },
	/* 慶安 KTV-FSUSB2N / KTV-FSPCIE。TS のインターフェース 0 だけを受け持つ */
	{ USB_DEVICE_INTERFACE_NUMBER(0x0511, USB_PID_KEIAN_KTV_FSUSB2N, 0) },
	{ 0 }
};

MODULE_DEVICE_TABLE(usb, px4_usb_ids);

static struct usb_driver px4_usb_driver = {
	.name = "px4_usb",
	.probe = px4_usb_probe,
	.disconnect = px4_usb_disconnect,
	.suspend = px4_usb_suspend,
	.resume = px4_usb_resume,
	.id_table = px4_usb_ids
};

int px4_usb_register(void)
{
	int ret = 0;

	pr_debug("px4_usb_register: PX4_USB_MAX_DEVICE: %d\n", PX4_USB_MAX_DEVICE);
	pr_debug("px4_usb_register: PXMLT5_USB_MAX_DEVICE: %d\n", PXMLT5_USB_MAX_DEVICE);
	pr_debug("px4_usb_register: PXMLT8_USB_MAX_DEVICE: %d\n", PXMLT8_USB_MAX_DEVICE);
	pr_debug("px4_usb_register: ISDB2056_USB_MAX_DEVICE: %d\n", ISDB2056_USB_MAX_DEVICE);
	pr_debug("px4_usb_register: ISDB6014_4TS_USB_MAX_DEVICE: %d\n", ISDB6014_4TS_USB_MAX_DEVICE);
	pr_debug("px4_usb_register: PXM1UR_USB_MAX_DEVICE: %d\n", PXM1UR_USB_MAX_DEVICE);
	pr_debug("px4_usb_register: PXS1UR_USB_MAX_DEVICE: %d\n", PXS1UR_USB_MAX_DEVICE);
	pr_debug("px4_usb_register: ISDBT2071_USB_MAX_DEVICE: %d\n", ISDBT2071_USB_MAX_DEVICE);

	memset(&px4_usb_chrdev_ctx, 0, sizeof(px4_usb_chrdev_ctx));

	ret = ptx_chrdev_context_create("px4", "px4video",
					PX4_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[PX4_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"px4\") failed.\n");
		goto fail;
	}

	ret = ptx_chrdev_context_create("pxmlt5", "pxmlt5video",
					PXMLT5_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[PXMLT5_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"pxmlt5\") failed.\n");
		goto fail_mlt5;
	}

	ret = ptx_chrdev_context_create("pxmlt8", "pxmlt8video",
					PXMLT8_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[PXMLT8_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"pxmlt8\") failed.\n");
		goto fail_mlt8;
	}

	ret = ptx_chrdev_context_create("isdb2056", "isdb2056video",
					ISDB2056_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[ISDB2056_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"isdb2056\") failed.\n");
		goto fail_isdb2056;
	}

	ret = ptx_chrdev_context_create("isdb6014", "isdb6014video",
					ISDB6014_4TS_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[ISDB6014_4TS_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"isdb6014\") failed.\n");
		goto fail_isdb6014;
	}

	ret = ptx_chrdev_context_create("pxm1ur", "pxm1urvideo",
					PXM1UR_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[PXM1UR_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"pxm1ur\") failed.\n");
		goto fail_pxm1ur;
	}

	ret = ptx_chrdev_context_create("pxs1ur", "pxs1urvideo",
					PXS1UR_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[PXS1UR_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"pxs1ur\") failed.\n");
		goto fail_pxs1ur;
	}

	ret = ptx_chrdev_context_create("isdbt2071", "isdbt2071video",
					ISDBT2071_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[ISDBT2071_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"isdbt2071\") failed.\n");
		goto fail_isdbt2071;
	}

	ret = ptx_chrdev_context_create("torne", "tornevideo",
					TORNE_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[TORNE_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"torne\") failed.\n");
		goto fail_torne;
	}

	ret = ptx_chrdev_context_create("dt295", "dt295video",
					DT295_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[DT295_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"dt295\") failed.\n");
		goto fail_dt295;
	}

	ret = ptx_chrdev_context_create("xz", "xzvideo",
					XZ_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[XZ_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"xz\") failed.\n");
		goto fail_xz;
	}

	ret = ptx_chrdev_context_create("fz", "fzvideo",
					FZ_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[FZ_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"fz\") failed.\n");
		goto fail_fz;
	}

	ret = ptx_chrdev_context_create("tbs5530", "tbs5530video",
					TBS5530_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[TBS5530_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"tbs5530\") failed.\n");
		goto fail_tbs5530;
	}

	ret = ptx_chrdev_context_create("ut100b", "ut100bvideo",
					UT100B_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[UT100B_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"ut100b\") failed.\n");
		goto fail_ut100b;
	}

	ret = ptx_chrdev_context_create("hz2w", "hz2wvideo",
					HZ2W_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[HZ2W_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"hz2w\") failed.\n");
		goto fail_hz2w;
	}

	ret = ptx_chrdev_context_create("mactv", "mactvvideo",
					MACTV_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[MACTV_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"mactv\") failed.\n");
		goto fail_mactv;
	}

	ret = ptx_chrdev_context_create("t2hybrid", "t2hybridvideo",
					T2HYBRID_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[T2HYBRID_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"t2hybrid\") failed.\n");
		goto fail_t2hybrid;
	}

	/*
	 * Siano は PX4 系の「S, S, T, T」の並びを前提にする px4video* とは別の名前にする。
	 * px4video* へ混ぜると、同時接続した PX-W3U4 等と接続順で番号が入れ替わり、
	 * recpt1 や recisdb に渡すデバイスパスを取り違える。
	 */
	ret = ptx_chrdev_context_create("siano", "sianovideo",
					SIANO_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[SIANO_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"siano\") failed.\n");
		goto fail_siano;
	}

	ret = ptx_chrdev_context_create("fsusb2n", "fsusb2nvideo",
					FSUSB2N_USB_MAX_CHRDEV,
					&px4_usb_chrdev_ctx[FSUSB2N_USB_DEVICE]);
	if (ret) {
		pr_err("px4_usb_register: ptx_chrdev_context_create(\"fsusb2n\") failed.\n");
		goto fail_fsusb2n;
	}

	ret = usb_register(&px4_usb_driver);
	if (ret) {
		pr_err("px4_usb_register: usb_register() failed.\n");
		goto fail_usb;
	}

	return 0;

fail_usb:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[FSUSB2N_USB_DEVICE]);

fail_fsusb2n:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[SIANO_USB_DEVICE]);

fail_siano:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[T2HYBRID_USB_DEVICE]);

fail_t2hybrid:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[MACTV_USB_DEVICE]);

fail_mactv:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[HZ2W_USB_DEVICE]);

fail_hz2w:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[UT100B_USB_DEVICE]);

fail_ut100b:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[TBS5530_USB_DEVICE]);

fail_tbs5530:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[FZ_USB_DEVICE]);

fail_fz:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[XZ_USB_DEVICE]);

fail_xz:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[DT295_USB_DEVICE]);

fail_dt295:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[TORNE_USB_DEVICE]);

fail_torne:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[ISDBT2071_USB_DEVICE]);

fail_isdbt2071:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[PXS1UR_USB_DEVICE]);

fail_pxs1ur:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[PXM1UR_USB_DEVICE]);

fail_pxm1ur:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[ISDB6014_4TS_USB_DEVICE]);

fail_isdb6014:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[ISDB2056_USB_DEVICE]);

fail_isdb2056:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[PXMLT8_USB_DEVICE]);

fail_mlt8:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[PXMLT5_USB_DEVICE]);

fail_mlt5:
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[PX4_USB_DEVICE]);

fail:
	return ret;
}

void px4_usb_unregister(void)
{
	usb_deregister(&px4_usb_driver);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[FSUSB2N_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[SIANO_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[T2HYBRID_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[MACTV_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[HZ2W_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[UT100B_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[TBS5530_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[XZ_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[FZ_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[DT295_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[TORNE_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[ISDBT2071_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[PXS1UR_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[PXM1UR_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[ISDB6014_4TS_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[ISDB2056_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[PXMLT8_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[PXMLT5_USB_DEVICE]);
	ptx_chrdev_context_destroy(px4_usb_chrdev_ctx[PX4_USB_DEVICE]);
}
