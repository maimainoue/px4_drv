// SPDX-License-Identifier: GPL-2.0-only
/*
 * hz2w_core.c - GV-MVP/HZ2W の基板の起動 (GPIO、カード IC のリセット)、周期処理のうちカードの状態、閉じる手順。
 * 要求番号と値は docs/devices/hz2w_records.md (ベンダーのドライバーの通信記録の再現) による。
 */
#include "hz2w_core.h"
#include "hz2w_internal.h"

static int reset_pulse(struct asv5211_bridge *b, u8 mask)
{
	/* ベンダーと同じ 0xff → 0x00 → 0xff。待ちは 25、25、50 ms。転送が失敗したらそこで止めて返す。 */
	int ret = asv5211_gpio(b, false, 0xff, mask, NULL);

	if (ret)
		return ret;
	b->ops->msleep(b->priv, 25);
	ret = asv5211_gpio(b, false, 0x00, mask, NULL);
	if (ret)
		return ret;
	b->ops->msleep(b->priv, 25);
	ret = asv5211_gpio(b, false, 0xff, mask, NULL);
	if (ret)
		return ret;
	b->ops->msleep(b->priv, 50);
	return 0;
}

int hz2w_card_ic_reset(struct asv5211_bridge *b)
{
	u8 aux[1];
	int ret = reset_pulse(b, 0x11);

	if (ret)
		return ret;
	ret = asv5211_ctl_in(b, 0x23, HZ2W_ASIE_ADDR, 0, aux, 1);
	if (ret)
		return ret;
	return asv5211_ctl_in(b, 0x21, 0x0100, 0, aux, 1);
}

int hz2w_board_open(struct asv5211_bridge *b)
{
	u8 info[58];
	u8 aux[3];
	u8 version = 0;
	int ret;

	ret = asv5211_ctl_in(b, 0x0c, 0, 0, info, sizeof(info));
	if (ret)
		return ret;
	/* +0x02 に VID/PID がビッグエンディアンで入る (応答の先頭 1 バイトは状態) */
	if (info[0] != 1 || info[3] != 0x04 || info[4] != 0xbb || info[5] != 0x05 || info[6] != 0x26) {
		b->ops->log(b->priv, ASV5211_LOG_ERR, "unexpected board information");
		return -ENODEV;
	}
	ret = asv5211_ctl_in(b, 0x17, 2, 0, aux, sizeof(aux));
	if (ret)
		return ret;
	/* 起動時の GPIO: 主は 0x07 (mask 0xfb)、拡張は bit1 だけ Low。これを送る前は ASIE5606B が応答しない。 */
	ret = asv5211_gpio(b, false, 0x07, 0xfb, NULL);
	if (ret)
		return ret;
	ret = asv5211_gpio(b, true, 0x00, 0x02, NULL);
	if (ret)
		return ret;
	ret = reset_pulse(b, 0x11);
	if (!ret)
		ret = reset_pulse(b, 0x80);
	if (ret)
		return ret;
	ret = asv5211_reg_read(b, HZ2W_ASIE_ADDR, 0x09, &version);
	if (ret) {
		b->ops->log(b->priv, ASV5211_LOG_ERR, "card interface IC does not respond (%d)", ret);
		return ret;
	}
	/* ベンダーと同じ判定 ((値 >> 1) & 0x0f が 0x0b 以下) */
	if (((version >> 1) & 0x0f) > 0x0b) {
		b->ops->log(b->priv, ASV5211_LOG_ERR, "unexpected card interface IC version 0x%02x", version);
		return -ENODEV;
	}
	/* カード側の起動 (ベンダーの記録の順) */
	asv5211_gpio(b, false, 0x00, 0xd5, NULL);
	asv5211_gpio(b, false, 0xff, 0xd5, NULL);
	ret = reset_pulse(b, 0x11);
	if (ret)
		return ret;
	ret = asv5211_ctl_in(b, 0x23, HZ2W_ASIE_ADDR, 0, aux, 1);
	if (ret)
		return ret;
	ret = asv5211_ctl_in(b, 0x21, 0x0100, 0, aux, 1);
	if (ret)
		return ret;
	/*
	 * カード検出の準備。reg5 に 0xa0 を書いてから reg4/reg0 を 0 にすると、以後 reg4 の bit0 が
	 * カードの有無を表す (reg5 を書かないと 0 のままになる)。
	 */
	ret = asv5211_reg_write(b, HZ2W_ASIE_ADDR, 0x05, 0xa0);
	if (ret)
		return ret;
	asv5211_ctl_in(b, 0x21, 0x0100, 0, aux, 1);
	ret = asv5211_reg_write(b, HZ2W_ASIE_ADDR, 0x04, 0x00);
	if (ret)
		return ret;
	ret = asv5211_reg_write(b, HZ2W_ASIE_ADDR, 0x00, 0x00);
	if (ret)
		return ret;
	b->ops->msleep(b->priv, 100);
	return 0;
}

void hz2w_board_close(struct asv5211_bridge *b)
{
	u8 aux[1];

	/*
	 * ベンダーの閉じる手順。周期処理だけを止めると約 20 秒で機器が USB から消えるが、
	 * この手順の後に止めると消えない (実機で 120 秒確認)。どの要求が効くかは切り分けていない。
	 * 機器が既に無い場合の失敗は無視する。
	 */
	asv5211_ctl_in(b, 0x07, 0, 0, aux, 1);
	asv5211_ctl_in(b, 0x07, 1, 0, aux, 1);
	asv5211_reg_write(b, 0x4c, 0x80, 0x00);
	asv5211_ctl_in(b, 0x21, 0x0001, 0, aux, 1);
	asv5211_reg_write(b, HZ2W_ASIE_ADDR, 0x80, 0x00);
	asv5211_reg_write(b, HZ2W_ASIE_ADDR, 0x04, 0x00);
	asv5211_reg_write(b, HZ2W_ASIE_ADDR, 0x00, 0x00);
	asv5211_ctl_in(b, 0x21, 0x0000, 0, aux, 1);
	asv5211_gpio(b, false, 0x00, 0xd4, NULL);
	asv5211_gpio(b, false, 0x08, 0x08, NULL);
}

int hz2w_keepalive_card_state(struct asv5211_bridge *b)
{
	return hz2w_keepalive_card_state_addr(b, HZ2W_ASIE_ADDR);
}

int hz2w_keepalive_card_state_addr(struct asv5211_bridge *b, u8 addr)
{
	u8 value;

	return asv5211_reg_read(b, addr, 0x04, &value);
}
