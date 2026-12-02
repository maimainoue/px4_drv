/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ASV5211_INTERNAL_H
#define ASV5211_INTERNAL_H

#include "asv5211.h"

/* ブリッジの要求。共通層 (asv5211、hz2w、ut100b) だけが使い、ホストと Linux のデバイスへは公開しない。 */
int asv5211_ctl_in(struct asv5211_bridge *b, u8 request, u16 value, u16 index, void *buf, u16 len);
int asv5211_gpio(struct asv5211_bridge *b, bool extended, u8 value, u8 mask, u8 *readback);
int asv5211_reg_write(struct asv5211_bridge *b, u8 addr, u8 reg, u8 value);
int asv5211_reg_read(struct asv5211_bridge *b, u8 addr, u8 reg, u8 *value);

/*
 * 生の I2C。target は論理ターゲット (HZ2W と UT100B は 0xf0)。書き込みの先頭バイトが I2C の 8 ビットアドレスになる。
 * 書くバイトを 3 バイトずつ要求 0x0d で溜めてから、要求 0x0e で送る。nostop が真なら、送った後に stop を付けない
 * (続けて asv5211_i2c_raw_read で読む)。len は 1〜ASV5211_I2C_WRITE_MAX。
 */
#define ASV5211_I2C_WRITE_MAX 32
#define ASV5211_I2C_READ_MAX 32
int asv5211_i2c_write(struct asv5211_bridge *b, u8 target, const u8 *data, u8 len, bool nostop);
/* 要求 0x19。先頭の状態が 1 でなければ -EIO。len は 1〜ASV5211_I2C_READ_MAX。 */
int asv5211_i2c_raw_read(struct asv5211_bridge *b, u8 target, u8 *data, u8 len);

/*
 * ASIE5606 のレジスタへのガード付きの 1 バイトの書き込み (要求 0x1a の nonce の取得と、要求 0x1c)。
 * 平文の書き込みでは設定されないレジスタ (0x10-0x1f の TS の暗号の設定、カードのブロックの書き込み) に使う。
 * 1 回ごとに nonce を取り直す。マスク用の乱数 r は 0xcd に固定する (r を変えても、機器は同じ復号で受け付ける。
 * rechz2w の実機の確認は、1 バイトの書き込みで r = 0xcd のまま)。
 */
int asv5211_guarded_write(struct asv5211_bridge *b, u8 addr, u8 reg, u8 value);

#endif
