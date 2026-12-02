/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ASV5211_INTERNAL_H
#define ASV5211_INTERNAL_H

#include "asv5211.h"

/* ブリッジの要求。共通層 (asv5211、hz2w、ut100b) だけが使い、ホストと Linux のデバイスへは公開しない。 */
int asv5211_ctl_in(struct asv5211_bridge *b, u8 request, u16 value, u16 index, void *buf, u16 len);
int asv5211_gpio(struct asv5211_bridge *b, bool extended, u8 value, u8 mask, u8 *readback);
int asv5211_reg_write(struct asv5211_bridge *b, u8 addr, u8 reg, u8 value);
int asv5211_reg_read(struct asv5211_bridge *b, u8 addr, u8 reg, u8 *value);

#endif
