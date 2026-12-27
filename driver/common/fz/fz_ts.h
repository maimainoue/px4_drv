/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * fz_ts.h - GV-MVP/FZ 系の TS 復号
 *
 * 機器は MULTI2 を内部で解除したあと、スクランブルされていた
 * パケットのペイロードだけを Contents Key で再暗号化して送る。
 * ヘッダと同期バイトは平文。復号はパケット (188 バイト) ごとで、
 * ペイロード部分を固定 IV で AES-CBC 復号し、16 バイトに満たない
 * 端数は最終暗号ブロックの ECB 暗号化を鍵ストリームとする OFB で
 * 戻す。復号後にスクランブルビットを落とす (PROTOCOL.md の §11)。
 */
#ifndef FZ_TS_H
#define FZ_TS_H

#include "fz_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 188 バイトの TS パケットをその場で復号する。
 * スクランブルされていて復号したときは true、平文のパケットや
 * adaptation field のみのパケットはそのまま false を返す。
 */
bool fz_ts_decrypt_packet(const u8 contents_key[16], u8 pkt[188]);

#ifdef __cplusplus
}
#endif

#endif /* FZ_TS_H */
