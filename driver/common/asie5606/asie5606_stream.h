/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * asie5606_stream.h - TS の暗号 (ASIE5606 が USB 転送でかける DES) の解除と、188 バイトへの区切り
 *
 * QRS-UT100B と GV-MVP/HZ2W が共有する (どちらも ASICEN ASV5211 + ASIE5606)。放送の暗号 (ARIB STD-B25、MULTI2) とは別のもので、
 * 外したあとの TS は、放送のスクランブルがかかったまま。ASIE5606 のレジスタ 0x10..0x1f を全部 0 にした状態の鍵を持つ。
 * 手順と値の由来は asie5606_stream.c を参照 (waya0125/recfriio、MIT。区切りの合わせ方は recfriio の Hdp::getStream、2 条項 BSD)。
 *
 * 型 (u8 など) の定義は hz2w_core.h から借りる。ASV5211 のブリッジの層を機種名のない場所へ移す時に、この依存も移す。
 */
#ifndef ASIE5606_STREAM_H
#define ASIE5606_STREAM_H

#include "hz2w_core.h"

#define ASIE5606_TS_PACKET_SIZE 188

#ifdef __cplusplus
extern "C" {
#endif

/*
 * DES の鍵と表。機器ごとに持ち (約 40 KB)、asie5606_cipher_init() で 1 度だけ作る。
 * 作った後は読み出しだけなので、複数のスレッドから同時に復号できる。
 */
struct asie5606_cipher {
	u64 ip[8][256];		/* 初期転置 */
	u64 fp[8][256];		/* 最終転置 */
	u64 e[4][256];		/* 拡張転置 */
	u32 sp[8][64];		/* S ボックスと P 転置 */
	u64 k_head[16];		/* 先頭の 128 バイトの鍵 (復号の順) */
	u64 k_tail[16];		/* 残りの 56 バイトの鍵 */
};

void asie5606_cipher_init(struct asie5606_cipher *cipher);

/* 188 バイトのパケット src の DES を外して dst に書く (dst と src は同じでもよい)。放送のスクランブルはそのまま残る。 */
void asie5606_cipher_decrypt_packet(const struct asie5606_cipher *cipher, u8 *dst, const u8 *src);

/* USB から届いたバイト列を 188 バイトのパケットに区切り、DES を外す。 */
struct asie5606_aligner {
	struct asie5606_cipher cipher;
	size_t stale;			/* まだ捨てるバイト数 */
	size_t rest_len;
	/*
	 * 区切りに満たない残り。同期の確認 (先頭と、188、376 バイト後の 3 か所が 0x47) に必要なバイトが、まだ届いていない
	 * 候補も、確認できるまでここへ持つため、2 パケット分 (376 バイト) まで持つ。
	 */
	u8 rest[ASIE5606_TS_PACKET_SIZE * 2];
	bool synced;			/* 区切りを確認済み (次の先頭が 0x47 であれば、そのまま出力する) */
	u64 resyncs;			/* 区切りを探し直した回数 */
	u64 skipped;			/* 読み飛ばしたバイト数 */
};

/*
 * 最初の stale_bytes バイトを捨てる状態にする (DES の表も作るため、使う前に 1 度呼ぶ)。
 * 機器の中に残った前回の受信の終わりが、先に出てくる長さは、機種ごとに違うため、呼び出し側が決める。
 */
void asie5606_aligner_init(struct asie5606_aligner *a, size_t stale_bytes);

/*
 * in (n バイト) を受け取り、DES を外した 188 バイト単位の TS を out へ書く。戻り値は書いたバイト数。
 * out の容量は asie5606_aligner_out_capacity(a, n) 以上にする。半端な残りは次の呼び出しまで持つ。
 */
size_t asie5606_aligner_feed(struct asie5606_aligner *a, const u8 *in, size_t n, u8 *out);
size_t asie5606_aligner_out_capacity(const struct asie5606_aligner *a, size_t n);

#ifdef __cplusplus
}
#endif

/*
 * recfriio の 2 条項 BSD (Copyright (c) 2008 FUKAUMI Naoki):
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that
 * the following conditions are met:
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the
 *    following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 *    following disclaimer in the documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO
 * EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
 * IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#endif
