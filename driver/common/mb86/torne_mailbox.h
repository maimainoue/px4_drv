/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MB86_TORNE_MAILBOX_H
#define MB86_TORNE_MAILBOX_H

#include "mb86_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * torneの郵便受け方式の操作 (recmb86 の torne ターゲットの Exchange 翻訳が正)。
 *
 * 郵便受け (本体の領域内、すべて 32 ビット big-endian):
 *   +0x00 操作、+0x04 引数0、+0x08 引数1、+0x0C 引数2、
 *   +0x10 リング先頭、+0x14 リング終わり (導入のときに置く)
 *   +0x20 結果 (起動前にホストが 0xFFFFFFFF を入れ、本体が書き換える)、
 *   +0x24 応答1、+0x28 応答2、+0x40〜 読み出した語 (最大 12 語)
 * 起動は 0xE11FC へのマーカ付き書き込み (wValue 0x0E7D、データ 4 バイトは使われない)。
 * 本体は処理を終えてから、その要求へ応答する。
 * 書き込みは 1 回 4 バイトまで (共通層の mb86_write の区切りで足りる)。
 */

#define MB86_TORNE_OP_PUMP 0x11u
#define MB86_TORNE_OP_READ 0x13u
#define MB86_TORNE_OP_WRITE 0x14u
#define MB86_TORNE_READ_MAX_WORDS 12u

/* 郵便受けへ引数を置いて起動し、結果と応答を読む。words は READ の読み出し語の受け先 (word_count 語)。 */
int mb86_torne_run_op(struct mb86_bridge *b, u32 op, u32 arg0, u32 arg1, u32 arg2,
		   u32 *result, u32 *resp1, u32 *resp2, u32 *words, unsigned int word_count);
/* PING の代替: READ でチップ窓の先頭の語を読み、'MB8A' と一致すれば本体が動いている。 */
int mb86_torne_ping(struct mb86_bridge *b);
/* READ (操作 0x13)。cpu_address は窓アドレスではなく CPU アドレスで渡す。 */
int mb86_torne_read_words(struct mb86_bridge *b, u32 cpu_address, u32 *words, unsigned int count);
int mb86_torne_read_word(struct mb86_bridge *b, u32 cpu_address, u32 *value);
/* WRITE (操作 0x14)。読み戻した値が value と違う場合は -EIO。 */
int mb86_torne_write_word(struct mb86_bridge *b, u32 cpu_address, u32 value);
/*
 * PUMP (操作 0x11)。mb86_pump と同じ契約: 先に bulk IN の受信を始めておくこと。
 * *sent には送出数、*next_pos には次の読み出し位置 (CPU アドレス) を返す。
 */
int mb86_torne_pump(struct mb86_bridge *b, u32 units, u32 wait_limit, u32 ring_pos_cpu, u32 *sent, u32 *next_pos);

#ifdef __cplusplus
}
#endif

#endif /* MB86_TORNE_MAILBOX_H */
