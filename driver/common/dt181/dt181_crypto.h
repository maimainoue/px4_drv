/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * dt181_crypto.h - PIX-DT181-PU0 のセッションと TS 復号が使う暗号部品
 *
 * AES-128 の 1 ブロック処理は driver/common/dth11/dth11_crypto.h を再利用する
 * (ut100b が hz2w/asv5211 を再利用するのと同じ、ディレクトリをまたぐ再利用)。
 * ここに置くのは、DT181 固有の回し方をする部品だけである。
 *
 * - AES-CTR: pix-userland の aes_ctr と同じ意味。カウンターは末尾 counter_bytes
 *   バイトだけをビッグエンディアンで +1 し (コマンド経路は 8、TS と鍵テーブルは 16)、
 *   鍵ストリームの途中位置と次のカウンター値を呼び出しをまたいで保持する。
 *   dth11_ctr はカウンター全体を進めるため、そのままでは使えない。
 * - RSA-1024: パディングなしの生の冪乗 (m^e mod n、ビッグエンディアン 128 バイト) と、
 *   セッション確立用の鍵生成 (e = 65537)。リポジトリに多倍長演算が無いため、
 *   1024 ビット固定の最小実装をここに置く。性能より短さを優先し、
 *   サイドチャネル耐性は扱わない (dth11_crypto.h と同じ割り切りで、鍵は機器との
 *   通信と同じ処理系の中にしか現れない)。
 *
 * 手順は recpixy (実機確認 2026-12-18) と pix-userland の crypto.c の観察による。
 * 機種の資料は docs/20261218_dt181_design.md を参照。
 */
#ifndef DT181_CRYPTO_H
#define DT181_CRYPTO_H

#include "dth11_crypto.h"

#define DT181_AES_BLOCK 16
#define DT181_RSA_BYTES 128
#define DT181_RSA_EXPONENT 65537

/* 乱数の供給元。戻り値は 0 または -errno */
typedef int (*dt181_rand_fn)(void *priv, void *buf, size_t len);

struct dt181_ctr {
	struct dth11_aes aes;
	/* 次に暗号化するカウンター値 */
	u8 iv[16];
	/* 今の鍵ストリームブロック */
	u8 stream[16];
	/* stream の消費位置 (16 = 未生成) */
	u32 used;
	/* +1 する末尾のバイト数 (1..16) */
	u32 counter_bytes;
};

#ifdef __cplusplus
extern "C" {
#endif

/* AES-128 の 1 ブロック (dth11_crypto の薄い包み。鍵を毎回受ける形) */
void dt181_aes_encrypt_block(const u8 key[16], const u8 in[16], u8 out[16]);
void dt181_aes_decrypt_block(const u8 key[16], const u8 in[16], u8 out[16]);

/* CTR の開始。iv は最初のカウンター値。counter_bytes が 1..16 でないとき -EINVAL */
int dt181_ctr_init(struct dt181_ctr *c, const u8 key[16], const u8 iv[16], u32 counter_bytes);
/* buf を鍵ストリームと XOR する。前回の続きから使う (分割して呼んでも切れ目なく続く) */
void dt181_ctr_apply(struct dt181_ctr *c, u8 *buf, size_t len);
/* 次のブロックに使うカウンター値を out へ書く (コマンド層が tx/rx の状態として保持する) */
void dt181_ctr_counter(const struct dt181_ctr *c, u8 out[16]);

/*
 * 生 RSA: out = in^exponent mod modulus (各 128 バイト、ビッグエンディアン)。
 * 受け付け条件は確認済み実装と同じ: modulus が奇数で最上位ビットが立つ
 * (1024 ビット) こと、in < modulus であること。満たさないとき -EINVAL。
 */
int dt181_rsa_apply(u8 out[DT181_RSA_BYTES], const u8 in[DT181_RSA_BYTES],
		    const u8 exponent[DT181_RSA_BYTES], const u8 modulus[DT181_RSA_BYTES]);

/*
 * セッション用の RSA-1024 鍵生成。modulus と秘密指数 d を 128 バイトの
 * ビッグエンディアンで返す (公開指数は DT181_RSA_EXPONENT 固定)。
 * 素数は 512 ビットで最上位 2 ビットと最下位ビットを立て、65537 で割って
 * 1 余る候補 (p ≡ 1 mod 65537 で e と φ が互いに素でなくなる) を捨てる。
 * 素数判定は rand で引いた底の Miller-Rabin。p == q や逆元の失敗では作り直す。
 */
int dt181_rsa_generate(dt181_rand_fn rand_fn, void *rand_priv,
		       u8 modulus[DT181_RSA_BYTES], u8 priv[DT181_RSA_BYTES]);

#ifdef __cplusplus
}
#endif

#endif /* DT181_CRYPTO_H */
