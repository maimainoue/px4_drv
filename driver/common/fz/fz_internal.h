/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * fz_internal.h - fz 共通層の内部共有
 *
 * fz_core.c、fz_bcas.c、fz_tuner.c の間で使う、公開しない部品。
 * 認証の定数は公式ドライバ由来の値で、機器の認証に必要な範囲で置く
 * (PROTOCOL.md の付録 C)。
 */
#ifndef FZ_INTERNAL_H
#define FZ_INTERNAL_H

#include "fz_core.h"

#define FZ_CTRL_TIMEOUT_MS 2000

/* Secure Auth の定数 (付録 C) */
extern const u8 fz_driver_version[32];
extern const u8 fz_magic_number[28];
extern const u8 fz_password_list[16][32];

/* ログ (dev の ops に log が無いときは何もしない) */
#define FZ_LOG(dev, level, ...)                                            \
	do {                                                               \
		if ((dev)->ops && (dev)->ops->log)                         \
			(dev)->ops->log((dev)->priv, (level), __VA_ARGS__); \
	} while (0)

/* 窓レジスタへ 64 バイトずつ書く / 読む (セキュア窓と B-CAS 窓で共用) */
int fz_window_write(struct fz_dev *dev, u32 base, const u8 *data, size_t len);
int fz_window_read(struct fz_dev *dev, u32 base, u8 *data, size_t len);

/* STATE_CHANGE (先頭 0x20) が来るまで割り込みメッセージを読む */
bool fz_wait_state_change(struct fz_dev *dev, int tries, u32 timeout_ms);

/*
 * セキュアコマンドを 1 回往復させる。resp は処理済みの 512 バイト
 * ブロック (fz_secure_decode で読める形) を返す。
 * encrypt_req は cmdId の 0x400 ビットが目安だが、応答だけ暗号化
 * されているコマンドがあるため decrypt_resp と分けて指定する。
 * セッション鍵が無いときは encrypt_req が立っていても平文で送る。
 */
int fz_secure_command(struct fz_dev *dev, u32 cmd_id, u32 param_count,
		      const void *params, size_t params_len,
		      bool encrypt_req, bool decrypt_resp,
		      u8 resp[FZ_SECURE_BLOCK_SIZE]);

/* セキュアコマンド 0x04020200 (中継チャネルの開閉系)。
 * retainSecureEP の前後に挟む公式の形で使う。失敗はログだけに残す。 */
void fz_send_0402(struct fz_dev *dev);

/* リソース解放 (0x07030400)。応答の status を返す */
int fz_release_secure(struct fz_dev *dev, u32 kind, u32 index, u32 *status);

/* チューナーへの I2C プロキシ (0xBD、wIndex は 0x1800 固定) */
int fz_i2c_write(struct fz_dev *dev, const u8 *data, size_t len);
int fz_i2c_read(struct fz_dev *dev, u8 reg, u8 *data, size_t len);

#endif /* FZ_INTERNAL_H */
