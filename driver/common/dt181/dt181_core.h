/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * dt181_core.h - PIXELA PIX-DT181-PU0 (Cypress FX2 + FPGA) の共通層
 *
 * OS に依存しない。USB のバルク転送、時刻、乱数は struct dt181_ops のコールバックで
 * 受けるため、ホストの実装と自動試験 (模擬機材) が同じコードを使う。
 * 手順は pix-userland (GPL-2.0) の protocol.c の観察と、recpixy での実機確認
 * (2026-12-18) による。機種の資料と段階は docs/20261218_dt181_design.md を参照。
 *
 * 扱う範囲は、電源と FPGA 投入、セッション確立 (RSA-1024 + AES-CTR)、カードの
 * APDU リレー、地上波 (ISDB-T) の選局まで。BS と CS の選局は対象外で、
 * dt181_tune_satellite() は転送を送らずに -ENOTSUP を返す。TS の復号は
 * dt181_ts.h が扱う。
 *
 * 順序の制約: FPGA が未構成の状態でコマンド経路へパケットを送ると FX2 の
 * エンドポイントが詰まり、後のビットストリーム投入がタイムアウトする
 * (実機確認)。そのため dt181_command() は電源投入が完了するまで転送を送らない。
 */
#ifndef DT181_CORE_H
#define DT181_CORE_H

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/string.h>
#include <linux/errno.h>
#else
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;
typedef int64_t s64;
#endif

/* ENOKEY は Linux 固有の errno で、MSVC の <errno.h> には無い。鍵表に無い鍵 ID を
 * 指すマーカーを受けたときの戻り値 (dt181_ts.c) に使うため、無い環境では
 * Linux と同じ値で補う。 */
#ifndef ENOKEY
#define ENOKEY 126
#endif

#define DT181_USB_VENDOR 0x06b8
#define DT181_USB_PRODUCT 0x102b

/* エンドポイント (alt 0 の構成) */
#define DT181_EP_FX2_OUT 0x01 /* FX2 制御の送り */
#define DT181_EP_FX2_IN 0x81  /* FX2 制御の応答 */
#define DT181_EP_TS_IN 0x82   /* TS ストリーム */
#define DT181_EP_FPGA_OUT 0x08 /* FPGA 投入とコマンドの送り */
#define DT181_EP_FPGA_IN 0x86  /* FPGA コマンドの応答 */

/* FPGA ビットストリームの大きさ (バンドルの fpga セクション) */
#define DT181_FPGA_SIZE 699673

/* FPGA コマンドのペイロード上限と応答バッファの大きさ */
#define DT181_CMD_PAYLOAD_MAX 4000
#define DT181_CMD_PACKET_MAX 4096

#define DT181_LOG_ERR 0
#define DT181_LOG_INFO 1
#define DT181_LOG_DEBUG 2

struct dt181_ops {
	/* 戻り値は転送した長さ、または -errno */
	int (*bulk_out)(void *priv, u8 ep, const void *buf, size_t len, u32 timeout_ms);
	int (*bulk_in)(void *priv, u8 ep, void *buf, size_t len, u32 timeout_ms);
	void (*msleep)(void *priv, unsigned int ms);
	/* 単調増加の時刻 (ミリ秒)。セッションの時刻印はこの値の秒部分を使う */
	u64 (*now_ms)(void *priv);
	void (*log)(void *priv, int level, const char *fmt, ...);
	/* 戻り値は 0 または -errno */
	int (*rand)(void *priv, void *buf, size_t len);
};

struct dt181_dev {
	const struct dt181_ops *ops;
	void *priv;
	u8 fxseq; /* FX2 制御の連番 */
	u8 seq;	  /* FPGA コマンドの連番 */
	u8 key[16]; /* コマンド暗号化の鍵 (bootstrap → セッション鍵) */
	u8 tx[16];  /* 送り側 CTR の状態 (nonce と次のカウンター) */
	u8 rx[16];  /* 受け側 CTR の状態 */
	u8 token[4]; /* certify のトークン */
	bool powered; /* 電源投入と FPGA 投入が完了した */
	bool streaming;
	/* ビットストリーム投入の展開用作業領域 (入力 1024 バイト → 16 KiB) */
	u8 expand_buf[16384];
};

/* FPGA コマンドの flags */
#define DT181_CMD_FLAG_NONCE 0x40
#define DT181_CMD_FLAG_ENCRYPT 0x80
/* セッション確立後の通常のコマンド (nonce 付き暗号化) */
#define DT181_CMD_FLAGS_SESSION 0xc0

#ifdef __cplusplus
extern "C" {
#endif

void dt181_dev_init(struct dt181_dev *dev, const struct dt181_ops *ops, void *priv);

/*
 * ビットストリームのビット展開: 各バイトを LSB 側のビットから順に
 * (値, 値|2) の組へ広げ、16 倍の長さにする。out は len * 16 バイト以上。
 * 展開は入力 1 バイト単位で完結するので、チャンク境界をまたいでも結果は変わらない。
 */
void dt181_expand_chunk(u8 *out, const u8 *src, size_t len);

/*
 * 電源投入と FPGA へのビットストリーム投入。fw はバンドルの fpga セクション
 * そのもので、大きさが DT181_FPGA_SIZE でないときは転送を送らず -EINVAL。
 * 途中の転送が失敗したら powered は立たず、後続のコマンドは転送を送らない。
 */
int dt181_power(struct dt181_dev *dev, const u8 *fw, size_t len);

/* 電源を落とす。セッション鍵とトークン、CTR の状態も一括して破棄する */
int dt181_shutdown(struct dt181_dev *dev);

/*
 * FPGA コマンドを 1 回往復させ、応答ペイロードを out へ書く。
 * powered でないときは、転送を一切送らずに -ENODEV を返す (理由はファイル冒頭)。
 * 応答のステータスが 0 でないとき、連番やチェックサムが合わないときはエラー。
 */
int dt181_command(struct dt181_dev *dev, u8 op, const u8 *payload, size_t len, u8 flags,
		  u8 *out, size_t out_cap, size_t *out_len);

/*
 * セッション確立: RSA ハンドシェイク、版の確認 (op 0x90)、certify まで。
 * bootstrap はバンドルの 16 バイト、validation は 64 バイト。
 */
int dt181_session(struct dt181_dev *dev, const u8 *bootstrap, const u8 *validation);
/* セッションの維持確認。受信中は約 1 Hz で呼ぶのが公式の作法 */
int dt181_certify(struct dt181_dev *dev);

/*
 * certify の失敗後に、同じセッションで再試行してよいかを返す。
 * コマンドは毎回ナンスを持つので鍵の連鎖はずれず、応答は seq で照合されるため、
 * 遅れて届いた古い応答は -EPROTO になるだけで取り違えない。このため、転送の
 * 失敗 (-ETIMEDOUT / -EIO) と応答の不一致 (-EPROTO) は、有限の間なら再実行できる。
 * それ以外 (切断の -ENODEV など) は再試行しても回復しない。
 * since_ok_ms は最後に certify が成功してからの経過時間。実機では、無通信 50 秒では
 * カードリレーが通り、100 秒では失敗した (セッションの失効)。猶予は、通った側の
 * 50 秒より短い DT181_CERTIFY_GRACE_MS までとする。
 */
#define DT181_CERTIFY_GRACE_MS 30000u
bool dt181_certify_may_retry(int rc, u64 since_ok_ms);

/* ステータス (op 0x80)。応答 9 バイトを status へ書き、バイト 3 のカード有無を *card_present へ書く */
int dt181_status(struct dt181_dev *dev, u8 status[9], bool *card_present);
/* 版 (op 0x90) の応答ペイロード */
int dt181_version(struct dt181_dev *dev, u8 *out, size_t out_cap, size_t *out_len);
/* B-CAS カードへの APDU リレー (op 0x14)。apdu をそのまま送り、応答ペイロードをそのまま返す */
int dt181_bcas_relay(struct dt181_dev *dev, const u8 *apdu, size_t len,
		     u8 *out, size_t out_cap, size_t *out_len);
/* ECM 探索モード (op 0x20、1 バイト) */
int dt181_ecm_search_mode(struct dt181_dev *dev, u8 mode);
/* ストリーム開始 (op 0x10)。復号に使う context (32 バイト) を返す */
int dt181_start(struct dt181_dev *dev, u8 context[32]);
/* ストリーム停止 (op 0x11)。開始していないときは何もしない */
int dt181_stop(struct dt181_dev *dev);
/* TS 側の FIFO を空にする (FX2 op 5) */
int dt181_fifo_clear(struct dt181_dev *dev);

/* 復調器とチューナーの初期化列 (地上波側と衛星側の両方の表を含む固定列) */
int dt181_tuner_init(struct dt181_dev *dev);
/*
 * 地上波の選局。hz は中心周波数 (Hz)、lna は LNA の指定。ロックは最大約 3 秒待つ。
 * timeout_ms が 0 でないときは、呼び出し側の期限としてロック待ちをその時間で
 * 打ち切る (前段の初期化列は途中で放棄せず、期限の判定はロック待ちで行う)。
 * 0 は期限なしで、内部の回数上限だけが歯止めになる。
 */
int dt181_tune_terrestrial(struct dt181_dev *dev, u32 hz, bool lna, u32 timeout_ms);
/* UHF のチャンネル番号 (13..62) から中心周波数 (Hz)。範囲外は 0 */
u32 dt181_uhf_freq_hz(int channel);
/*
 * BS と CS の選局は対象外 (検証機にアンテナが無く、確認できた条件だけを実装する)。
 * 転送を送らず -ENOTSUP を返す。
 */
int dt181_tune_satellite(struct dt181_dev *dev, u32 hz, bool lna);

#ifdef __cplusplus
}
#endif

#endif /* DT181_CORE_H */
