/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * dt181_ts.h - PIX-DT181-PU0 の TS ストリームの復号
 *
 * ストリームは 188 バイトの TS パケット列だが、その中に機器からのマーカー
 * パケットが混ざる。マーカーパケットは鍵テーブルの配布 (フラグメント) と、
 * 使用する鍵の切替 (鍵 ID と IV の提示) の 2 役で、本体のパケットは
 * スクランブルビット (sc == 1) が立つものが AES-CTR で暗号化されている。
 * 鍵テーブルは、開始時の context から作った encrypted_kk をテーブル側の鍵で
 * 復号して取り出す kk で、さらに復号される。機器は古い ID を捨てる前に新しい
 * テーブルを配るので、直前のテーブルは「前のテーブル」として残して引く。
 *
 * 手順は recpixy の ts.go (実機確認 2026-12-18) と pix-userland の
 * transport.c の観察による。失敗 (形式不正、未知の鍵 ID) を検出したら状態を
 * 一括して無効にし、以後の dt181_ts_feed() はエラーを返し続ける。
 */
#ifndef DT181_TS_H
#define DT181_TS_H

#include "dt181_core.h"
#include "dt181_crypto.h"

#define DT181_TS_PACKET_SIZE 188
#define DT181_TS_KEY_LIMIT 256
#define DT181_TS_FRAGMENT_LIMIT 64
/* Feed が 1 回に処理する塊の上限 (確認済み実装と同じ 32 KiB) */
#define DT181_TS_CHUNK_MAX 32768
/* 内部バッファ: 1 チャンク + 再同期で残りうる端数 (564 バイト未満) */
#define DT181_TS_BUF_SIZE (DT181_TS_CHUNK_MAX + 564)

/* 数え (確認済み実装の TSStats に対応) */
struct dt181_ts_stats {
	u64 input;		  /* 受けたパケット数 (マーカーを含む) */
	u64 markers;		  /* マーカーパケット数 */
	u64 iv_updates;		  /* 鍵切替の回数 */
	u64 output;		  /* 出したパケット数 */
	u64 resync;		  /* 同期取り直しで読み飛ばしたバイト数 */
	u64 waiting;		  /* 鍵が無くて捨てたパケット数 */
	u64 key_tables;		  /* 受け取った鍵テーブルの数 */
	u64 previous_key_uses;	  /* 前の鍵テーブルで復号した回数 */
};

/* 復号済みパケットの受け口。戻り値は 0 または -errno */
typedef int (*dt181_ts_sink_fn)(void *priv, const u8 *data, size_t len);

struct dt181_tsdec {
	struct dt181_ts_stats stats;
	dt181_ts_sink_fn sink;
	void *sink_priv;

	u8 encrypted_kk[16];
	u8 key_ids[DT181_TS_KEY_LIMIT][16];
	u8 keys[DT181_TS_KEY_LIMIT][16];
	int key_count;
	u8 prev_key_ids[DT181_TS_KEY_LIMIT][16];
	u8 prev_keys[DT181_TS_KEY_LIMIT][16];
	int prev_key_count;
	u8 table[DT181_TS_FRAGMENT_LIMIT * 158];
	int fragment;
	int next_fragment;
	u8 buffer[DT181_TS_BUF_SIZE];
	size_t buffer_len;
	bool active;
	bool failed;
	int failed_err;
	struct dt181_ctr ctr;
};

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Start で得た context (32 バイト) から復号器を作る。
 * context の前半を、後半を鍵に暗号化したものが encrypted_kk で、
 * 鍵テーブルの復号に使う。context が 32 バイトでないとき -EINVAL。
 * sink は復号済みのパケット列 (188 バイト単位) を受け取る。
 */
int dt181_ts_init(struct dt181_tsdec *dec, const u8 *context, size_t context_len,
		  dt181_ts_sink_fn sink, void *sink_priv);

/*
 * USB から届いた塊を渡す。内部で 32768 バイト以下に区切って処理する。
 * 形式不正や未知の鍵 ID では負のエラーを返し、復号器は失敗状態になる
 * (以後は同じエラーを返す)。
 */
int dt181_ts_feed(struct dt181_tsdec *dec, const u8 *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* DT181_TS_H */
