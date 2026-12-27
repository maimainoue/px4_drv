/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * fz_core.h - I-O DATA GV-MVP/FZ 系 (Fujitsu MB86H57A + Sony MJ111) の共通層
 *
 * OS に依存しない。USB の制御転送、バルク転送、割り込み読み、時刻待ちは
 * struct fz_ops のコールバックで受けるため、ホストの実装と自動試験
 * (模擬 I/O) が同じコードを使う。
 * 手順はプロトコルメモ (PROTOCOL.md) の観察と、recgvmvpfz での実機確認
 * (2026-12-12 から 2026-12-17) による。設計は docs/20261224_fz_design.md。
 *
 * 扱う範囲は、起動 (idle ファームウェア投入)、Secure Auth、B-CAS の APDU
 * 中継と Contents Key の取得、選局、TRC 投入、ストリームの開始と停止、
 * セッション維持の周期セキュアコマンド対、終了処理まで。TS の復号は
 * fz_ts.h が扱う。
 *
 * セッションの一回性: 終了処理で解放まで済んだ IDLE 状態からは、同じ
 * 電源サイクルの中で再認証できない (CER_START が status 1 で失敗する)。
 * 再武装のコマンドは存在しないため、再認証の失敗を繰り返さず、抜き挿しが
 * 必要な状態として呼び出し側へ返す。USB バスリセットは健全な状態からでも
 * STATE を 0xffff へ落とすため、回復手段として使わない。
 */
#ifndef FZ_CORE_H
#define FZ_CORE_H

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

#define FZ_USB_VENDOR 0x04bb

/* エンドポイント (4 機種共通の記述子。ホストは記述子から割り当て直してよい) */
#define FZ_EP_FW_OUT 0x02  /* ファームウェア投入 */
#define FZ_EP_TS_IN 0x81   /* TS 受信 */
#define FZ_EP_INT_IN 0x83  /* ACK / 通知 */

/* ベンダリクエスト */
#define FZ_REQ_REG 0xbc  /* レジスタ読み書き */
#define FZ_REQ_API 0xb8  /* API コマンド (6 バイト固定) */
#define FZ_REQ_I2C 0xbd  /* チューナーへの I2C プロキシ */

/* 主要レジスタ */
#define FZ_REG_WINDOW 0x80000    /* 先頭 8 バイトに ASCII "MB8AC018" */
#define FZ_REG_STATE 0x82008     /* 機器の状態 (16 ビット BE) */
#define FZ_REG_SECURE 0x83000    /* セキュアコマンド窓 (512 バイト) */
#define FZ_REG_PID_FILTER 0x81000
#define FZ_REG_BCAS_CMD 0x8219c
#define FZ_REG_BCAS_STATE 0x822ac
#define FZ_REG_BCAS_RESP 0x822ae
#define FZ_REG_BOOT_TRIG 0x90070
#define FZ_REG_IRQ_STATUS 0x90074
#define FZ_REG_IRQ_ENABLE 0x90078
#define FZ_REG_STAT_901B0 0x901b0
#define FZ_REG_IRQ2_ENABLE 0x901b4

/* STATE の値 */
#define FZ_STATE_RESIDENT 0x0000 /* 常駐ファームのみ (idle 未投入) */
#define FZ_STATE_SECURE 0x0010   /* idle 起動済み、認証待ち */
#define FZ_STATE_IDLE 0x0011     /* 認証済み */
#define FZ_STATE_TRC 0x0001      /* TRC 動作中、受信可能 */
#define FZ_STATE_TRC_IRQ 0x0002  /* TRC 動作中 (IRQ 書き戻しクリア後の安定値) */
#define FZ_STATE_STOPPED 0x0004  /* 停止の 1 段目が済んだ状態 */
#define FZ_STATE_ERROR 0xffff    /* 異常。回復は電源断だけ */

#define FZ_SECURE_BLOCK_SIZE 512
#define FZ_FW_MAGIC "MB8AC018"

/* ENOKEY は Linux 固有の errno で、MSVC の <errno.h> には無いため、
 * 無い環境では Linux と同じ値で補う。 */
#ifndef ENOKEY
#define ENOKEY 126
#endif

/*
 * B-CAS 中継の大きさの上限。送信は、コマンド窓へ組み立てる 0x88 ワード
 * (272 バイト) から先頭 4 バイト (FF 00 FF 00) を除いた分まで、応答は
 * 応答窓から読む 512 バイトが上限。
 * カード提供側 (ホストの T=1 終端) のバッファもこの値に合わせる。
 */
#define FZ_BCAS_APDU_MAX 268
#define FZ_BCAS_RESPONSE_MAX 512

#define FZ_LOG_ERR 0
#define FZ_LOG_INFO 1
#define FZ_LOG_DEBUG 2

struct fz_ops {
	/* 戻り値は転送した長さ、または -errno */
	int (*control_in)(void *priv, u8 request_type, u8 request, u16 value, u16 index,
			  void *buf, size_t len, u32 timeout_ms);
	int (*control_out)(void *priv, u8 request_type, u8 request, u16 value, u16 index,
			   const void *buf, size_t len, u32 timeout_ms);
	int (*bulk_out)(void *priv, u8 ep, const void *buf, size_t len, u32 timeout_ms);
	int (*interrupt_in)(void *priv, u8 ep, void *buf, size_t len, u32 timeout_ms);
	/* 戻り値は 0 または -errno */
	int (*clear_halt)(void *priv, u8 ep);
	void (*msleep)(void *priv, unsigned int ms);
	void (*log)(void *priv, int level, const char *fmt, ...);
};

struct fz_dev {
	const struct fz_ops *ops;
	void *priv;
	u8 ep_out;  /* ファームウェア投入 */
	u8 ep_ts;   /* TS 受信 */
	u8 ep_int;  /* ACK / 通知 */
	u8 seq;     /* API コマンドの連番 (0..0x3e を循環) */
	bool has_session_key;
	u8 session_key[16];
	bool has_contents_key;
	u8 contents_key[16];
	/* 周期セキュアコマンド対のカウンタ。認証成功直後に 1、対の成功ごとに +1 */
	u32 pair_counter;
};

struct fz_card_info {
	u8 system_key[32];
	u8 cbc_init[8];
	u64 card_id;
};

#ifdef __cplusplus
extern "C" {
#endif

void fz_dev_init(struct fz_dev *dev, const struct fz_ops *ops, void *priv,
		 u8 ep_out, u8 ep_ts, u8 ep_int);

/* レジスタ読み書き (0xBC)。wValue と wIndex への分割は PROTOCOL.md の §3 */
int fz_reg_read(struct fz_dev *dev, u32 reg, void *buf, size_t len);
int fz_reg_write(struct fz_dev *dev, u32 reg, const void *buf, size_t len);
/* STATE (0x82008) を 16 ビットで読む */
int fz_read_state(struct fz_dev *dev, u16 *state);
/* 窓 (0x80000) の先頭 8 バイト。正常な機器では "MB8AC018" */
int fz_chip_window(struct fz_dev *dev, u8 out[8]);
/* IRQ_STATUS (0x90074) を 16 ビットで読む */
int fz_read_irq_status(struct fz_dev *dev, u16 *irq);

/* API コマンド (0xB8)。連番は dev が進める */
int fz_api_cmd(struct fz_dev *dev, u8 cmd, u8 a, u8 b, u8 c);
/*
 * EP (割り込み) のメッセージを 1 つ読む。戻り値は長さ、または -ETIMEDOUT。
 * 先頭バイトが 0x20 のものが STATE_CHANGE、他はコマンドへの ACK。
 */
int fz_get_ack(struct fz_dev *dev, u32 timeout_ms, u8 *buf, size_t cap);

/*
 * 起動: STATE が 0x0000 のときだけ idle ファームウェアを投入し、
 * Secure 状態 (0x0010) へ進める。戻り値は転送後の STATE を *state へ返す。
 * すでに投入済みのときは何もしない。
 */
int fz_boot(struct fz_dev *dev, const u8 *idle_fw, size_t len, u16 *state);
/* IDLE コマンドを送り、STATE が 0x0011 になるのを待つ */
int fz_go_idle(struct fz_dev *dev, u16 *state);
/* TRC 状態から 2 段階停止で IDLE へ戻す (チャンネル変更と残存状態の再利用) */
int fz_return_to_idle(struct fz_dev *dev, u16 *state);

/*
 * Secure Auth: 割り込み一括設定、CER_START、鍵導出、CER_RES_SEND。
 * STATE が 0x0010 の機器に対して呼ぶ。成功するとセッション鍵を持ち、
 * 周期対のカウンタは 1 になる。解放済み IDLE など、機器が認証を拒む
 * 状態では CER_START の status がそのまま失敗として返る。
 */
int fz_authenticate(struct fz_dev *dev);
/* secure_version からパスワード番号を出す (SHA1 の最終バイト & 0x0f) */
int fz_password_index(u8 secure_version);
/*
 * CER_START 応答 (復号済みの decoded 256 バイト) とパスワードから、
 * チャレンジ応答 (20 バイト) とセッション鍵 (16 バイト) を導出する。
 */
void fz_derive_session_key(const u8 decoded[256], const u8 password[32],
			   u8 challenge_hash[20], u8 key[16]);

/* セキュアコマンドの 512 バイトブロックを組む (送信前の平文の形) */
void fz_secure_build_block(u8 block[FZ_SECURE_BLOCK_SIZE], u32 cmd_id,
			   u32 param_count, const void *params, size_t params_len);
/*
 * 窓から読んだ応答ブロックへ、送信と逆の変換を適用する。
 * key が NULL でないときは [12:508) の暗号化領域も復号する
 * (cmdId 0x02010200 の応答のように、平文で送っても応答だけ
 * 暗号化されているコマンドがあるため、呼び出し側が決める)。
 */
void fz_secure_process_response(u8 block[FZ_SECURE_BLOCK_SIZE], const u8 key[16]);
/* 処理済みブロックから status と paramCount、decoded (先頭 4 バイトが
 * status、続いて paramCount 個の 32 ビット値が little-endian で並ぶ) を読む */
void fz_secure_decode(const u8 block[FZ_SECURE_BLOCK_SIZE], u8 decoded[256],
		      u32 *status, u32 *param_count);

/*
 * 周期セキュアコマンド対を 1 組送る。cmd1 の応答から導出した
 * パラメータで cmd2 を送り、両方 status 0 のときだけカウンタを進める。
 * 戻り値は転送の成否で、status1 / status2 に各応答の status を返す。
 */
int fz_periodic_pair(struct fz_dev *dev, u32 *status1, u32 *status2);
/* cmd1 の応答 (処理済みブロック) とカウンタから cmd2 のパラメータ (20 バイト) を導出する */
void fz_pair_params(const u8 processed_resp[FZ_SECURE_BLOCK_SIZE], u32 counter, u8 out[20]);

/*
 * 定常ポーリングの 1 サイクル: 溜まっている割り込みメッセージを受け、
 * IRQ と状態レジスタ群を読み、読んだ IRQ ビットをそのまま書き戻して
 * クリアする。書き戻しを続けないと受信中の STATE が 0x0002 へ進まず、
 * 後の停止遷移が始まらない (PROTOCOL.md の §11)。
 */
int fz_poll_status(struct fz_dev *dev, u16 *irq, u32 *counter);

/* TRC ファームウェアの投入 (選局のたび)。戻り値は投入後の STATE */
int fz_load_trc(struct fz_dev *dev, const u8 *fw, size_t len, u16 *state);
/*
 * ストリーム開始。順序は EP TS の ClearHalt、START、ACK、100 ミリ秒
 * 待ちの順で固定 (PROTOCOL.md の §11)。崩すとエラーにならず
 * 0 バイトのまま止まることがある。
 */
int fz_start_stream(struct fz_dev *dev);
/* ストリーム停止コマンド (0x05 のサブ 0x00) と ACK 受け */
void fz_stop_stream(struct fz_dev *dev);
/*
 * チャンネル変更の前の停止対: TRC 状態 (0x0001 / 0x0002、または停止の
 * 1 段目が済んだ 0x0004) から 0x05/0x04 → 遷移待ち → 0x05/0x01 で
 * ストリーム機構を静定させ、TRC 状態へ戻す。TRC ファームウェアは
 * 投入したままにし、IDLE コマンドと解放は送らない。公式のチャンネル
 * 変更はこの対の後に選局と START を続ける (PROTOCOL.md §7)。
 * 戻り値は対の後の STATE。TRC 状態へ戻ったときだけ 0 を返す。
 *
 * 前提として、呼び出し側は EP TS の読み出しを回したまま呼ぶこと。
 * 読み出しを止めた後ではサブ 0x04 への STATE_CHANGE が来ず、遷移が
 * 始まらない (PROTOCOL.md §13)。ホストは受信の停止時に、読み出しを
 * 止める前へこの対を済ませ、再選局では対を送り直さない。
 */
int fz_stop_pair(struct fz_dev *dev, u16 *state);
/* START 直後の PID フィルタ登録 (ch27 の登録列、PROTOCOL.md の §11) */
int fz_register_pid_filter(struct fz_dev *dev);

/*
 * 終了処理: 解放 (3, 2)、停止サブ 0x04、停止サブ 0x01、IDLE コマンド、
 * 解放 (3, 1) と (9, 0) の列。前提として、呼び出し側は TS の受信を
 * 回したまま呼ぶこと。受信を止めてから停止コマンドを送ると機器側の
 * 遷移が始まらない (実機確認)。失敗はログだけに残し、戻り値はない。
 * (3, 2) と (9, 0) の解放は、レジスタ経由 B-CAS の実装では機器側に
 * 対象が無いため status が 0 以外になるのが正常で、遷移の邪魔はしない。
 * 終了後はセッション鍵とカウンタ、Contents Key を一括して破棄する。
 */
void fz_shutdown(struct fz_dev *dev);

/* ---- B-CAS (fz_bcas.c) ---- */

/* BCAS_STATE (0x822ac) の状態ニブルと応答長を読む */
int fz_bcas_state(struct fz_dev *dev, u8 *nibble, u32 *length);
/*
 * APDU をセッション鍵で暗号化してカードへ送る。
 * 認証が済んでいないときは -ENOKEY。
 */
int fz_bcas_send(struct fz_dev *dev, const u8 *apdu, size_t len);
/* カード応答を受けて復号する。先頭の FF 00 FF 00 は取り除く */
int fz_bcas_recv(struct fz_dev *dev, u8 *out, size_t cap, size_t *out_len);
/*
 * APDU を 1 往復させる (送信、ACK 受け、応答の受信と復号)。
 * 応答はデータ + SW1SW2 の形で返る。カード提供 (CardServer) の中継は
 * この関数を使う。長さの上限は FZ_BCAS_APDU_MAX / FZ_BCAS_RESPONSE_MAX。
 */
int fz_bcas_relay(struct fz_dev *dev, const u8 *apdu, size_t len,
		  u8 *resp, size_t cap, size_t *resp_len);
/*
 * リーダの初期化だけを行う: リセットと初期化、応答用意の確認、
 * INT (90 30) と IDI (90 32) の中継まで。Contents Key は取得しない。
 * fz_bcas_init の前半で、カード情報は info へ返す (NULL でもよい)。
 */
int fz_bcas_init_reader(struct fz_dev *dev, struct fz_card_info *info);
/*
 * B-CAS 初期化: リーダの初期化 (fz_bcas_init_reader) に加え、
 * retainSecureEP の前後に 0x04020200 を挟む公式の形で Contents Key を
 * 取得する。受信の入口で、raw の経路でも retain がデータ経路の
 * セッション確立として要るため、ホストは両モードでこちらを使う。
 */
int fz_bcas_init(struct fz_dev *dev, struct fz_card_info *info);
/* retainSecureEP で Contents Key を取得し、dev に持たせる */
int fz_retain_secure_ep(struct fz_dev *dev);

/* ---- チューナー (fz_tuner.c) ---- */

/* GPIO 初期化 (選局前に 1 回) */
int fz_set_gpio(struct fz_dev *dev);
/* MJ111 の初期化。復調レジスタ 0x03 の照合値を *reg03 へ返す (正常時は 0x80) */
int fz_tuner_init(struct fz_dev *dev, u8 *reg03);
/* 物理チャンネルから周波数 (kHz) と PLL 分周を出す */
void fz_pll_divider(int channel, u32 *freq_khz, u32 *divider);
/* 信号強度を 0..100 で読む */
int fz_signal_strength(struct fz_dev *dev, int *strength);
/* 地上波の選局。ロックの成否と信号強度を返す */
int fz_tune(struct fz_dev *dev, int channel, bool *locked, int *strength);

#ifdef __cplusplus
}
#endif

#endif /* FZ_CORE_H */
