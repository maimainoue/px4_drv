/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * em2874.h - Empia EM2874 (慶安 KTV-FSUSB2N / KTV-FSPCIE、USB 0511:0029) のブリッジ共通層
 *
 * OS に依存しない。USB の制御転送と時刻は struct em2874_ops のコールバックで受けるため、
 * Linux のカーネル、WinUSB、macOS (libusb) のホストと自動試験 (模擬機材) が同じコードを使う。
 *
 * 要求の形と手順は、実機の観測 (usbmon の記録と、制御転送だけで往復する自作の試験ツール) による。
 * 他の実装 (recfsusb2n、Linux の em28xx) は、通信手順の資料として読んだだけで、コードは取り込んでいない。
 * 観測の記録と、確認できた範囲は docs/20261206_fsusb2n_receiver_design.md を参照。
 *
 * この層が扱うのは、レジスター、I2C、観測した順序の初期化と終了、TS の開始と停止のレジスター、
 * 内蔵カードのブロックの送受信だけで、復調器 (MB86A20S)、チューナー (TDA18211HD/C2)、TS の
 * Bulk IN 受信と SET_INTERFACE は扱わない (SET_INTERFACE は、OS が持つ代替設定の記録と食い違わないよう、
 * 呼び出し側が OS の API で行う)。T=1 の状態機械は、全機種共通の host/core/smart_card.cpp が担当し、
 * この層は、NAD から EDC までのブロックを、解釈せずに受け渡す。
 *
 * レジスター 0x80 (GPIO) は、チューナー、復調器、カードの電源やリセットに当たると推定しているが、
 * ビットごとの意味は確認していない。受信中にビット 0 だけを反転させると、機器が応答しなくなった。
 * このため、0x80 を書くのは、観測した遷移 (ff、fe、3e、7e、停止時の fe、ff) の列を行う関数に限り、
 * 任意の値を書く API は持たない。
 */
#ifndef EM2874_H
#define EM2874_H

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
#ifndef T2HYBRID_USERLAND_TYPES
#define T2HYBRID_USERLAND_TYPES
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int32_t s32;
typedef uint64_t u64;
typedef int64_t s64;
#endif
#endif

#define EM2874_USB_VENDOR 0x0511
#define EM2874_USB_PRODUCT_KTV1 0x0029

#define EM2874_REQ_OUT 0x40 /* vendor、ホストから機器へ */
#define EM2874_REQ_IN 0xc0 /* vendor、機器からホストへ */

/* bRequest */
#define EM2874_REQ_REG 0x00 /* レジスターの読み書き。wIndex がレジスター、長さ 1 */
#define EM2874_REQ_I2C_STOP 0x02 /* I2C の書き込み (stop あり) と読み出し。wIndex が 8 ビット表記のアドレス */
#define EM2874_REQ_I2C_NOSTOP 0x03 /* I2C の書き込み (stop なし) */
#define EM2874_REQ_CARD_BUF 0x14 /* カードのバッファ。wIndex が送信 0x200〜、受信 0〜 */

/* レジスター */
#define EM2874_REG_CHIP_ID 0x0a
#define EM2874_CHIP_ID_EM2874 0x41
#define EM2874_REG_I2C_STATUS 0x05
#define EM2874_I2C_DONE 0x00
#define EM2874_I2C_NACK 0x10
#define EM2874_REG_TS_CTRL 0x5f
/* 0x5f の値。観測した 2 値だけを使う (bit0 が capture、bit2 が null 破棄。bit1 は未使用) */
#define EM2874_TS_ENABLE 0x05
#define EM2874_TS_DISABLE 0x00
#define EM2874_REG_GPIO 0x80
#define EM2874_REG_CARD_STATUS 0x70
#define EM2874_REG_CARD_LEN 0x71
#define EM2874_REG_CARD_CTRL0 0x72
#define EM2874_REG_CARD_CTRL1 0x73
#define EM2874_REG_CARD_START 0x75
/* 0x70 の値。3 と 4 は ATR の受信の途中で現れた。0x80 は、こちらが書いて完了の表示を消す値 */
#define EM2874_CARD_STATUS_ERROR 0x00
#define EM2874_CARD_STATUS_READY 0x05
#define EM2874_CARD_STATUS_BUSY 0x80

#define EM2874_CARD_BUF_TX 0x0200
#define EM2874_CARD_BUF_RX 0x0000
/* バッファの転送の単位。観測した 61 バイト + 4 バイト = 65 バイトの受信が、64 バイトと 1 バイトで往復した。 */
#define EM2874_CARD_CHUNK 64
/*
 * T=1 の 1 ブロック (NAD、PCB、LEN、INF、EDC) の最大長 (実装の上限)。観測した最大は 65 バイト (B-CAS の応答)。
 * 65 バイトを超え 128 バイト以下の長さは、実機で確かめていないが、断らずに扱う。128 バイトを超える長さは断る。
 * T=1 の IFSD は、この上限に収める。
 */
#define EM2874_CARD_BLOCK_MAX 128
#define EM2874_CARD_BLOCK_MIN 4

/*
 * I2C の 1 回の転送の最大長 (実装の上限)。観測した最大は 39 バイト (チューナーの初期レジスターの書き込み)。
 * 39 バイトを超え 64 バイト以下の長さは、実機で確かめていないが、断らずに扱う。64 バイトを超える長さは断る。
 */
#define EM2874_I2C_MAX_LEN 64

#define EM2874_DEFAULT_TIMEOUT_MS 2000U
/*
 * 操作全体の期限を呼び出し側が渡さなかったときの、操作ごとの上限 (ミリ秒)。異常を有限時間で終えるための値で、
 * 観測した正常な往復 (I2C は 2 ms 以内、カードの ATR は約 60 ms、APDU は約 50〜80 ms) に十分な余裕を持たせてある。
 * 実機の負荷時の値で、決め直す。
 */
#define EM2874_I2C_DEFAULT_DEADLINE_MS 100U
#define EM2874_CARD_DEFAULT_DEADLINE_MS 1500U
/* カードの完了待ちの間隔 (ミリ秒)。受信と同時に制御転送を往復して、TS が乱れなかった間隔 */
#define EM2874_CARD_POLL_MS 2U
/*
 * カードのリセットの書き込みから GPIO を 0x7e にするまでの待ち (ミリ秒)。観測した値。
 * ATR を受け取る前に、カードへ必要な時間と推定している。
 */
#define EM2874_CARD_RESET_WAIT_MS 100U
/*
 * 0x70 を 0x80 にしてから、長さ (0x71) を書いて開始するまでの待ち (ミリ秒)。観測した値で、
 * 0、3、10、30 ms の各 100 回が成功した。下限は、長時間と VM 経由を含めて測り直す。
 */
#define EM2874_CARD_START_WAIT_MS 30U

#define EM2874_LOG_ERR 0
#define EM2874_LOG_INFO 1
#define EM2874_LOG_DEBUG 2

struct em2874_ops {
	/*
	 * 制御転送。戻り値は転送した長さ、または -errno。buf はスタック上のことがあるため、
	 * DMA が必要な OS では、実装側でヒープへ写す。timeout_ms は 0 でない。
	 * 機器の切断は -ENODEV で返す (この層は以後の要求を、転送せずに -ENODEV で断る)。
	 */
	int (*control)(void *priv, u8 request_type, u8 request, u16 value, u16 index,
		       void *buf, u16 len, u32 timeout_ms);
	/* 単調増加の時刻 (ミリ秒)。必須 */
	u64 (*now_ms)(void *priv);
	/*
	 * 待ち。必須。1 回の転送だけを守るロックや、TS の配信のロックを保持したまま呼ばない (呼び出し側の責任)。
	 * 選局の列は、観測した待ちを含めて約 1.4 秒。Linux (bus_lock) とホスト (bus_mutex_) は、この列全体を直列化する
	 * ロックを保持したまま呼ぶため、その間のカードの操作は待たされる。観測した待ちは短縮しない。
	 */
	void (*msleep)(void *priv, u32 ms);
	void (*log)(void *priv, int level, const char *fmt, ...);
};

/* カードの受信バッファ。ATR か、ブロックの応答を、読み出しまで保持する。 */
struct em2874_card {
	/* リセットが最後まで成功し、ATR を受け取った。ブロックの送信には、これが必要。 */
	bool ready;
	u8 rx[EM2874_CARD_BLOCK_MAX];
	u8 rx_len;
	u8 rx_pos;
};

struct em2874 {
	const struct em2874_ops *ops;
	void *priv;
	u32 timeout_ms;
	/*
	 * 操作全体の絶対期限 (now_ms と同じ時計)。~0 は期限なし。I2C とカードの操作は、操作ごとの既定の期限を使う。
	 * ブリッジの初期化と終了には、操作全体の既定の期限がなく、上限は各転送の timeout_ms だけに適用される。
	 */
	u64 deadline_ms;

	/* 機器が使えるか。-ENODEV を受けたとき、または呼び出し側の指示で false になる。 */
	bool available;

	/* 初期化 (em2874_init_bridge) が最後まで成功していて、終了 (em2874_shutdown) をまだ行っていない。 */
	bool bridge_ready;

	/*
	 * 最後に書いた GPIO (0x80) の値。再接続後や途中で失敗した後へ、古い値を引き継がないように、
	 * 無効化では全部を捨てる。値を省略して書き込みを飛ばすためには使わない。
	 */
	bool gpio_valid;
	u8 gpio;

	/* カードの状態。無効化と終了で、受信バッファを含めて捨てる。 */
	struct em2874_card card;
};

#ifdef __cplusplus
extern "C" {
#endif

void em2874_init(struct em2874 *dev, const struct em2874_ops *ops, void *priv,
		 u32 timeout_ms);

/* false にすると、記録した状態 (GPIO、カードの受信バッファ、準備完了) をすべて捨てる。以後の要求は転送せずに -ENODEV で断る。 */
void em2874_set_available(struct em2874 *dev, bool available);

/* 操作全体の絶対期限を設定する。~0 で解除し、操作ごとの既定の期限を使う。 */
void em2874_set_deadline(struct em2874 *dev, u64 deadline_ms);

/*
 * レジスター。0x80 (GPIO) への直接の書き込みは、この API では -EINVAL で断る (冒頭の理由による)。
 * 引数の検査 (GPIO の拒否) は接続状態の確認より先に行うため、切断の後でも GPIO への書き込みは -ENODEV ではなく -EINVAL を返す。
 * GPIO を書いて値を記録するのは、内部の手順 (初期化、終了、カードのリセット) だけ。
 */
int em2874_reg_read(struct em2874 *dev, u16 reg, u8 *value);
int em2874_reg_write(struct em2874 *dev, u16 reg, u8 value);

/*
 * I2C。addr は 8 ビット表記 (7 ビットのアドレスを 1 ビット左へ寄せた値。EEPROM 0xa0、復調器 0x20、チューナー 0xc0)。
 * 転送の後、レジスター 0x05 が完了 (0x00) になるまで読む。0x10 は、宛先の応答がなく (NACK)、-ENXIO で返す。
 * 完了しないまま期限を過ぎたときは -ETIMEDOUT。stop = false は、要求 0x03 (stop なしの書き込み)。
 */
int em2874_i2c_write(struct em2874 *dev, u8 addr, const u8 *data, u16 len, bool stop);
int em2874_i2c_read(struct em2874 *dev, u8 addr, u8 *data, u16 len);

/*
 * 初期化。観測した順序で、チップ ID (0x0a が 0x41)、0x0c と 0x0b の読み出し、GPIO を ff、fe、3e にする書き込みを含む
 * 20 個のレジスターの書き込みを行う。チップ ID が違うときは -EPROTO で、書き込みへ進まない。
 * 最後まで成功したときだけ bridge_ready が立つ。失敗したときは、負の errno を返す。
 * チップ ID の確認までの失敗 (読み出しの失敗と -EPROTO) は、書き込みの前のため、それ以上の転送を行わない。
 * 最初の書き込みの後の失敗は、機器が使えるとき (-ENODEV でなく available) に限り、終了 (em2874_shutdown) の列を試してから
 * 元のエラーを返す。呼び出し側は、失敗の後の USB 転送を、この違いに合わせて想定すること。
 * 呼び出し側は、この後、内蔵カードを使わなくても、観測した順序どおりに em2874_card_reset を行うこと
 * (GPIO を 7e にする手順が含まれる。省略できるかは未確認)。
 */
int em2874_init_bridge(struct em2874 *dev);

/*
 * 終了。観測した順序で、0x5f を 00、GPIO を fe、0x5f を 00、GPIO を ff、0x72 を 00、0x0c を 00 にする。
 * 停止の要求は、成否にかかわらず、先に bridge_ready とカードの状態を捨てる (停止済みとして扱う)。
 * 途中の書き込みが失敗しても、残りの書き込みを試み、最初のエラーを返す (-ENODEV を受けたときは、以後を転送しない)。
 * 機器の電源の共有 (受信とカードを別々に閉じる設計) は、GPIO の意味が分かるまで、扱わない。
 */
int em2874_shutdown(struct em2874 *dev);

/*
 * TS の開始と停止のレジスター (0x5f)。SET_INTERFACE の代替設定は、呼び出し側が OS の API で切り替える
 * (開始: この関数の後に alt 1。停止: この関数の前か後に alt 0)。
 * 開始は、選局の後に呼ぶ。選局前の TS やバッファの端数は、次のチャンネルへ引き継がない。
 */
int em2874_ts_enable(struct em2874 *dev, bool enable);

/* ---- 内蔵カード (レジスター 0x70〜0x75 と、要求 0x14 のバッファ) ---- */

/*
 * 電源を入れ、ATR を受信バッファへ入れる。読み出しは em2874_card_read。
 * em2874_init_bridge の後でなければ -EINVAL。観測した順序は、0x70 が 5、0x72 と 0x73 を 01、
 * 100 ms の待ち、GPIO を 7e、0x70 が 5 になるまで待つ、0x71 の長さ、バッファの読み出し。
 * 0x70 が 0 (カードの異常) のときは -EIO で、-ETIMEDOUT (完了しない) や -EPROTO (長さが不正) と区別する。
 * 0 の原因 (抜去か、その他の異常か) は確認していないため、-ENXIO (抜去) にはしない。
 */
int em2874_card_reset(struct em2874 *dev);

/* 受信バッファに、読み出していないバイトがあるか */
int em2874_card_rx_ready(struct em2874 *dev, bool *ready);

/* *len は呼び出し前に buf の容量、成功後に読み取ったバイト数。受信バッファが空のときは *len が 0 */
int em2874_card_read(struct em2874 *dev, u8 *buf, u8 *len);

/*
 * T=1 のブロック (NAD、PCB、LEN、INF、EDC) を 1 つ送り、応答のブロックを受信バッファへ入れる。
 * 長さは EM2874_CARD_BLOCK_MIN 以上、EM2874_CARD_BLOCK_MAX 以下。em2874_card_reset が成功していなければ -EINVAL。
 * 内容は解釈しない (EDC の検査と、再送、WTX は、呼び出し側の T=1 が行う)。
 * 応答の長さが 0、または容量を超えるときは、-EPROTO、-EMSGSIZE。
 * 失敗したときは、受信バッファを空にする。カードの準備完了は、-ENODEV のとき以外は落とさない
 * (T=1 の再送で続けられるため)。ただし、0x70 が 0 のときは、カードの異常として準備完了を落とす。
 */
int em2874_card_write(struct em2874 *dev, const u8 *data, u8 len);

#ifdef __cplusplus
}
#endif

#endif
