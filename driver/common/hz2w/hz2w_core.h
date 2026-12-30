/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * hz2w_core.h - I-O DATA GV-MVP/HZ2W (ASICEN ASV5211 + ASIE5606B) の基板の層 (内蔵カードリーダーのみ)
 *
 * OS に依存しない。ブリッジの要求と入出力の境界 (struct asv5211_ops) は asv5211.h が持つ。
 * 要求の形と手順は docs/devices/hz2w_records.md の実機の確認 (ベンダーのドライバーの通信記録の再現) に従う。
 * 復調器、チューナー、TS の受信は扱わない (TS は 2026-11 時点で未達成)。
 */
#ifndef HZ2W_CORE_H
#define HZ2W_CORE_H

#include "asv5211.h"

#define HZ2W_USB_VENDOR_WARM 0x04bb
#define HZ2W_USB_PRODUCT_WARM 0x0526

#ifdef __cplusplus
extern "C" {
#endif

/*
 * warm の機器の起動: 識別情報の確認、起動時の GPIO、1 系統目のカード IC (ASIE5606B、0x4a) のリセットと版の確認、
 * カードの検出の準備まで。成功したら、周期処理 (hz2w_keepalive_*) を直ちに始める必要がある
 * (止まると約 20 秒で機器が USB から消える)。
 */
int hz2w_board_open(struct asv5211_bridge *bridge);
/* ベンダーの閉じる手順。周期処理を止める前に呼ぶ。失敗しても続行する (機器が既に無い場合がある)。 */
void hz2w_board_close(struct asv5211_bridge *bridge);

/* 周期処理: 437.5 ms ごとに hz2w_keepalive_card_state、6.25 s ごとに asv5211_keepalive_watchdog を呼ぶ。 */
#define HZ2W_KEEPALIVE_CARD_PERIOD_US 437500
int hz2w_keepalive_card_state(struct asv5211_bridge *bridge);
/* ASIE5606 系のアドレスが 0x4a でない機種 (GV-MACTV は 0x48) 用。hz2w_keepalive_card_state はアドレス 0x4a でこれを呼ぶ。 */
int hz2w_keepalive_card_state_addr(struct asv5211_bridge *bridge, u8 addr);

/* ---- カード (1 系統目の ASIE5606B。ISO 7816 のバイト列はブロック単位で交換する) ---- */

/*
 * カードのバッファは、レジスタ 0x40-0x7f の 64 バイトを 1 ページとして、レジスタ 0x3a でページを切り替える
 * (0 が先頭、1 が次の 64 バイト。実機で 65 バイトの応答の LRC と、74 バイトの命令で確認した)。
 * 3 ページ目以降は未確認のため、1 ブロックを 2 ページ (128 バイト) までとする。T=1 の IFSC (B-CAS は 124) の
 * ブロック (NAD、PCB、LEN、INF、EDC) がちょうど収まる。
 */
#define HZ2W_CARD_PAGE_SIZE 64
#define HZ2W_CARD_RX_MAX 128

struct hz2w_card {
	struct asv5211_bridge *bridge;
	/* ASIE5606 系の I2C アドレス。HZ2W と QRS-UT100B は 0x4a、GV-MACTV は 0x48。 */
	u8 addr;
	u8 nonce[16];
	bool nonce_valid;
	bool powered;
	u8 rx[HZ2W_CARD_RX_MAX];
	u8 rx_len;
	u8 rx_pos;
	/* 直後のカード I/O の絶対期限 (0 は未設定。既定の待ちを使う) */
	u64 deadline_ms;
	u8 guard_seed;
	/*
	 * 真なら、ASIE5606 を初期値へ戻す手順 (リセットのパルスと、レジスタ 5 への書き込み) を行わない。
	 * QRS-UT100B は、同じ IC のレジスタ 5 と 0x10..0x1f が TS の暗号の設定で、受信中にカードを使うため、
	 * 戻すと TS が壊れる。HZ2W は偽 (従来どおり)。
	 */
	bool keep_ic_state;
};

void hz2w_card_init(struct hz2w_card *card, struct asv5211_bridge *bridge);
/* アドレスが 0x4a でない機種用。hz2w_card_init はアドレス 0x4a でこれを呼ぶ。 */
void hz2w_card_init_addr(struct hz2w_card *card, struct asv5211_bridge *bridge, u8 addr);
/* 受信バッファと電源の状態を捨てる (抜去、再接続) */
void hz2w_card_discard(struct hz2w_card *card);
void hz2w_card_set_timeout(struct hz2w_card *card, unsigned int timeout_ms);
int hz2w_card_detect(struct hz2w_card *card, bool *present);
/* 電源を入れ、ATR を受信バッファへ入れる。読み出しは呼び出し側 (hz2w_card_read)。 */
int hz2w_card_reset(struct hz2w_card *card);
int hz2w_card_power_down(struct hz2w_card *card);
int hz2w_card_rx_ready(struct hz2w_card *card, bool *ready);
/* *length は呼び出し前に容量、成功後に読み取ったバイト数 */
int hz2w_card_read(struct hz2w_card *card, u8 *data, u8 *length);
/* T=1 のブロック (NAD から EDC まで) を 1 つ送り、応答のブロックを受信バッファへ入れる。 */
int hz2w_card_write(struct hz2w_card *card, const u8 *data, u8 length);

#ifdef __cplusplus
}
#endif

#endif /* HZ2W_CORE_H */
