// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <vector>

namespace px4 {

/*
 * GV-MVP/FZ 系の内蔵カード提供のための T=1 終端エミュレーション。
 *
 * FzDevice は MB86 共通層 (boot0 直接方式) への差し替えで実カード
 * (mb86_card + torne_card_port) へ移ったため、このクラスは現在どの
 * 機種クラスからも使われていない。自動試験 (fz_card_link_test) の
 * 対象として残してある。
 *
 * FZ 系のカード経路は、セキュアチャネル経由の APDU 中継 (fz_bcas_relay、
 * APDU を丸ごと送り、応答データ + SW1SW2 を丸ごと受け取る) だけで、
 * 物理カードの ATR の取得やバイト単位の読み書きを提供する経路は無い
 * (recgvmvpfz でも確認済み)。一方でホスト共通の SmartCard は ISO 7816 T=1 を
 * バイト列で話す実装のため、このクラスが T=1 の受け側 (カード側の終端) を
 * 演じて、I ブロックで組み立てた APDU を中継へ渡し、応答 APDU を I ブロック列へ
 * 割って返す。物理リンク (カードの電源とクロック) は機器側が持つため、
 * ここでは扱わない。作りは DT181 の Dt181CardLink と同じで、上限の定数だけが
 * FZ 系の中継の大きさ (fz_core.h の FZ_BCAS_APDU_MAX / FZ_BCAS_RESPONSE_MAX)
 * に従う。
 *
 * 中継の実体は RelayFunction として注入する。FzDevice が control_mutex_ の下で
 * fz_bcas_relay() を呼ぶ関数を渡し、自動試験は模擬リレーを渡す。
 * このクラス自身の状態は mutex_ で守る。取得順は mutex_ の後にリレー側の
 * control_mutex_ で、逆順の経路は作らない。
 */
class FzCardLink final {
public:
	/* 戻り値は 0 または負の errno。response_len には応答 APDU (データ + SW1SW2) の長さが入る */
	using RelayFunction = std::function<int(const std::uint8_t *apdu, std::size_t apdu_len,
						std::uint8_t *response, std::size_t response_capacity,
						std::size_t &response_len)>;

	explicit FzCardLink(RelayFunction relay);
	~FzCardLink() = default;

	FzCardLink(const FzCardLink &) = delete;
	FzCardLink &operator=(const FzCardLink &) = delete;

	int OpenCard();
	void CloseCard() noexcept;
	int ResetCard();
	int SetCardBaudrate(std::uint32_t baudrate);
	int IsCardDataReady(bool &ready);
	int ReadCardData(std::uint8_t *buf, std::uint8_t &len);
	int WriteCardData(const std::uint8_t *buf, std::uint8_t len);
	/* セッション喪失時 (機材の Term / 切断) に、エミュレーションの状態を一括して破棄する */
	void ResetEmulation() noexcept;

private:
	struct QueuedBlock final {
		std::vector<std::uint8_t> frame;
		std::size_t offset = 0;
		/* 応答 I ブロック列の中の位置。応答ブロックでない (S 応答、R 受領) ときは -1 */
		int response_index = -1;
	};

	void ClearSessionLocked() noexcept;
	void QueueFrameLocked(std::uint8_t pcb, const std::uint8_t *inf, std::size_t inf_len,
			      int response_index);
	bool OutboxHasResponseLocked(int response_index) const noexcept;
	int HandleSBlockLocked(std::uint8_t pcb, const std::uint8_t *inf, std::size_t inf_len);
	int HandleRBlockLocked(std::uint8_t pcb, std::size_t inf_len);
	int HandleIBlockLocked(std::uint8_t pcb, const std::uint8_t *inf, std::size_t inf_len);
	int RelayApduLocked();

	RelayFunction relay_;
	std::mutex mutex_;
	bool open_ = false;
	/* ResetCard() で用意する ATR の未読部分。T=1 ブロック列とは別に先へ返す */
	std::vector<std::uint8_t> atr_pending_;
	/* 送り出し待ちの完成フレーム列。ReadCardData() は 1 回に 1 フレーム分までしか返さない */
	std::deque<QueuedBlock> outbox_;
	/* 連結 I ブロックから組み立て中の APDU */
	std::vector<std::uint8_t> assembly_;
	std::uint8_t receive_sequence_ = 0;	/* 次に受ける I ブロックの N(S) */
	std::uint8_t send_sequence_ = 0;	/* 次に送る応答 I ブロックの N(S) */
	std::uint8_t peer_ifsd_ = 32;		/* IFS で通知された相手の受信可能 INF 長 */
	/* 直前の応答 APDU を割ったフレーム列。再送要求 (R ブロック、I ブロック再送) へ応えるために保持する */
	std::vector<std::vector<std::uint8_t>> last_response_;
	std::uint8_t last_response_first_sequence_ = 0;
	int last_read_response_index_ = -1;	/* ReadCardData() が読み切り済みの応答ブロックの最大位置 */
};

} // namespace px4
