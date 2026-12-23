// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <vector>

namespace px4 {

/*
 * PIX-DT181-PU0 の内蔵カード提供のための T=1 終端エミュレーション。
 *
 * DT181 のカード経路は FPGA コマンド op 0x14 の APDU リレー (APDU を丸ごと送り、
 * 応答データ + SW1SW2 を丸ごと受け取る) だけで、物理カードの ATR の取得や
 * バイト単位の読み書きを提供するコマンドは無い (pix-userland と recpixy でも確認済み)。
 * 一方でホスト共通の SmartCard は ISO 7816 T=1 をバイト列で話す実装のため、
 * このクラスが T=1 の受け側 (カード側の終端) を演じて、I ブロックで組み立てた
 * APDU をリレーへ渡し、応答 APDU を I ブロック列へ割って返す。
 * 物理リンク (ボーレート、電気的なリセット) は FPGA が持つため、ここでは扱わない。
 *
 * リレーの実体は RelayFunction として注入する。Dt181Device が control_mutex_ の下で
 * dt181_bcas_relay() を呼ぶ関数を渡し、自動試験は模擬リレーを渡す。
 * このクラス自身の状態は mutex_ で守る。取得順は mutex_ の後にリレー側の
 * control_mutex_ で、逆順の経路は作らない。
 */
class Dt181CardLink final {
public:
	/* 戻り値は 0 または負の errno。response_len には応答 APDU (データ + SW1SW2) の長さが入る */
	using RelayFunction = std::function<int(const std::uint8_t *apdu, std::size_t apdu_len,
						std::uint8_t *response, std::size_t response_capacity,
						std::size_t &response_len)>;

	explicit Dt181CardLink(RelayFunction relay);
	~Dt181CardLink() = default;

	Dt181CardLink(const Dt181CardLink &) = delete;
	Dt181CardLink &operator=(const Dt181CardLink &) = delete;

	int OpenCard();
	void CloseCard() noexcept;
	int ResetCard();
	int SetCardBaudrate(std::uint32_t baudrate);
	/*
	 * 直後のカード I/O の期限 (SmartCard が絶対期限までの残り時間を渡す)。
	 * リレーは 1 回の同期転送で完結するため、期限切れの場合はリレーへ
	 * 送らずに -ETIMEDOUT を返す形で適用する。
	 */
	int SetIoTimeout(std::uint32_t timeout_ms);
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
	/* SetIoTimeout() が置いた期限。io_deadline_set_ が真のときだけ有効 */
	bool io_deadline_set_ = false;
	std::chrono::steady_clock::time_point io_deadline_;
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
