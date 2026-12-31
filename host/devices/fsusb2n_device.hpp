// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "device_base.hpp"
#include "em2874.h"
#include "fsusb2n_rx.h"
#include "fsusb2n_tuner.h"
#include "t230c_ts_sync.h"
#include "itedtv_bus.h"

namespace px4 {

/*
 * 慶安 KTV-FSUSB2N / KTV-FSPCIE (EM2874、MB86A20S、TDA18211HD/C2、内蔵 B-CAS スロット)。USB 0511:0029。
 *
 * 制御転送 (レジスター、I2C、カード) は共通層 (driver/common/bridge/em2874.h、driver/common/fsusb2n/) が組み立て、
 * このクラスは USB の制御転送と時刻、待ちだけを渡す。TS はインターフェース 0 の代替設定 1 の bulk IN (0x84) を受ける。
 * 受信できるのは UHF 13〜62ch (地上波 ISDB-T の 1 受信機)。内蔵カードは T=1 のブロックを共通の smart_card.cpp へ受け渡す。
 *
 * 制御転送の列は bus_mutex_ で 1 つずつ通す。選局 (約 1.4 秒の待ちを含む) の間は、カードの操作もこの mutex を待つ。
 * 設計と検証の範囲は docs/20261206_fsusb2n_receiver_design.md を参照。
 */
class Fsusb2nDevice final : public DeviceBase {
public:
	Fsusb2nDevice(const std::wstring &path, const DeviceDefinition &definition,
		      std::uintptr_t index, ReceiverManager &receiver_manager);
	~Fsusb2nDevice() override;

	int Init() override;
	void Term() override;
	void SetAvailability(bool available) override;
	ReceiverBase *GetReceiver(int id) const override;
	bool HasCardReader() const noexcept override { return true; }
	int OpenCard() override;
	void CloseCard() override;
	int DetectCard(bool &detected) override;
	int ResetCard() override;
	int SetCardBaudrate(std::uint32_t baudrate) override;
	int IsCardDataReady(bool &ready) override;
	int ReadCardData(std::uint8_t *buf, std::uint8_t &len) override;
	int WriteCardData(const std::uint8_t *buf, std::uint8_t len) override;
	int SetCardIoTimeout(std::uint32_t timeout_ms) override;
	std::uint8_t MaxCardBlockSize() const noexcept override { return EM2874_CARD_BLOCK_MAX; }

private:
	class Receiver;

	static int ControlCallback(void *context, u8 request_type, u8 request,
		u16 value, u16 index, void *buffer, u16 length, u32 timeout_ms);
	static void SleepCallback(void *context, u32 milliseconds);
	static u64 NowCallback(void *context);
	std::unique_lock<std::mutex> LockBusUntil(std::uint64_t deadline_ms);
	void DropStaleCardResponse();
	int SetAltSettingRaw(int alt);
	static void LogCallback(void *context, int level, const char *format, ...);
	static int StreamHandler(void *context, void *data, u32 size);
	static void EmitPacket(void *context, const t230c_ts_u8 *packet);

	int Control(u8 request_type, u8 request, u16 value, u16 index, void *buffer, u16 length,
		    unsigned int timeout_ms);
	int SetAltSetting(int alt);
	void MarkStreamFailed();
	int StartUsbStream();
	int StopUsbStream();
	/* 転送の失敗が機器の消失 (-ENODEV) なら、以後の操作を止める。 */
	int NoteResult(int ret);

	mutable std::recursive_mutex mutex_;
	/* 共通層 (em2874_dev_) への呼び出しを 1 つずつ通す。em2874_dev_ は、スレッド間で共有できない。 */
	std::mutex bus_mutex_;
	struct em2874 em2874_dev_ = {};
	struct itedtv_bus stream_bus_ = {};
	struct t230c_ts_sync sync_ = {};
	std::uint8_t sync_buffer_[T230C_TS_PACKET_SIZE * T230C_TS_SYNC_COUNT] = {};
	std::shared_ptr<ReceiverBase::StreamBuffer> buffer_;
	std::unique_ptr<Receiver> receiver_;
	std::chrono::steady_clock::time_point deadline_ =
		(std::chrono::steady_clock::time_point::max)();
	unsigned int receiver_packets_ = 16384;
	unsigned int max_urbs_ = 8;
	/* 選局で止めた受信は、ロックを確認してから再開する (選局の途中の乱れた TS を、バッファへ入れない)。 */
	bool defer_restart_ = false;
	bool restart_pending_ = false;
	/*
	 * ロックを確認した直後の復調は安定せず、TEI が付いた乱れたパケットが続く (UT100B と同じ。実測は設計文書)。
	 * StartUsbStream は、ロックを確認してから lock_settle_ms_ が経つまで、TS を有効にしない。
	 */
	unsigned int lock_settle_ms_ = 300;
	bool lock_seen_ = false;
	/* 受信を止めた。止めている間のロックの変化は見ていないため、再開の前に、ロックを確かめ直す */
	bool lock_stale_ = false;
	std::chrono::steady_clock::time_point lock_time_ = {};
	/* SetCardIoTimeout で渡された絶対期限 (NowCallback と同じ時計)。0 は、期限なし。 */
	/* SetCardIoTimeout() が、bus_mutex_ を待たずに保存する (選局が長く保持する間も、設定は期限で戻る)。次のカード I/O 1 回分で、使った操作が消す。 */
	std::atomic<std::uint64_t> card_deadline_ms_{0};
	bool bridge_open_ = false;
	std::atomic_bool available_{true};
	std::atomic_bool card_open_{false};
	std::atomic_bool initialized_{false};
	std::atomic_bool stream_failed_{false};
	/* RESET か WRITE がロック待ちで失敗した。次にロックを取ったカード操作が、前の応答を捨てる (DropStaleCardResponse) */
	std::atomic_bool card_rx_stale_{false};
	/* RESET がロック待ちで失敗した。次にロックを取ったカード操作が、ready も無効にする */
	std::atomic_bool card_session_stale_{false};
	/* USB の開始が確定した後だけ真。真になるまで、StreamHandler は TS を配信側へ渡さない */
	std::atomic_bool publish_enabled_{false};
	/* stream_failed_ の記録と、開始の確定 (publish_enabled_) を直列化する */
	std::mutex stream_commit_mutex_;
	/* カードのセッションの識別。OpenCard と CloseCard で進め、ロックを待つ間に終わった要求を見分ける */
	std::atomic<std::uint64_t> card_session_{0};
	bool bus_initialized_ = false;
	bool streaming_ = false;
	/* USB 転送の停止は済んだが、機器側の停止 (TS の無効化、alt 0) が失敗した。停止の再試行で、機器側だけをやり直す。 */
	bool stop_pending_ = false;
	bool tuned_ = false;
	/* チューナーへ選局の書き込みを始めた後、待機 (standby) を送るまで真。tuned_ は Close() が消すが、待機の必要は Term() まで保つ。 */
	bool tuner_active_ = false;
	/* TS を有効にした直後に、まだ捨てていないバイト数 (FSUSB2N_TS_START_DISCARD_BYTES)。開始時に設定し、以後は受信の通知の中だけで読み書きする。 */
	std::size_t start_discard_remaining_ = 0;
	/*
	 * 周波数を書き込んだが、選局の成功を返していない (ロックの未確認、または受信の再開の失敗)。選局の失敗をクライアントへ返した後は、SetCapture(true) からも TS を流さない
	 * (後からロックした別の周波数の TS が、現在のチャンネルとして届く)。tuned_ は、機器へ周波数が書かれていることを表し、
	 * 選局の成功の判定と分けるため、別の状態として持つ (終了時の待機の判定は tuner_active_)。
	 */
	bool tune_unconfirmed_ = false;
	bool receiver_open_ = false;
	bool buffer_started_ = false;
	/* クライアントが Open した受信機を、まだ Close していない。機材の抜去で receiver_open_ を落とした後も、Close が戻るまで受信機を破棄しない。 */
	bool client_open_ = false;
	std::condition_variable_any close_cond_;
#if defined(_WIN32) || defined(_WIN64)
	HANDLE control_event_ = nullptr;
#endif
};

} // namespace px4
