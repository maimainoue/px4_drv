#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "device_base.hpp"
#include "itedtv_bus.h"
#include "torne_card.h"
#include "torne_core.h"
#include "mb86_core.h"
#include "mb86_card.h"
#include "torne_target.h"
#include "torne_board.h"
#include "torne_frontend.h"
#include "torne_mailbox.h"

namespace px4 {

/*
 * Sony CECH-ZD1 J (torne、USB 054c:04b2) のホスト側の実装 (地上波 1 受信機と内蔵カード)。
 * 公式ファームウェアを使わず、MB86 共通層 (driver/common/mb86) がホストから boot0 を直接操作する。
 * Linux のカーネル版 (driver/linux/torne_device.c) と同じ共通層と記述子 (mb86_torne_target) を使う。
 * フロントエンドは DiB8096 (復調器 DiB8000 + チューナー DiB0090) で、状態は mb86_torne_fe が持つ。
 * TS の送出は機材内プログラムの郵便受け方式のポンプ (torne_mailbox) が担う。
 * カードの検出は mb86_card (torne は IRQ bit10 の極性が逆)、リセットと電源切断は torne 専用列、
 * ATR と T=1 は torne_card のポート層が担当する。
 * 設計と検証の範囲は docs/devices/torne.md を参照。
 */
class TorneDevice final : public DeviceBase {
public:
	TorneDevice(const std::wstring &path, const DeviceDefinition &definition,
		    std::uintptr_t index, ReceiverManager &receiver_manager);
	~TorneDevice() override;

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

private:
	class Receiver;

	static int ControlCallback(void *context, u8 request_type, u16 value,
		u16 index, void *buffer, u16 length, unsigned int timeout_ms);
	static int CardControlCallback(void *context, u8 request_type, u16 value,
		u16 index, void *buffer, u16 length, unsigned int timeout_ms);
	static void SleepCallback(void *context, unsigned int milliseconds);
	static u64 NowCallback(void *context);
	static void LogCallback(void *context, int level, const char *format, ...);
	static int CardRead32Callback(void *context, u32 address, u32 *value,
		unsigned int timeout_ms);
	static int CardWrite32Callback(void *context, u32 address, u32 value,
		unsigned int timeout_ms);
	static int CardLockCallback(void *context);
	static void CardUnlockCallback(void *context);
	static void CardSleepCallback(void *context, unsigned int milliseconds);
	static u64 CardNowCallback(void *context);
	static int StreamHandler(void *context, void *data, u32 size);

	int Control(u8 request_type, u16 value, u16 index, void *buffer, u16 length,
		    unsigned int timeout_ms = 0);
	int CardRead32(u32 address, u32 *value, unsigned int timeout_ms);
	int CardWrite32(u32 address, u32 value, unsigned int timeout_ms);
	unsigned int ControlTimeout() const noexcept;
	void DrainStream();
	int StartUsbStream();
	int StopUsbStream();
	void PumpThread();

	mutable std::recursive_mutex mutex_;
	/*
	 * 制御転送を 1 つずつ通す。torne の郵便受けは別々の場所を通る 1 転送ずつの組なので、
	 * パケット交換型 (DT295 系) のような組の間の保持は要らない (カーネル版と同じ契約)。
	 * そのため mb86_ops の lock / unlock は渡さず、転送ごとの排他だけをここで取る。
	 */
	std::timed_mutex control_mutex_;
	/*
	 * 制御転送のロックを待っているスレッドの数 (FZ 系ホストとカーネル版の control_waiters と同じ仕組み)。
	 * Control() がロックを取りに行く間だけ数え、保持中は数えない。
	 * ポンプは、待っているスレッドが居れば周回の終わりに短く眠って譲る。
	 */
	std::atomic<int> control_waiters_{0};
	std::mutex card_uart_mutex_;
	/*
	 * OpenCard() と CloseCard() を直列化する。CloseCard() の電源断が済む前に次のセッションが開いて電源を入れると、
	 * 遅れて走る電源断が新しいセッションのカードを落とすため、電源断が済むまで次の OpenCard() を待たせる。
	 * 取得順は card_session_mutex_ の後に card_uart_mutex_ (カードのレジスター操作ごと)。
	 */
	std::mutex card_session_mutex_;
	std::unique_ptr<Receiver> receiver_;
	std::shared_ptr<ReceiverBase::StreamBuffer> buffer_;
	struct mb86_bridge bridge_ = {};
	struct mb86_bridge card_bridge_ = {};	/* カードの検出とリセット用。機材内プログラムの状態は持たない */
	struct mb86_torne_fe fe_ = {};
	struct torne_card_port card_port_ = {};
	struct torne_framer framer_ = {};
	struct itedtv_bus stream_bus_ = {};
	std::thread pump_thread_;
	std::atomic_bool pump_stop_{false};
	std::chrono::steady_clock::time_point deadline_ =
		(std::chrono::steady_clock::time_point::max)();
	/* 選局の後、最初にロックを確認した時刻。ロックの直後は、復調が安定するまで受信の開始を遅らせる。 */
	std::chrono::steady_clock::time_point lock_time_ = {};
	bool lock_seen_ = false;
	/*
	 * 受信中の選局では、受信を止めて選局し、ロックを確認し、復調が安定してから再開する。
	 * defer_restart_ は、TuneOverride が選局の間だけ立てる。restart_pending_ は、選局で止めた受信を再開する必要がある印。
	 */
	bool defer_restart_ = false;
	bool restart_pending_ = false;
	unsigned int receiver_packets_ = 16384;
	unsigned int max_urbs_ = 16;
	std::atomic_bool available_{true};
	std::atomic_bool card_open_{false};
	std::atomic_bool stream_failed_{false};
	std::atomic_bool initialized_{false};
	/* hook を元へ戻せなかった。機材を挿し直すまで、受信を開始しない。 */
	std::atomic_bool needs_replug_{false};
#if defined(_WIN32) || defined(_WIN64)
	HANDLE control_event_ = nullptr;
#endif
	bool board_up_ = false;
	bool frontend_initialized_ = false;
	bool bus_initialized_ = false;
	bool streaming_ = false;
	bool receiver_open_ = false;
	/* クライアントが Open した受信機を、まだ Close していない。機材の抜去で receiver_open_ を落とした後も、Close が戻るまで受信機を破棄しない。 */
	bool client_open_ = false;
	std::condition_variable_any close_cond_;
	bool buffer_started_ = false;
};

} // namespace px4
