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
#include "fz_target.h"
#include "fz_board.h"
#include "fz_frontend.h"

namespace px4 {

/*
 * I-O DATA GV-MVP/FZ 系 (USB 04bb:0533 / 0539 / 053e / 053d) のホスト側の実装
 * (地上波 1 受信機と内蔵カード)。
 * 公式ファームウェアを使わず、MB86 共通層 (driver/common/mb86) がホストから boot0 を直接操作する。
 * Linux のカーネル版 (driver/linux/fz_device.c) と同じ共通層と記述子 (mb86_fz_target) を使う。
 * 基板は fz_board (SoC 初期化表の再生と取り込みブロック)、選局は物理チャンネル単位 (fz_frontend)、
 * ポンプはパケット交換型 (staging 経由の mb86_pump) で、DT295 系と違い窓の変換即値の差し替えは無い。
 * カードの検出と電源列は mb86_card、ATR と T=1 は torne_card のポート層が担当する (実カード)。
 * 旧来の機器内中継 (fz_bcas、鍵が外へ出ない仮想 ATR) は、この機種クラスからは外してある。
 * セッションは電源サイクルごとに 1 回だけという旧ファームウェアの制約は mb86 化で無くなり、
 * 起動直後の照合 (mb86_check_fresh) に通れば再び初期化できるため、ホストの常駐は要らない。
 * INI の FzStreamMode / FzIdleFirmware / FzTrcFirmware はファームウェア前提の設定で、
 * mb86 化で意味を失ったため読み捨てる (キーがあってもエラーにしない)。FzMaxUrbs は
 * URB 本数の設定としてそのまま使う。
 * 設計と検証の範囲は docs/20261224_fz_design.md と docs/devices/ の FZ の項を参照。
 */
class FzDevice final : public DeviceBase {
public:
	FzDevice(const std::wstring &path, const DeviceDefinition &definition,
		 std::uintptr_t index, ReceiverManager &receiver_manager);
	~FzDevice() override;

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
	static int LockCallback(void *context);
	static void UnlockCallback(void *context);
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

	/*
	 * パケット交換の組の間は、共通層が LockCallback / UnlockCallback で control_mutex_ を保持したまま
	 * ControlCallback を呼ぶ。同じスレッドからの再入を許すため、control_mutex_ は recursive にしてある
	 * (本体ツリー feat/mb86 のカーネル版が、組の中では制御ロックを取り直さないのと同じ契約)。
	 */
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
	 * 制御転送を 1 つずつ通す。FZ のポンプは staging を通るパケット交換型で、要求と応答が同じ場所を通るので、
	 * 組の間は、共通層が lock / unlock で保持する (組の間に別の制御転送が入ると壊れる)。
	 */
	std::recursive_timed_mutex control_mutex_;
	/*
	 * 制御転送のロックを待っているスレッドの数 (カーネル版 fz_device.c の control_waiters と同じ仕組み)。
	 * Control() と LockCallback() がロックを取りに行く間だけ数え、保持中は数えない。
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
