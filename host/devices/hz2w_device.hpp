// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "asie5606_stream.h"
#include "device_base.hpp"
#include "hz2w_core.h"
#include "hz2w_rx.h"
#include "itedtv_bus.h"

namespace px4 {

/*
 * I-O DATA GV-MVP/HZ2W (ASICEN ASV5211 + ASIE5606B、地上波 2 系統、1 系統目に内蔵 B-CAS スロット)。
 *
 * 受信機の定義 (Receiver0、Receiver1。どちらも ISDB-T) の系統の受信機を登録する。Receiver0 の定義は必須で、
 * 定義がない旧い構成 (内蔵カードだけ) は、起動を拒否する (docs/20261201_hz2w_receiver_design.md の「廃止と移行」)。
 * 受信は、hz2w_rx (共通層) の手順で、TS を系統ごとの bulk IN (0x81、0x82) の非同期の URB で受ける。DES を外して
 * 188 バイトに区切り、受信機のバッファへ書く。制御転送は、1 つのバス (bus_mutex_) を 2 系統で共有し、1 つずつ通す。
 * 受信中のカード通信は、検証が済むまで対象外。
 *
 * warm の間は周期処理 (カード状態の読み出しと要求 0x22) を止めてはならない。止めると約 20 秒で機器が USB から消える。
 * 設計と検証の範囲は docs/devices/hz2w.md を参照。
 */
class Hz2wDevice final : public DeviceBase {
public:
	Hz2wDevice(const std::wstring &path, const DeviceDefinition &definition,
		   std::uintptr_t index, ReceiverManager &receiver_manager);
	~Hz2wDevice() override;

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
	std::uint8_t MaxCardBlockSize() const noexcept override { return HZ2W_CARD_RX_MAX; }

private:
	class Receiver;
	struct Rx;

	static int StreamHandler(void *context, void *data, u32 size);	/* context は Rx */
	static int ControlCallback(void *context, u8 request_type, u8 request,
		u16 value, u16 index, void *buffer, u16 length);
	static void SleepCallback(void *context, unsigned int milliseconds);
	static u64 NowCallback(void *context);
	static void LogCallback(void *context, int level, const char *format, ...);

	void LogBytes(const char *what, const std::uint8_t *data, std::uint8_t length, std::uint8_t capacity);
	int Control(u8 request_type, u8 request, u16 value, u16 index, void *buffer, u16 length);
	void KeepaliveThread();
	void StopKeepalive();
	/* 転送の失敗が機器の消失 (-ENODEV) なら、以後の操作を止める。 */
	int NoteResult(int ret);
	int SetupReceiver();
	int PrepareRx();
	int StartUsbStream(Rx &rx);
	int StopUsbStream(Rx &rx);

	/* 制御転送の列 (ガード付きの nonce の取得から読み出しまで) を、周期処理と分けて 1 つずつ通す。 */
	std::mutex bus_mutex_;
	std::thread keepalive_thread_;
	std::mutex keepalive_mutex_;
	std::condition_variable keepalive_cond_;
	bool keepalive_stop_ = false;
	struct asv5211_bridge bridge_ = {};
	struct hz2w_card card_ = {};
	bool board_open_ = false;
	/* ResetCard / WriteCardData の実行中 (bus_mutex_ の中) だけ真。制御転送の待ちを操作の期限で打ち切る。 */
	bool card_op_active_ = false;
	std::atomic_bool available_{true};
	std::atomic_bool card_open_{false};
	std::atomic_bool initialized_{false};

	/* ---- 受信 (受信機の定義があるときだけ使う) ---- */

	/* 1 系統の受信の状態。ロックの順は、系統の mutex、prepare_mutex_、bus_mutex_。系統の mutex は、他の系統の操作を待たせない。 */
	struct Rx {
		mutable std::recursive_mutex mutex;
		Hz2wDevice *device = nullptr;	/* StreamHandler の文脈 */
		unsigned int tuner = 0;
		bool defined = false;
		struct itedtv_bus bus = {};
		/* DES の表を持つため大きい (約 40 KB)。受信の開始のたびに、区切りを探し直す状態へ戻す。 */
		std::unique_ptr<struct asie5606_aligner> aligner;
		std::shared_ptr<ReceiverBase::StreamBuffer> buffer;
		std::unique_ptr<Receiver> receiver;
		std::chrono::steady_clock::time_point deadline = (std::chrono::steady_clock::time_point::max)();
		/* 受信中の選局では、受信を止めて選局し、ロックを確認してから再開する。defer_restart は、TuneOverride が選局の間だけ立てる。 */
		bool defer_restart = false;
		bool restart_pending = false;
		bool tuned = false;
		bool bus_initialized = false;
		bool streaming = false;
		/* 機器へ 0x06 (開始) を送り、停止命令 0x07 がまだ成功していない。停止命令が失敗したときも残り、次の停止で再び送る。 */
		bool hw_streaming = false;
		bool receiver_open = false;
		bool buffer_started = false;
		/* ストリームを始めた後、ロックを再確認するまでは、届いた TS を捨てる (機器の中の古い TS と、フィルタのリセットの直後の乱れを出さない)。 */
		std::atomic_bool accept{false};
		std::atomic_bool stream_failed{false};
		/* クライアントが Open した受信機を、まだ Close していない。機材の抜去で receiver_open を落とした後も、Close が戻るまで受信機を破棄しない。 */
		bool client_open = false;
	};
	std::array<Rx, HZ2W_RX_TUNERS> rx_;
	bool rx_enabled_ = false;
	unsigned int receiver_packets_ = 16384;
	unsigned int max_urbs_ = 8;
	/* 解除 (hz2w_rx_unlock) まで済ませた。最初に受信機を開いたときに、定義のある全系統の分をまとめて行う。 */
	std::mutex prepare_mutex_;
	bool rx_prepared_ = false;
	std::condition_variable_any close_cond_;
#if defined(_WIN32) || defined(_WIN64)
	HANDLE control_event_ = nullptr;
#endif
};

} // namespace px4
