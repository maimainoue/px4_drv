// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "device_base.hpp"
#include "hz2w_core.h"

namespace px4 {

/*
 * I-O DATA GV-MVP/HZ2W (ASICEN ASV5211 + ASIE5606B) の内蔵カードリーダーだけを扱う。
 * 地上波の受信 (復調器、チューナー、TS) は未対応のため、受信機は登録しない。
 *
 * 扱うのは warm (04bb:0526) だけ。firmware が動いている機器の起動の手順を済ませ、カードを開く。
 * cold (1738:5211) への firmware の送信は、機種名を持たない Asv5211LoaderDevice が行う。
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
#if defined(_WIN32) || defined(_WIN64)
	HANDLE control_event_ = nullptr;
#endif
};

} // namespace px4
