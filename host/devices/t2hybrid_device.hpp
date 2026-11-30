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
#include "t2hybrid_core.h"
#include "t230c_ts_sync.h"
#include "itedtv_bus.h"

namespace px4 {

/*
 * Astrometa T2hybrid (CX23102、MN88473、R828D)。ISDB-C だけを受信する。
 *
 * 制御転送 (電源、GPIO、I2C) は共通層 (driver/common/t2hybrid/) が組み立て、このクラスは USB の制御転送だけを渡す。
 * TS はインターフェース 2 の isochronous エンドポイント (0x81、代替設定 4) を、libusb の非同期転送で受ける。
 * Windows は、INF が複合デバイスの全体へ WinUSB を割り当て (UT100B と同じ)、TS のインターフェース 2 の関連ハンドルから、
 * WinUsb_ReadIsochPipeAsap で受ける。
 * 設計と検証の範囲は docs/20261129_t2hybrid_design.md と docs/t2hybrid.md を参照。
 */
class T2hybridDevice final : public DeviceBase {
public:
	T2hybridDevice(const std::wstring &path, const DeviceDefinition &definition,
		       std::uintptr_t index, ReceiverManager &receiver_manager);
	~T2hybridDevice() override;

	int Init() override;
	void Term() override;
	void SetAvailability(bool available) override;
	ReceiverBase *GetReceiver(int id) const override;

private:
	class Receiver;

	static int ControlCallback(void *context, u8 request_type, u8 request, u16 value, u16 index,
				   void *buffer, u16 length, u32 timeout_ms);
	static void SleepCallback(void *context, unsigned int milliseconds);
	static u64 NowCallback(void *context);
	static int StreamHandler(void *context, void *data, std::uint32_t size);
	static void IsoGapHandler(void *context);
	static void EmitPacket(void *context, const t230c_ts_u8 *packet);

	int Control(u8 request_type, u8 request, u16 value, u16 index, void *buffer, u16 length, u32 timeout_ms);
	int SetAltSetting(int alt);
	int StartUsbStream();
	int StopUsbStream();
	/* 転送の失敗が機器の消失 (-ENODEV) なら、以後の操作を止める。 */
	int NoteResult(int ret);
	/* 選局 1 回の絶対期限を、共通層へ渡す (ミリ秒、NowCallback と同じ時計)。 */
	void SetCoreDeadline(std::chrono::steady_clock::time_point deadline);

	mutable std::recursive_mutex mutex_;
	struct t2hybrid core_ = {};
	struct itedtv_bus stream_bus_ = {};
	struct t230c_ts_sync sync_ = {};
	std::uint8_t sync_buffer_[T230C_TS_PACKET_SIZE * T230C_TS_SYNC_COUNT] = {};
	std::shared_ptr<ReceiverBase::StreamBuffer> buffer_;
	std::unique_ptr<Receiver> receiver_;
	std::chrono::steady_clock::time_point deadline_ =
		(std::chrono::steady_clock::time_point::max)();
	unsigned int receiver_packets_ = 16384;
	unsigned int max_urbs_ = 4;
	/* 冷えた状態から選局したか (初期化と校正を含む選局は、機器の電源投入後の最初の 1 回だけ) */
	bool started_ = false;
	std::atomic_bool available_{true};
	std::atomic_bool initialized_{false};
	std::atomic_bool stream_failed_{false};
	bool interface_claimed_ = false;
	bool bus_initialized_ = false;
	bool streaming_ = false;
	bool receiver_open_ = false;
	bool buffer_started_ = false;
	/* クライアントが Open した受信機を、まだ Close していない。機材の抜去の後も、Close が戻るまで受信機を破棄しない。 */
	bool client_open_ = false;
	std::condition_variable_any close_cond_;
#if defined(_WIN32) || defined(_WIN64)
	HANDLE control_event_ = nullptr;
	/* TS のインターフェース (インターフェース 2) の関連ハンドル。ストリームの転送層は、この usb_device で読む。 */
	WINUSB_INTERFACE_HANDLE ts_interface_ = nullptr;
	usb_device stream_usb_dev_ = {};
#endif
};

} // namespace px4
