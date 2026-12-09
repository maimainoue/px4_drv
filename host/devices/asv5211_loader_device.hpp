// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include "asv5211.h"
#include "device_base.hpp"

namespace px4 {

/*
 * ASICEN ASV5211 の cold (1738:5211) へ firmware を送るだけのデバイス。
 * cold の USB ID は ASV5211 を使う機器 (GV-MVP/HZ2W、QRS-UT100B など) で共通で、
 * 送った後にどの機器として出直すか (04bb:0526 または 3275:7020) は、基板の EEPROM が決める。
 * このため、機種名を持たない。受信機とカードリーダーは持たず、Init() は送信が済むと -ENODEV で終わる
 * (機器は再列挙し、warm の定義が改めて Init する)。
 * firmware は配布物に含まれない。利用者が fwtool (asv5211fw) で自分のドライバーから取り出して置く。
 */
class Asv5211LoaderDevice final : public DeviceBase {
public:
	Asv5211LoaderDevice(const std::wstring &path, const DeviceDefinition &definition,
			    std::uintptr_t index, ReceiverManager &receiver_manager);
	~Asv5211LoaderDevice() override;

	int Init() override;
	void Term() override;
	void SetAvailability(bool available) override;
	ReceiverBase *GetReceiver(int id) const override;

private:
	static int ControlCallback(void *context, u8 request_type, u8 request,
		u16 value, u16 index, void *buffer, u16 length);
	static void SleepCallback(void *context, unsigned int milliseconds);
	static u64 NowCallback(void *context);
	static void LogCallback(void *context, int level, const char *format, ...);

	int Control(u8 request_type, u8 request, u16 value, u16 index, void *buffer, u16 length);
	int LoadFirmware();

	struct asv5211_bridge bridge_ = {};
	std::vector<std::uint8_t> firmware_;
	std::atomic_bool available_{true};
	std::atomic_bool initialized_{false};
#if defined(_WIN32) || defined(_WIN64)
	HANDLE control_event_ = nullptr;
#endif
};

} // namespace px4
