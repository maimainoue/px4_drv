// device_factory.cpp

#include "device_factory.hpp"

#include <cwctype>

#include "px4_device.hpp"
#include "pxmlt_device.hpp"
#include "isdb2056_device.hpp"
#include "isdbt2071_device.hpp"
#include "t230c_device.hpp"
#include "siano_device.hpp"
#include "torne_device.hpp"
#include "xz_device.hpp"
#include "tbs5530_device.hpp"
#include "dt295_device.hpp"
#include "asv5211_loader_device.hpp"
#include "hz2w_device.hpp"
#include "ut100b_device.hpp"
#include "mactv_device.hpp"
#include "dth11_device.hpp"
#include "dt181_device.hpp"
#include "fz_device.hpp"
#if defined(__linux__) && defined(PX4_USERLAND)
#include "xcode_card_device.hpp"
#endif
#include "t2hybrid_device.hpp"
#include "fsusb2n_device.hpp"

namespace px4 {

namespace {

struct TypeEntry {
	DeviceType type;
	const wchar_t *name;
};

constexpr TypeEntry kTypes[] = {
	{ DeviceType::PX4, L"PX4" },
	{ DeviceType::PXMLT, L"PXMLT" },
	{ DeviceType::ISDB2056, L"ISDB2056" },
	{ DeviceType::ISDBT2071, L"ISDBT2071" },
	{ DeviceType::T230C, L"T230C" },
	{ DeviceType::SIANO, L"SIANO" },
	{ DeviceType::TORNE, L"TORNE" },
	{ DeviceType::XZ, L"XZ" },
	{ DeviceType::TBS5530, L"TBS5530" },
	{ DeviceType::DT295, L"DT295" },
	{ DeviceType::HZ2W, L"HZ2W" },
	{ DeviceType::ASV5211, L"ASV5211" },
	{ DeviceType::UT100B, L"UT100B" },
	{ DeviceType::MACTV, L"MACTV" },
	{ DeviceType::DTH11, L"DTH11" },
	{ DeviceType::DT181, L"DT181" },
	{ DeviceType::FZ, L"FZ" },
	{ DeviceType::XCODE_CARD, L"XCODE_CARD" },
	{ DeviceType::T2HYBRID, L"T2HYBRID" },
	{ DeviceType::FSUSB2N, L"FSUSB2N" },
};

template <typename T>
CreatedDevice Make(const std::wstring &path, const DeviceDefinition &definition,
	std::uintptr_t index, ReceiverManager &receiver_manager)
{
	CreatedDevice created;
	auto device = std::make_shared<T>(path, definition, index, receiver_manager);
	created.init_result = device->Init();
	if (!created.init_result) {
		created.has_card_reader = device->HasCardReader();
		created.device = std::move(device);
	}
	return created;
}

} // namespace

DeviceType ParseDeviceType(const std::wstring &name) noexcept
{
	for (const auto &entry : kTypes)
		if (name == entry.name)
			return entry.type;
	return DeviceType::UNKNOWN;
}

const wchar_t *DeviceTypeName(DeviceType type) noexcept
{
	for (const auto &entry : kTypes)
		if (type == entry.type)
			return entry.name;
	return L"UNKNOWN";
}

CreatedDevice CreateDevice(DeviceType type, const std::wstring &path,
	const DeviceDefinition &definition, std::uintptr_t index,
	ReceiverManager &receiver_manager)
{
	/* 機種追加時に型と DeviceType の対応をこの場で確認できるよう生成分岐を明示する。 */
	switch (type) {
	case DeviceType::PX4:
		return Make<Px4Device>(path, definition, index, receiver_manager);
	case DeviceType::PXMLT:
		return Make<PxMltDevice>(path, definition, index, receiver_manager);
	case DeviceType::ISDB2056:
		return Make<Isdb2056Device>(path, definition, index, receiver_manager);
	case DeviceType::ISDBT2071:
		return Make<Isdbt2071Device>(path, definition, index, receiver_manager);
	case DeviceType::T230C:
		return Make<T230CDevice>(path, definition, index, receiver_manager);
	case DeviceType::SIANO:
		/* 同じ USB ID の RIO 機能ごとに一受信機を登録する。 */
		return Make<SianoDevice>(path, definition, index, receiver_manager);
	case DeviceType::TORNE:
		return Make<TorneDevice>(path, definition, index, receiver_manager);
	case DeviceType::TBS5530:
		/* 地上波 1 受信機。ファームウェアは利用者が用意し、通電のたびに送る。 */
		return Make<Tbs5530Device>(path, definition, index, receiver_manager);
	case DeviceType::XZ:
		/* 地上波 1 受信機と内蔵カード。mAgicVISION ファームウェアを使わず、起動直後の機材だけが対象。 */
		return Make<XzDevice>(path, definition, index, receiver_manager);
	case DeviceType::DT295:
		/* Rev.01 と Rev.02 は USB ID だけが違い、同じクラスを使う。起動直後の機材だけが対象。 */
		return Make<Dt295Device>(path, definition, index, receiver_manager);
	case DeviceType::HZ2W:
		/* 内蔵カードリーダーだけ (受信機なし)。warm (04bb:0526) だけ。cold は ASV5211 の定義が firmware を送る。 */
		return Make<Hz2wDevice>(path, definition, index, receiver_manager);
	case DeviceType::ASV5211:
		/* cold (1738:5211) へ firmware を送って再列挙させるだけ。warm は機種ごとの定義 (HZ2W、UT100B) が開く。 */
		return Make<Asv5211LoaderDevice>(path, definition, index, receiver_manager);
	case DeviceType::UT100B:
		/* 地上波 1 受信機と内蔵カード。warm (3275:7020) だけ。cold は ASV5211 の定義が firmware を送る。 */
		return Make<Ut100bDevice>(path, definition, index, receiver_manager);
	case DeviceType::MACTV:
		/* 地上波 1 受信機と内蔵カード。warm (04bb:0523) だけ。cold は ASV5211 の定義が firmware を送る。 */
		return Make<MactvDevice>(path, definition, index, receiver_manager);
	case DeviceType::DTH11:
		/* 地上波 1 受信機。device モードだけ (この機体は raw モードを受け付けない)。資格情報は利用者の CoBDACom.dll から読む。 */
		return Make<Dth11Device>(path, definition, index, receiver_manager);
	case DeviceType::DT181:
		/* 地上波 1 受信機。段階 3 は device モードだけ。ファームウェアは利用者が fwtool で抽出した dt181.bin を使う。 */
		return Make<Dt181Device>(path, definition, index, receiver_manager);
	case DeviceType::FZ:
		/* 地上波 1 受信機と内蔵カード (提供は段階 4)。4 機種とも同じクラスを使う。ファームウェアは利用者が fwtool で抽出した 2 本を使う。 */
		return Make<FzDevice>(path, definition, index, receiver_manager);
	case DeviceType::XCODE_CARD:
#if defined(__linux__) && defined(PX4_USERLAND)
		/* VIXS XCode6 SoC内蔵のACAS/B-CASリーダー。Linuxユーザーランド版限定、Windows/macOSには存在しない。 */
		return Make<XcodeCardDevice>(path, definition, index, receiver_manager);
#else
		break;
#endif
	case DeviceType::T2HYBRID:
		/* ISDB-C 専用の 1 受信機。TS は isochronous 転送 (libusb と WinUSB)。 */
		return Make<T2hybridDevice>(path, definition, index, receiver_manager);
	case DeviceType::FSUSB2N:
		/* 地上波 (UHF 13〜62ch) 1 受信機と内蔵カード。EM2874 のブリッジ。 */
		return Make<Fsusb2nDevice>(path, definition, index, receiver_manager);
	default:
		break;
	}
	CreatedDevice created;
	created.init_result = -EINVAL;
	return created;
}

} // namespace px4
