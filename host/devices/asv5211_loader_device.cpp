// SPDX-License-Identifier: GPL-2.0-only

#include "asv5211_loader_device.hpp"

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <thread>

#if defined(__APPLE__) || defined(PX4_USERLAND)
#include <libusb.h>
#include <exe_path.h>
#endif
#if defined(_WIN32) || defined(_WIN64)
#include <windows.h>
#endif

#include "msg.h"
#include "util.hpp"

namespace px4 {
namespace {
	/* ファームウェアの送信は 4 KB 単位の転送で、機器側の書き込みを待つため長めに取る。 */
	constexpr unsigned int kFirmwareControlTimeoutMs = 3000;
}

Asv5211LoaderDevice::Asv5211LoaderDevice(const std::wstring &path, const DeviceDefinition &definition,
					 std::uintptr_t index, ReceiverManager &receiver_manager)
	: DeviceBase(path, definition, index, receiver_manager)
{
	/* firmware を送るだけのため、受信機は持てない (定義があると、TS が来ない受信機が選局できてしまう)。 */
	if (!definition.receivers.empty())
		throw DeviceError("ASV5211: the firmware loader must not define a receiver.");
	const auto vendor = static_cast<unsigned long>(
		std::wcstoul(definition.configs.Get(L"VendorId", L"0").c_str(), nullptr, 0));
	const auto product = static_cast<unsigned long>(
		std::wcstoul(definition.configs.Get(L"ProductId", L"0").c_str(), nullptr, 0));
	/* warm の ID の定義を受け入れると、動作中の機器へ firmware を送ってしまう。 */
	if (vendor != ASV5211_USB_VENDOR_COLD || product != ASV5211_USB_PRODUCT_COLD)
		throw DeviceError("ASV5211: the firmware loader accepts only the cold USB ID (1738:5211).");
}

Asv5211LoaderDevice::~Asv5211LoaderDevice()
{
	Term();
}

int Asv5211LoaderDevice::ControlCallback(void *context, u8 request_type, u8 request,
					 u16 value, u16 index, void *buffer, u16 length)
{
	return static_cast<Asv5211LoaderDevice *>(context)->Control(request_type, request, value, index, buffer, length);
}

void Asv5211LoaderDevice::SleepCallback(void *, unsigned int milliseconds)
{
	std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

u64 Asv5211LoaderDevice::NowCallback(void *)
{
	return static_cast<u64>(std::chrono::duration_cast<std::chrono::milliseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count());
}

void Asv5211LoaderDevice::LogCallback(void *context, int level, const char *format, ...)
{
	auto *device = static_cast<Asv5211LoaderDevice *>(context);
	char text[256];
	va_list args;
	va_start(args, format);
	std::vsnprintf(text, sizeof(text), format, args);
	va_end(args);
	if (level <= ASV5211_LOG_ERR)
		msg_err("ASV5211 %s: %s\n", device->dev_.device_name, text);
	else if (level == ASV5211_LOG_INFO)
		msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE, "ASV5211 %s: %s\n", device->dev_.device_name, text);
	else
		msg_log_at(PX4_LOG_DEBUG, PX4_LOG_CAT_DEVICE, "ASV5211 %s: %s\n", device->dev_.device_name, text);
}

int Asv5211LoaderDevice::Control(u8 request_type, u8 request, u16 value, u16 index, void *buffer, u16 length)
{
	if (!available_)
		return -ENODEV;
	if (length && !buffer)
		return -EINVAL;
	const unsigned int timeout = kFirmwareControlTimeoutMs;
#if defined(__APPLE__) || defined(PX4_USERLAND)
	const int ret = libusb_control_transfer(usb_dev_.handle, request_type, request,
		value, index, static_cast<unsigned char *>(buffer), length, timeout);
	if (ret < 0) {
		if (ret == LIBUSB_ERROR_TIMEOUT)
			return -ETIMEDOUT;
		if (ret == LIBUSB_ERROR_NO_DEVICE)
			return -ENODEV;
		if (ret == LIBUSB_ERROR_PIPE)
			return -EPIPE;
		return -EIO;
	}
	return ret;
#else
	if (!control_event_ || !ResetEvent(control_event_))
		return -EIO;
	WINUSB_SETUP_PACKET setup = {};
	setup.RequestType = request_type;
	setup.Request = request;
	setup.Value = value;
	setup.Index = index;
	setup.Length = length;
	ULONG transferred = 0;
	OVERLAPPED overlapped = {};
	overlapped.hEvent = control_event_;
	if (!WinUsb_ControlTransfer(usb_dev_.winusb, setup, static_cast<PUCHAR>(buffer),
				    length, &transferred, &overlapped)) {
		DWORD error = GetLastError();
		if (error == ERROR_IO_PENDING) {
			const DWORD wait = WaitForSingleObject(overlapped.hEvent, timeout);
			if (wait == WAIT_TIMEOUT) {
				/* 転送を取り消し、完了するまで OVERLAPPED を保持する。 */
				if (!CancelIoEx(usb_dev_.dev, &overlapped) && GetLastError() != ERROR_NOT_FOUND)
					msg_warn("ASV5211: USB 制御転送の timeout 後、キャンセル完了を待っています\n");
				WaitForSingleObject(overlapped.hEvent, INFINITE);
				return -ETIMEDOUT;
			}
			if (wait != WAIT_OBJECT_0) {
				CancelIoEx(usb_dev_.dev, &overlapped);
				WaitForSingleObject(overlapped.hEvent, INFINITE);
				return -EIO;
			}
			if (!GetOverlappedResult(usb_dev_.dev, &overlapped, &transferred, FALSE))
				error = GetLastError();
			else
				error = ERROR_SUCCESS;
		}
		if (error == ERROR_SUCCESS)
			return static_cast<int>(transferred);
		if (error == ERROR_SEM_TIMEOUT)
			return -ETIMEDOUT;
		/* ファームウェアの送信後の再列挙で、機材が切断された扱いになる。 */
		if (error == ERROR_DEVICE_NOT_CONNECTED || error == ERROR_NO_SUCH_DEVICE ||
		    error == ERROR_FILE_NOT_FOUND || error == ERROR_INVALID_HANDLE)
			return -ENODEV;
		if (error == ERROR_OPERATION_ABORTED)
			return -ECANCELED;
		return -EIO;
	}
	return static_cast<int>(transferred);
#endif
}

/*
 * ファームウェアのファイルは利用者が用意する。設定の相対パスは実行ファイルの場所を基準にする。
 * 送信が済むと機器は約 4 秒後に再列挙し、新しい USB ID (04bb:0526 または 3275:7020) のデバイスとして改めて Init される。
 */
int Asv5211LoaderDevice::LoadFirmware()
{
	std::filesystem::path file(device_def_.configs.Get(L"Asv5211Firmware", L"asv5211-firmware.bin"));
	if (file.is_relative()) {
#if defined(__APPLE__) || defined(PX4_USERLAND)
		char exe_path[4096];
		if (px4::GetExecutablePath(exe_path, sizeof(exe_path)))
			file = std::filesystem::path(exe_path).parent_path() / file;
#elif defined(_WIN32) || defined(_WIN64)
		wchar_t exe_path[32768];
		const DWORD exe_len = GetModuleFileNameW(nullptr, exe_path, 32768);
		if (exe_len && exe_len < 32768)
			file = std::filesystem::path(exe_path).parent_path() / file;
#endif
	}
	std::ifstream stream(file, std::ios::binary);
	if (!stream) {
		msg_err("ASV5211: firmware file not found: %s (extract it with fwtool/asv5211fw)\n", file.string().c_str());
		return -ENOENT;
	}
	firmware_.assign(std::istreambuf_iterator<char>(stream), {});
	if (firmware_.size() != ASV5211_FIRMWARE_SIZE) {
		msg_err("ASV5211: unexpected firmware size %zu (expected %d)\n", firmware_.size(), ASV5211_FIRMWARE_SIZE);
		return -EINVAL;
	}
	/* 起動アドレスは firmware の版で決まる。主の版は 0x5583。別の版を使うときだけ設定で変える。 */
	const unsigned long boot = std::wcstoul(device_def_.configs.Get(L"Asv5211BootIndex", L"0x5583").c_str(), nullptr, 0);
	if (!boot || boot > 0xffff)
		return -EINVAL;
	const int ret = asv5211_fw_load(&bridge_, firmware_.data(), firmware_.size(), static_cast<u16>(boot));
	if (ret < 0) {
		/* 途中の転送の失敗は、再列挙とは区別して元のエラーを返す。 */
		msg_err("ASV5211: firmware transfer failed: %d\n", ret);
		return ret;
	}
	/* 全て成功したか、最後の転送の直後に機器が切り離された (ASV5211_FW_REENUMERATING)。どちらも warm の到着を待つ。 */
	msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE, "ASV5211: firmware sent, waiting for re-enumeration\n");
	return -ENODEV;
}

int Asv5211LoaderDevice::Init()
{
	if (initialized_)
		return -EALREADY;
#if defined(_WIN32) || defined(_WIN64)
	if (!control_event_) {
		control_event_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
		if (!control_event_)
			return -EIO;
	}
#endif
	static const struct asv5211_ops ops = {
		&Asv5211LoaderDevice::ControlCallback,
		&Asv5211LoaderDevice::SleepCallback,
		&Asv5211LoaderDevice::NowCallback,
		&Asv5211LoaderDevice::LogCallback,
	};
	asv5211_bridge_init(&bridge_, &ops, this);
	/* 成功しても -ENODEV で終わるため、initialized_ は立てない (送信は 1 回だけで、保持する状態がない)。 */
	return LoadFirmware();
}

void Asv5211LoaderDevice::Term()
{
	available_ = false;
	initialized_ = false;
#if defined(_WIN32) || defined(_WIN64)
	if (control_event_) {
		CloseHandle(control_event_);
		control_event_ = nullptr;
	}
#endif
}

void Asv5211LoaderDevice::SetAvailability(bool available)
{
	available_ = available;
}

ReceiverBase *Asv5211LoaderDevice::GetReceiver(int) const
{
	throw std::out_of_range("ASV5211 firmware loader has no receiver");
}

} // namespace px4
