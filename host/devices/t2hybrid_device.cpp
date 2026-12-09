// SPDX-License-Identifier: GPL-2.0-only

#include "t2hybrid_device.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <new>
#include <stdexcept>
#include <thread>
#include <vector>

#if defined(__APPLE__) || defined(PX4_USERLAND)
#include <libusb.h>
#include <exe_path.h>
#elif defined(_WIN32) || defined(_WIN64)
#include <windows.h>
#endif

#include "msg.h"
#include "util.hpp"

namespace px4 {
namespace {
	constexpr unsigned int kControlTimeoutMs = 1000;
	/* 制御転送の取り消し後に、完了を待つ最長の時間 */
	constexpr unsigned int kControlCancelWaitMs = 1000;
	/* 選局に使う周波数 (kHz) の範囲。公式と標準の cx231xx の双方で、これより外は受信できない。 */
	constexpr std::uint32_t kMinFreqKhz = 93000;
	constexpr std::uint32_t kMaxFreqKhz = 773000;
	/* 1 回の選局全体の期限の下限 (冷えた状態の開始は、チューナーの初期化と校正を含み、最長で約 3 秒かかる) */
	constexpr unsigned int kColdTuneMinTimeoutMs = 8000;
	/*
	 * チューナーの IMR (レジスタ 0x08、0x09 の下位 6 ビット)。公式の採取では周波数帯と実行ごとに値が違い、
	 * 対応は確認できていない。初期化の途中の値と最初の選局の値は、採取で最も多かった組を使う。
	 */
	constexpr std::uint8_t kInitImrGain = 0x22;
	constexpr std::uint8_t kInitImrPhase = 0x00;
	constexpr std::uint8_t kTuneImrGain = 0x23;
	constexpr std::uint8_t kTuneImrPhase = 0x21;

	std::uint64_t SteadyMs(std::chrono::steady_clock::time_point t)
	{
		return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
			t.time_since_epoch()).count());
	}

	/* 復調器のファームウェアを読む。相対パスは、実行ファイルのあるディレクトリから探し、無ければ /lib/firmware を探す。 */
	bool LoadFirmware(const std::wstring &configured, std::vector<std::uint8_t> &data, std::string &error)
	{
		std::vector<std::filesystem::path> candidates;
		std::filesystem::path path(configured);
		if (path.is_absolute()) {
			candidates.push_back(path);
		} else {
#if defined(__APPLE__) || defined(PX4_USERLAND)
			char exe_path[4096];
			if (px4::GetExecutablePath(exe_path, sizeof(exe_path)))
				candidates.push_back(std::filesystem::path(exe_path).parent_path() / path);
			candidates.push_back(std::filesystem::path("/lib/firmware") / path);
#else
			wchar_t exe_path[32768];
			const DWORD exe_len = GetModuleFileNameW(nullptr, exe_path, 32768);
			if (exe_len && exe_len < 32768)
				candidates.push_back(std::filesystem::path(exe_path).parent_path() / path);
#endif
			candidates.push_back(path);
		}
		for (const auto &candidate : candidates) {
			std::ifstream file(candidate, std::ios::binary);
			if (!file)
				continue;
			data.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
			if (data.empty()) {
				error = "empty firmware file: " + candidate.string();
				return false;
			}
			return true;
		}
		error = "firmware file not found: " + path.string();
		return false;
	}
}

class T2hybridDevice::Receiver final : public ReceiverBase {
public:
	explicit Receiver(T2hybridDevice &parent) : ReceiverBase(0), parent_(parent) {}
	~Receiver() override;
	int Open() override;
	void Close() override;
	int CheckLock(bool &locked) override;
	int SetLnbVoltage(std::int32_t voltage) override;
	int SetCapture(bool capture) override;
	int ReadStat(command::StatType type, std::int32_t &value) override;

protected:
	bool TuneOverride(std::uint32_t timeout, bool &result) override;
	int PrepareTune() override;
	int SetFrequency() override;
	int SetStreamId() override;

private:
	T2hybridDevice &parent_;
};

T2hybridDevice::T2hybridDevice(const std::wstring &path, const DeviceDefinition &definition,
			       std::uintptr_t index, ReceiverManager &receiver_manager)
	: DeviceBase(path, definition, index, receiver_manager)
{
	if (definition.receivers.size() != 1 || definition.receivers[0].index != 0 ||
	    definition.receivers[0].systems != SystemType::ISDB_C)
		throw DeviceError("T2hybrid requires exactly one ISDB-C receiver.");
	const auto vendor = static_cast<unsigned long>(
		std::wcstoul(definition.configs.Get(L"VendorId", L"0").c_str(), nullptr, 0));
	const auto product = static_cast<unsigned long>(
		std::wcstoul(definition.configs.Get(L"ProductId", L"0").c_str(), nullptr, 0));
	if (vendor != CX23102_USB_VENDOR || product != CX23102_USB_PRODUCT_T2HYBRID)
		throw DeviceError("T2hybrid: unexpected USB ID in the device definition.");
}

T2hybridDevice::~T2hybridDevice()
{
	Term();
}

int T2hybridDevice::ControlCallback(void *context, u8 request_type, u8 request, u16 value, u16 index,
				    void *buffer, u16 length, u32 timeout_ms)
{
	return static_cast<T2hybridDevice *>(context)->Control(request_type, request, value, index, buffer, length,
							       timeout_ms);
}

void T2hybridDevice::SleepCallback(void *, unsigned int milliseconds)
{
	std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

u64 T2hybridDevice::NowCallback(void *)
{
	return SteadyMs(std::chrono::steady_clock::now());
}

int T2hybridDevice::Control(u8 request_type, u8 request, u16 value, u16 index, void *buffer, u16 length,
			    u32 timeout_ms)
{
	if (!available_)
		return -ENODEV;
	if (length && !buffer)
		return -EINVAL;
#if defined(__APPLE__) || defined(PX4_USERLAND)
	const int ret = libusb_control_transfer(usb_dev_.handle, request_type, request, value, index,
						static_cast<unsigned char *>(buffer), length, timeout_ms);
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
	/* 複合デバイスのうち、WinUSB が割り当てられたインターフェースのハンドルで、機器宛ての制御転送を送る。 */
	if (!control_event_ || !ResetEvent(control_event_))
		return -EIO;
	WINUSB_SETUP_PACKET setup = {};
	setup.RequestType = request_type;
	setup.Request = request;
	setup.Value = value;
	setup.Index = index;
	setup.Length = length;
	ULONG transferred = 0;
	/*
	 * 取り消しが完了しないドライバーでは、要求の完了までカーネルが OVERLAPPED と転送バッファーを参照し続ける。
	 * 呼び出しの戻りでスタックと呼び出し側のバッファーが無効になるため、これらはヒープの一時領域に置き、
	 * 完了を確認できないときだけ解放せずに残す。
	 */
	struct PendingControl {
		OVERLAPPED overlapped = {};
		std::vector<UCHAR> buffer;
	};
	auto pending = std::make_unique<PendingControl>();
	pending->buffer.assign(buffer ? static_cast<const UCHAR *>(buffer) : nullptr,
			       buffer ? static_cast<const UCHAR *>(buffer) + length : nullptr);
	OVERLAPPED &overlapped = pending->overlapped;
	overlapped.hEvent = control_event_;
	if (!WinUsb_ControlTransfer(usb_dev_.winusb, setup, length ? pending->buffer.data() : nullptr, length,
				    &transferred, &overlapped)) {
		DWORD error = GetLastError();
		if (error == ERROR_IO_PENDING) {
			const DWORD wait = WaitForSingleObject(overlapped.hEvent, timeout_ms);
			if (wait != WAIT_OBJECT_0) {
				/*
				 * 取り消しは完了を保証しない。待ちに期限を設け、期限内に完了しないときは機器を使用不能として
				 * 制御のロックを手放す。要求が残るため、一時領域と制御用イベントは解放しない。
				 */
				CancelIoEx(usb_dev_.dev, &overlapped);
				if (WaitForSingleObject(overlapped.hEvent, kControlCancelWaitMs) != WAIT_OBJECT_0) {
					msg_err("T2hybrid: control transfer did not complete after cancellation; device marked unavailable\n");
					available_ = false;
					(void)pending.release();
					control_event_ = nullptr;
					return -ETIMEDOUT;
				}
				return wait == WAIT_TIMEOUT ? -ETIMEDOUT : -EIO;
			}
			error = GetOverlappedResult(usb_dev_.dev, &overlapped, &transferred, FALSE) ? ERROR_SUCCESS
												       : GetLastError();
		}
		if (error == ERROR_SUCCESS && length && buffer && (request_type & 0x80))
			memcpy(buffer, pending->buffer.data(), (std::min<size_t>)(transferred, length));
		if (error == ERROR_SUCCESS)
			return static_cast<int>(transferred);
		if (error == ERROR_SEM_TIMEOUT)
			return -ETIMEDOUT;
		if (error == ERROR_DEVICE_NOT_CONNECTED || error == ERROR_GEN_FAILURE || error == ERROR_NO_SUCH_DEVICE ||
		    error == ERROR_FILE_NOT_FOUND)
			return -ENODEV;
		msg_err("T2hybrid: control transfer failed: request_type=0x%02x request=0x%02x value=0x%04x index=0x%04x error=%lu\n",
			request_type, request, value, index, static_cast<unsigned long>(error));
		return -EIO;
	}
	if (length && buffer && (request_type & 0x80))
		memcpy(buffer, pending->buffer.data(), (std::min<size_t>)(transferred, length));
	return static_cast<int>(transferred);
#endif
}

/* TS のインターフェースの代替設定を切り替える (Windows は、WinUSB が割り当てられたインターフェースのハンドルで行う)。 */
int T2hybridDevice::SetAltSetting(int alt)
{
#if defined(__APPLE__) || defined(PX4_USERLAND)
	const int ret = libusb_set_interface_alt_setting(usb_dev_.handle, CX23102_TS_INTERFACE, alt);
	if (ret < 0)
		return ret == LIBUSB_ERROR_NO_DEVICE ? -ENODEV : -EIO;
	return 0;
#else
	if (!WinUsb_SetCurrentAlternateSetting(ts_interface_, static_cast<UCHAR>(alt))) {
		const DWORD error = GetLastError();
		return (error == ERROR_DEVICE_NOT_CONNECTED || error == ERROR_NO_SUCH_DEVICE) ? -ENODEV : -EIO;
	}
	return 0;
#endif
}

int T2hybridDevice::NoteResult(int ret)
{
	if (ret == -ENODEV)
		available_ = false;
	return ret;
}

void T2hybridDevice::SetCoreDeadline(std::chrono::steady_clock::time_point deadline)
{
	t2hybrid_set_deadline(&core_, deadline == (std::chrono::steady_clock::time_point::max)()
					      ? ~static_cast<u64>(0) : SteadyMs(deadline));
}

int T2hybridDevice::Init()
{
	std::lock_guard<std::recursive_mutex> lock(mutex_);
	if (initialized_)
		return -EALREADY;
	const auto &config = device_def_.configs;
	const unsigned int packets = util::wtoui(config.Get(L"ReceiverMaxPackets", L"16384"));
	max_urbs_ = util::wtoui(config.Get(L"T2hybridMaxUrbs", L"4"));
	if (!packets || packets > (std::numeric_limits<std::uint32_t>::max)() / 188U || max_urbs_ < 2 || max_urbs_ > 64)
		return -EINVAL;
	receiver_packets_ = packets;

	std::vector<std::uint8_t> firmware;
	std::string error;
	if (!LoadFirmware(config.Get(L"Mn88473Firmware", L"dvb-demod-mn88473-01.fw"), firmware, error)) {
		msg_err("T2hybrid: %s\n", error.c_str());
		return -ENOENT;
	}

#if defined(__APPLE__) || defined(PX4_USERLAND)
	/* インターフェース 2 (TS の isochronous エンドポイント) を取る。制御転送は、インターフェースに依らず、機器の全体で送れる。 */
	libusb_set_auto_detach_kernel_driver(usb_dev_.handle, 1);
	int usb_ret = libusb_claim_interface(usb_dev_.handle, CX23102_TS_INTERFACE);
	if (usb_ret < 0) {
		msg_err("T2hybrid: libusb_claim_interface(%d) failed: %s\n", CX23102_TS_INTERFACE, libusb_strerror(usb_ret));
		return -EBUSY;
	}
	interface_claimed_ = true;
#else
	/*
	 * Windows は、INF が複合デバイスの全体へ WinUSB を割り当てる (UT100B と同じ)。開いたハンドルはインターフェース 0
	 * (リモコン) で、TS のインターフェース 2 は、関連インターフェースの 1 番 (インターフェース 1 が 0 番) から得る。
	 * 制御転送は、機器宛てなので、開いたハンドルで送る。
	 */
	control_event_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
	if (!control_event_)
		return -EIO;
	if (!WinUsb_GetAssociatedInterface(usb_dev_.winusb, CX23102_TS_INTERFACE - 1, &ts_interface_)) {
		msg_err("T2hybrid: WinUsb_GetAssociatedInterface(%d) failed: %lu\n", CX23102_TS_INTERFACE - 1,
			static_cast<unsigned long>(GetLastError()));
		return -ENODEV;
	}
	stream_usb_dev_ = usb_dev_;
	stream_usb_dev_.winusb = ts_interface_;
#endif
	/* 代替設定 0 を確立できない機器は、TS の経路が使えない。受信機として登録しない。 */
	{
		const int alt_ret = SetAltSetting(0);
		if (alt_ret) {
			msg_err("T2hybrid: setting alternate setting 0 failed: %d\n", alt_ret);
			return NoteResult(alt_ret);
		}
	}

	static const struct t2hybrid_ops ops = {
		&T2hybridDevice::ControlCallback,
		&T2hybridDevice::SleepCallback,
		&T2hybridDevice::NowCallback,
		nullptr,
	};
	t2hybrid_init(&core_, &ops, this, kControlTimeoutMs);
	SetCoreDeadline(std::chrono::steady_clock::now() + std::chrono::milliseconds(kColdTuneMinTimeoutMs));
	int ret = t2hybrid_load_demod_firmware(&core_, firmware.data(), firmware.size());
	SetCoreDeadline((std::chrono::steady_clock::time_point::max)());
	if (ret) {
		msg_err("T2hybrid: demodulator initialization failed: %d\n", ret);
		return NoteResult(ret);
	}
	if (t230c_ts_sync_init(&sync_, sync_buffer_, sizeof(sync_buffer_)))
		return -EINVAL;

	stream_bus_.dev = &dev_;
	stream_bus_.type = ITEDTV_BUS_USB;
#if defined(__APPLE__) || defined(PX4_USERLAND)
	stream_bus_.usb.dev = &usb_dev_;
#else
	/* isochronous の読み出しは、TS のインターフェース (関連インターフェース) のハンドルで行う。 */
	stream_bus_.usb.dev = &stream_usb_dev_;
#endif
	stream_bus_.usb.ctrl_timeout = kControlTimeoutMs;
	stream_bus_.usb.streaming.endpoint = CX23102_TS_ENDPOINT;
	stream_bus_.usb.streaming.urb_num = max_urbs_;
	stream_bus_.usb.streaming.iso_packets = CX23102_TS_ISO_PACKETS_PER_URB;
	stream_bus_.usb.streaming.iso_packet_size = CX23102_TS_ISO_PACKET_SIZE;
	stream_bus_.usb.streaming.iso_gap_handler = IsoGapHandler;
	stream_bus_.usb.streaming.fail_on_error = true;
	ret = itedtv_bus_init(&stream_bus_);
	if (ret)
		return ret;
	bus_initialized_ = true;

	try {
		receiver_.reset(new Receiver(*this));
		buffer_ = receiver_->GetStreamBuffer();
	} catch (const std::bad_alloc &) {
		return -ENOMEM;
	}
	const auto &definition = device_def_.receivers.front();
	command::ReceiverInfo info = {};
	wcscpy_s(info.device_name, device_def_.name.c_str());
	info.device_guid = device_def_.guid;
	wcscpy_s(info.receiver_name, definition.name.c_str());
	info.receiver_guid = definition.guid;
	info.systems = definition.systems;
	info.index = definition.index;
	if (!receiver_manager_.Register(info, receiver_.get()))
		return -EEXIST;
	initialized_ = true;
	msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE, "T2hybrid ready: host_index=%s\n", dev_.device_name);
	return 0;
}

void T2hybridDevice::Term()
{
	if (initialized_.exchange(false) && receiver_)
		receiver_manager_.Unregister(receiver_.get());
	std::shared_ptr<ReceiverBase::StreamBuffer> failed_buffer;
	std::unique_ptr<Receiver> receiver;
	{
		std::lock_guard<std::recursive_mutex> lock(mutex_);
		StopUsbStream();
		if (buffer_started_ && buffer_)
			buffer_->Stop();
		buffer_started_ = false;
		receiver_open_ = false;
		failed_buffer = buffer_;
	}
	if (failed_buffer)
		failed_buffer->NotifyStreamFailure();
	available_ = false;
	t2hybrid_set_available(&core_, false);
	{
		std::lock_guard<std::recursive_mutex> lock(mutex_);
		if (bus_initialized_) {
			itedtv_bus_term(&stream_bus_);
			bus_initialized_ = false;
		}
#if defined(__APPLE__) || defined(PX4_USERLAND)
		if (interface_claimed_) {
			libusb_release_interface(usb_dev_.handle, CX23102_TS_INTERFACE);
			interface_claimed_ = false;
		}
#else
		if (ts_interface_) {
			WinUsb_Free(ts_interface_);
			ts_interface_ = nullptr;
		}
		if (control_event_) {
			CloseHandle(control_event_);
			control_event_ = nullptr;
		}
#endif
		/* 受信機の破棄は、クライアントの Close() を待つため、機材のロックを解いてから行う。 */
		receiver = std::move(receiver_);
		buffer_.reset();
	}
	receiver.reset();
}

void T2hybridDevice::SetAvailability(bool available)
{
	std::shared_ptr<ReceiverBase::StreamBuffer> failed_buffer;
	{
		std::lock_guard<std::recursive_mutex> lock(mutex_);
		available_ = available;
		if (!available) {
			t2hybrid_set_available(&core_, false);
			failed_buffer = buffer_;
		}
	}
	if (failed_buffer)
		failed_buffer->NotifyStreamFailure();
}

ReceiverBase *T2hybridDevice::GetReceiver(int id) const
{
	if (id != 0)
		throw std::out_of_range("receiver id out of range");
	return receiver_.get();
}

void T2hybridDevice::EmitPacket(void *context, const t230c_ts_u8 *packet)
{
	auto &device = *static_cast<T2hybridDevice *>(context);
	std::size_t length = T230C_TS_PACKET_SIZE;
	device.buffer_->Write(packet, length);
}

/* 異常な ISO パケットを捨てた位置。前後は連続しないため、同期層の端数を捨てて、次の境界から同期し直す。 */
void T2hybridDevice::IsoGapHandler(void *context)
{
	auto &device = *static_cast<T2hybridDevice *>(context);
	t230c_ts_sync_reset(&device.sync_);
}

int T2hybridDevice::StreamHandler(void *context, void *data, std::uint32_t size)
{
	auto &device = *static_cast<T2hybridDevice *>(context);
	if (!data) {
		device.stream_failed_ = true;
		device.buffer_->NotifyStreamFailure();
		return 0;
	}
	/* 1 回の転送は、188 バイトの境界と一致するとは限らない。端数は同期層が次の転送へ持ち越す。 */
	t230c_ts_sync_push(&device.sync_, static_cast<const t230c_ts_u8 *>(data), size, EmitPacket, &device);
	device.buffer_->NotifyWrite();
	return 0;
}

/* 代替設定を 4 にして、ストリームのレジスタを設定してから、転送を出す。呼び出し側は mutex_ を持つ。 */
int T2hybridDevice::StartUsbStream()
{
	if (!available_ || !bus_initialized_ || !started_)
		return -ENODEV;
	if (streaming_)
		return stream_failed_ ? -EIO : 0;
	stream_failed_ = false;
	int alt_ret = SetAltSetting(CX23102_TS_ALT_OFFICIAL);
	if (alt_ret)
		return NoteResult(alt_ret);
	int ret = NoteResult(cx23102_ts_start(&core_.bridge));
	if (!ret) {
		t230c_ts_sync_reset(&sync_);
		ret = itedtv_bus_start_streaming(&stream_bus_, StreamHandler, this);
	}
	if (ret) {
		if (available_)
			SetAltSetting(0);
		return ret;
	}
	streaming_ = true;
	return 0;
}

/* 読み出しを止め、代替設定を 0 へ戻す。切断の後は、機器へ書かない。 */
int T2hybridDevice::StopUsbStream()
{
	int ret = 0;
	if (bus_initialized_ && streaming_)
		ret = itedtv_bus_stop_streaming(&stream_bus_);
	const bool was_streaming = streaming_;
	streaming_ = false;
	if (was_streaming && available_) {
		const int alt_ret = SetAltSetting(0);
		if (alt_ret && !ret)
			ret = NoteResult(alt_ret);
	}
	t230c_ts_sync_reset(&sync_);
	return ret;
}

/* ---- 受信機 ---- */

/*
 * クライアントの接続は、機材の抜去の後にも、受信機の Close() を呼ぶ。Close() が戻るまで受信機を破棄しないと、
 * 破棄済みのオブジェクトの仮想関数を呼ぶ。他の機種の受信機と同じ契約。
 */
T2hybridDevice::Receiver::~Receiver()
{
	std::unique_lock<std::recursive_mutex> lock(parent_.mutex_);
	parent_.close_cond_.wait(lock, [this] { return !parent_.client_open_; });
}

int T2hybridDevice::Receiver::Open()
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	if (!parent_.available_ || !parent_.initialized_)
		return -ENODEV;
	if (parent_.receiver_open_)
		return -EALREADY;
	parent_.receiver_open_ = true;
	parent_.client_open_ = true;
	return 0;
}

void T2hybridDevice::Receiver::Close()
{
	SetCapture(false);
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	parent_.receiver_open_ = false;
	parent_.client_open_ = false;
	parent_.close_cond_.notify_all();
}

/* CATV 専用機に LNB 給電機能はなく、OFF のみ受け付ける。 */
int T2hybridDevice::Receiver::SetLnbVoltage(std::int32_t voltage)
{
	return voltage == 0 ? 0 : -ENOSYS;
}

int T2hybridDevice::Receiver::SetStreamId()
{
	return -ENOSYS;
}

int T2hybridDevice::Receiver::PrepareTune()
{
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	/* ISDB-C だけ。J.83 Annex B は対象外 (設計メモの「対象外」)。 */
	if (params_.system != SystemType::ISDB_C)
		return -ENOSYS;
	if (params_.bandwidth && params_.bandwidth != 6)
		return -EINVAL;
	if (params_.freq < kMinFreqKhz || params_.freq > kMaxFreqKhz)
		return -EINVAL;
	return 0;
}

/* 前のチャンネルの TS と端数を破棄してから選局する。 */
int T2hybridDevice::Receiver::SetFrequency()
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	int ret = parent_.StopUsbStream();
	if (ret)
		return ret;
	if (!stream_buf_->Purge(parent_.deadline_))
		return -EIO;
	/* ISDB-C は TSMF の分離を通す。ヘッダーのない搬送波は TS0 の指定でそのまま出力する。 */
	if (!stream_buf_->StartTsmf(params_.tsmf_stream, false, 0))
		return -ENOMEM;
	parent_.SetCoreDeadline(parent_.deadline_);
	if (!parent_.started_) {
		ret = t2hybrid_start(&parent_.core_, params_.freq, kInitImrGain, kInitImrPhase, kTuneImrGain,
				     kTuneImrPhase);
		parent_.started_ = !ret;
	} else {
		ret = t2hybrid_tune(&parent_.core_, params_.freq);
	}
	parent_.SetCoreDeadline((std::chrono::steady_clock::time_point::max)());
	/* 選局の途中で失敗すると、チューナーの状態が分からない。次の選局は、初期化から始める。 */
	if (ret)
		parent_.started_ = false;
	return parent_.NoteResult(ret);
}

/* ロックを確認し、受信中のクライアントがいるときは、ロックの後で USB の受信を始める。 */
int T2hybridDevice::Receiver::CheckLock(bool &locked)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	locked = false;
	if (!parent_.available_ || !parent_.receiver_open_ || !parent_.started_)
		return -ENODEV;
	/* 選局 (SetFrequency) の終了で共通層の期限を無期限へ戻しているため、ロックの読み出しと、ロック後の
	 * 受信開始の制御転送も、選局の絶対期限の内で終える。選局の外 (deadline_ が無期限) では、従来どおり。 */
	parent_.SetCoreDeadline(parent_.deadline_);
	int ret = parent_.NoteResult(t2hybrid_read_lock(&parent_.core_, &locked));
	if (!ret && locked && parent_.buffer_started_)
		ret = parent_.StartUsbStream();
	parent_.SetCoreDeadline((std::chrono::steady_clock::time_point::max)());
	return ret;
}

int T2hybridDevice::Receiver::SetCapture(bool capture)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	if (!capture) {
		const int ret = parent_.StopUsbStream();
		stream_buf_->Stop();
		parent_.buffer_started_ = false;
		return ret;
	}
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	if (!parent_.buffer_started_) {
		if (!stream_buf_->Alloc(static_cast<std::size_t>(188) * parent_.receiver_packets_))
			return -ENOMEM;
		stream_buf_->Start();
		parent_.buffer_started_ = true;
	}
	/* 選局の前は、機器の準備が済んでいない。ロックの確認 (CheckLock) が、選局の後に受信を始める。 */
	if (!parent_.started_)
		return 0;
	const int ret = parent_.StartUsbStream();
	if (ret) {
		stream_buf_->Stop();
		parent_.buffer_started_ = false;
	}
	return ret;
}

/* C/N は、ロック中だけ有効 (0.001 dB 単位)。ISDB-C のロールオフで成り立つかは未確認の暫定値で、表示用。 */
int T2hybridDevice::Receiver::ReadStat(command::StatType type, std::int32_t &value)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	if (type != command::StatType::CNR)
		return -ENOSYS;
	if (!parent_.available_ || !parent_.receiver_open_ || !parent_.started_)
		return -ENODEV;
	bool locked = false;
	int ret = parent_.NoteResult(t2hybrid_read_lock(&parent_.core_, &locked));
	if (ret)
		return ret;
	if (!locked)
		return -EAGAIN;
	s32 cnr = 0;
	ret = parent_.NoteResult(t2hybrid_read_cnr(&parent_.core_, &cnr));
	if (!ret)
		value = cnr;
	return ret;
}

/* 要求の開始から、選局、ロック確認、TSMF の判定まで、同じ期限を使う。 */
bool T2hybridDevice::Receiver::TuneOverride(std::uint32_t timeout, bool &result)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	result = false;
	const auto start = std::chrono::steady_clock::now();
	/* 冷えた状態の最初の選局は、初期化と校正を含むため、要求の期限が短くても、下限まで延ばす。 */
	const unsigned int effective = parent_.started_ ? timeout : (std::max)(timeout, kColdTuneMinTimeoutMs);
	parent_.deadline_ = start + std::chrono::milliseconds(effective);
	const std::uint64_t tune_start_ms = msg_now_ms();
	int ret = PrepareTune();
	if (!ret)
		ret = SetFrequency();
	const std::uint64_t freq_done_ms = msg_now_ms();
	bool locked = false;
	while (!ret && std::chrono::steady_clock::now() < parent_.deadline_) {
		ret = CheckLock(locked);
		if (ret || locked)
			break;
		const auto remaining = parent_.deadline_ - std::chrono::steady_clock::now();
		if (remaining > std::chrono::steady_clock::duration::zero())
			std::this_thread::sleep_for((std::min)(remaining,
				std::chrono::duration_cast<std::chrono::steady_clock::duration>(
					std::chrono::milliseconds(20))));
	}
	if (!ret && !locked)
		ret = -ETIMEDOUT;
	result = !ret && locked;
	if (result) {
		/* ロックより前に届いた TS で判断しないよう、ロック後に TSMF の解析をやり直し、
		 * 指定した TS が見つかるか、ないと分かるまで同じ期限で待つ (T230C の受信機と同じ流れ)。 */
		/* 前の搬送波の TS を捨てられなかったときは、新しい TSMF を見つけても成功にしない */
		if (!stream_buf_->RestartTsmf(parent_.deadline_))
			ret = -EIO;
		result = false;
		while (!ret && std::chrono::steady_clock::now() < parent_.deadline_) {
			const tsmf_filter_state state = stream_buf_->GetTsmfState();
			if (state != TSMF_FILTER_SEARCHING) {
				result = state == TSMF_FILTER_FOUND;
				if (!result)
					ret = -ENODATA;
				break;
			}
			/* 抜去や転送の失敗で TS が来なくなると、状態は SEARCHING のままになる。期限まで待たずに、失敗として戻る。 */
			if (parent_.stream_failed_) {
				ret = -EIO;
				break;
			}
			const auto remaining = parent_.deadline_ - std::chrono::steady_clock::now();
			if (remaining > std::chrono::steady_clock::duration::zero())
				std::this_thread::sleep_for((std::min)(remaining,
					std::chrono::duration_cast<std::chrono::steady_clock::duration>(
						std::chrono::milliseconds(20))));
		}
		if (!result && !ret)
			ret = -ETIMEDOUT;
	}
	if (result) {
		stream_buf_->ArmTuneTiming(tune_start_ms, freq_done_ms - tune_start_ms,
					   msg_now_ms() - tune_start_ms, params_.system, params_.freq);
	} else {
		stream_buf_->CancelTuneTiming();
		msg_log_at(ret == -ECANCELED ? PX4_LOG_DEBUG : PX4_LOG_WARN, PX4_LOG_CAT_TS,
			   "T2hybrid tune failed: freq_khz=%u locked=%u result=%d\n", params_.freq,
			   locked ? 1U : 0U, ret);
		/* 期限切れの後も、USB の転送を回収する。 */
		parent_.StopUsbStream();
	}
	parent_.deadline_ = (std::chrono::steady_clock::time_point::max)();
	return true;
}

} // namespace px4
