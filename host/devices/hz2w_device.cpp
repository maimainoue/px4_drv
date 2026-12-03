// SPDX-License-Identifier: GPL-2.0-only

#include "hz2w_device.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <limits>
#include <new>
#include <stdexcept>
#include <system_error>

#if defined(__APPLE__) || defined(PX4_USERLAND)
#include <libusb.h>
#endif
#if defined(_WIN32) || defined(_WIN64)
#include <windows.h>
#endif

#include "msg.h"
#include "signal_stat.h"
#include "util.hpp"

namespace px4 {
namespace {
	constexpr unsigned int kControlTimeoutMs = 1000;
	/* ベンダーのドライバーを usbmon で測った周期 */
	constexpr auto kCardStatePeriod = std::chrono::microseconds(HZ2W_KEEPALIVE_CARD_PERIOD_US);
	constexpr auto kWatchdogPeriod = std::chrono::microseconds(ASV5211_KEEPALIVE_WATCHDOG_PERIOD_US);
	/* 周期処理の連続失敗がこの回数に達したら、機器が止まったとみて利用者へ知らせる。 */
	constexpr unsigned int kKeepaliveFailureReport = 5;
	/* TS の 1 回の読み出しの長さ。UT100B と同じ値で、実機の測定で決め直す (docs/20261201_hz2w_receiver_design.md の D7)。 */
	constexpr unsigned int kStreamBufferSize = 16384;
	constexpr unsigned int kDefaultUrbs = 8;
	/* 区切りの出力の上限 (1 回の読み出し + 前回の端数の 2 パケット分) */
	constexpr std::size_t kAlignedOutSize = kStreamBufferSize + ASIE5606_TS_PACKET_SIZE * 2;
	/* ストリームの開始後、ロックを再確認する期限。フィルタのリセットの直後は、復調器が数百ミリ秒、ロックしていないと読める。 */
	constexpr auto kStartLockTimeout = std::chrono::milliseconds(3000);
	constexpr auto kStartLockPoll = std::chrono::milliseconds(20);
	/* 選局できる周波数 (kHz)。共通層の範囲 (90〜774 MHz) と同じ */
	constexpr std::uint32_t kMinFreqKhz = HZ2W_RX_FREQ_MIN_HZ / 1000;
	constexpr std::uint32_t kMaxFreqKhz = HZ2W_RX_FREQ_MAX_HZ / 1000;
}

class Hz2wDevice::Receiver final : public ReceiverBase {
public:
	Receiver(Hz2wDevice &parent, unsigned int tuner) : ReceiverBase(tuner), parent_(parent), tuner_(tuner), rx_(parent.rx_[tuner]) {}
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
	Hz2wDevice &parent_;
	const unsigned int tuner_;
	Rx &rx_;
};

Hz2wDevice::Hz2wDevice(const std::wstring &path, const DeviceDefinition &definition,
		       std::uintptr_t index, ReceiverManager &receiver_manager)
	: DeviceBase(path, definition, index, receiver_manager)
{
	const auto vendor = static_cast<unsigned long>(
		std::wcstoul(definition.configs.Get(L"VendorId", L"0").c_str(), nullptr, 0));
	const auto product = static_cast<unsigned long>(
		std::wcstoul(definition.configs.Get(L"ProductId", L"0").c_str(), nullptr, 0));
	/*
	 * cold (1738:5211) の定義は Type=ASV5211 へ移した。旧い ini の Type=HZ2W のままの cold の定義を、
	 * 黙って firmware の送信へ読み替えると、移行が済んだかどうかを利用者が判断できないため、理由を示して失敗にする。
	 */
	if (vendor == ASV5211_USB_VENDOR_COLD && product == ASV5211_USB_PRODUCT_COLD)
		throw DeviceError("HZ2W: the cold (1738:5211) definition now needs Type=\"ASV5211\" "
				  "with Asv5211Firmware and Asv5211BootIndex; update DriverHost_PX4.ini.");
	/*
	 * 受信機の定義は、Receiver0 だけ、または Receiver0 と Receiver1 (どれも ISDB-T)。
	 * チューナー 1 だけの定義は受け付けない (チューナー 1 の復調器 0x34 は、チューナー 0 の復調器 0x30 の初期化に依存する)。
	 */
	/*
	 * 受信機の定義がない構成 (内蔵カードだけ) は、受信の実装が済んだため廃止した。カードだけの動作へ黙って戻すと、
	 * 受信できない状態に利用者が気づかないため、理由を示して失敗にする。
	 */
	if (definition.receivers.empty())
		throw DeviceError("HZ2W: a definition without receivers (card reader only) is no longer supported; "
				  "add Receiver0 (and Receiver1) to the definition; see DriverHost_PX4.ini.");
	{
		const auto &receivers = definition.receivers;
		bool ok = receivers.size() <= HZ2W_RX_TUNERS;
		for (std::size_t i = 0; ok && i < receivers.size(); ++i)
			ok = receivers[i].index == i && receivers[i].systems == SystemType::ISDB_T;
		if (!ok)
			throw DeviceError("HZ2W supports Receiver0, or Receiver0 and Receiver1, all ISDB-T.");
		rx_enabled_ = true;
		for (std::size_t i = 0; i < receivers.size(); ++i) {
			rx_[i].defined = true;
			rx_[i].device = this;
			rx_[i].tuner = static_cast<unsigned int>(i);
		}
	}
	if (vendor != HZ2W_USB_VENDOR_WARM || product != HZ2W_USB_PRODUCT_WARM)
		throw DeviceError("HZ2W: unexpected USB ID in the device definition.");
}

Hz2wDevice::~Hz2wDevice()
{
	Term();
}

int Hz2wDevice::ControlCallback(void *context, u8 request_type, u8 request,
				u16 value, u16 index, void *buffer, u16 length)
{
	return static_cast<Hz2wDevice *>(context)->Control(request_type, request, value, index, buffer, length);
}

void Hz2wDevice::SleepCallback(void *, unsigned int milliseconds)
{
	std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

u64 Hz2wDevice::NowCallback(void *)
{
	return static_cast<u64>(std::chrono::duration_cast<std::chrono::milliseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count());
}

void Hz2wDevice::LogCallback(void *context, int level, const char *format, ...)
{
	auto *device = static_cast<Hz2wDevice *>(context);
	char text[256];
	va_list args;
	va_start(args, format);
	std::vsnprintf(text, sizeof(text), format, args);
	va_end(args);
	if (level <= ASV5211_LOG_ERR)
		msg_err("HZ2W %s: %s\n", device->dev_.device_name, text);
	else if (level == ASV5211_LOG_INFO)
		msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE, "HZ2W %s: %s\n", device->dev_.device_name, text);
	else
		msg_log_at(PX4_LOG_DEBUG, PX4_LOG_CAT_DEVICE, "HZ2W %s: %s\n", device->dev_.device_name, text);
}

int Hz2wDevice::Control(u8 request_type, u8 request, u16 value, u16 index, void *buffer, u16 length)
{
	if (!available_)
		return -ENODEV;
	if (length && !buffer)
		return -EINVAL;
	unsigned int timeout = kControlTimeoutMs;
	/* カードの操作中 (bus_mutex_ を持つ呼び出し側) は、各転送を操作の残り時間で打ち切る。 */
	if (card_op_active_ && card_.deadline_ms) {
		const u64 now = NowCallback(nullptr);
		const u64 remaining = card_.deadline_ms > now ? card_.deadline_ms - now : 1;
		if (remaining < timeout)
			timeout = static_cast<unsigned int>(remaining);
	}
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
					msg_warn("HZ2W: USB 制御転送の timeout 後、キャンセル完了を待っています\n");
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

int Hz2wDevice::Init()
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
		&Hz2wDevice::ControlCallback,
		&Hz2wDevice::SleepCallback,
		&Hz2wDevice::NowCallback,
		&Hz2wDevice::LogCallback,
	};
	asv5211_bridge_init(&bridge_, &ops, this);
	hz2w_card_init(&card_, &bridge_);
	/*
	 * 受信するときは、カードの電源投入で ASIE5606 を初期値へ戻さない。レジスタ 0x05 と 0x10-0x1f は TS の暗号の設定で、
	 * 戻すと TS が壊れる (QRS-UT100B と同じ)。受信中のカード通信の検証は、まだ済んでいない。
	 */
	card_.keep_ic_state = rx_enabled_;

	{
		std::lock_guard<std::mutex> lock(bus_mutex_);
		int ret = hz2w_board_open(&bridge_);
		if (ret) {
			msg_err("HZ2W board setup failed: %d\n", ret);
			/* 起動の途中まで進むと、周期処理を始めない限り約 20 秒で機器が消えるため、閉じる手順で戻す。 */
			hz2w_board_close(&bridge_);
			return ret;
		}
		board_open_ = true;
		keepalive_stop_ = false;
		try {
			keepalive_thread_ = std::thread(&Hz2wDevice::KeepaliveThread, this);
		} catch (const std::system_error &) {
			hz2w_board_close(&bridge_);
			board_open_ = false;
			return -EAGAIN;
		}
	}
	if (rx_enabled_) {
		/*
		 * 復調器の初期化と解除は、カードのクライアントが使えるようになる前に、1 回だけ行う。解除は、1 系統目のカードへ
		 * セッションの命令 (IFS 要求とカード情報) を送るため、カードの T=1 のセッションが開いている間に行うと、
		 * そのセッションが壊れ、以後の APDU がすべてタイムアウトする (実機で確認)。
		 */
		int ret = PrepareRx();
		if (!ret)
			ret = SetupReceiver();
		if (ret) {
			/* 周期処理を止める前に閉じる手順を送る。受信機は登録していない。 */
			Term();
			return ret;
		}
	}
	initialized_ = true;
	msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE,
		   rx_[1].defined ? "HZ2W ready (tuners 0 and 1, and card reader): host_index=%s\n"
				  : "HZ2W ready (tuner 0 and card reader): host_index=%s\n", dev_.device_name);
	return 0;
}

int Hz2wDevice::SetupReceiver()
{
	const auto &config = device_def_.configs;
	const unsigned int packets = util::wtoui(config.Get(L"ReceiverMaxPackets", L"16384"));
	max_urbs_ = util::wtoui(config.Get(L"Hz2wMaxUrbs", L"8"));
	if (!packets || packets > (std::numeric_limits<std::uint32_t>::max)() / 188U ||
	    !max_urbs_ || max_urbs_ > 64)
		return -EINVAL;
	receiver_packets_ = packets;
	for (auto &rx : rx_) {
		if (!rx.defined)
			continue;
		std::lock_guard<std::recursive_mutex> lock(rx.mutex);
		try {
			rx.aligner.reset(new struct asie5606_aligner());
		} catch (const std::bad_alloc &) {
			return -ENOMEM;
		}
		rx.bus.dev = &dev_;
		rx.bus.type = ITEDTV_BUS_USB;
		rx.bus.usb.dev = &usb_dev_;
		rx.bus.usb.ctrl_timeout = kControlTimeoutMs;
		rx.bus.usb.streaming.endpoint = static_cast<unsigned char>(HZ2W_RX_BULK_ENDPOINT(rx.tuner));
		rx.bus.usb.streaming.urb_buffer_size = kStreamBufferSize;
		rx.bus.usb.streaming.urb_num = max_urbs_;
		rx.bus.usb.streaming.fail_on_error = true;
		int ret = itedtv_bus_init(&rx.bus);
		if (ret)
			return ret;
		rx.bus_initialized = true;
		try {
			rx.receiver.reset(new Receiver(*this, rx.tuner));
			rx.buffer = rx.receiver->GetStreamBuffer();
		} catch (const std::bad_alloc &) {
			return -ENOMEM;
		}
		if (!rx.buffer->Alloc(static_cast<std::size_t>(receiver_packets_) * 188U))
			return -ENOMEM;
	}
	/* 全系統の準備が済んでから登録する (登録の後に失敗すると、使えない受信機がクライアントへ見える) */
	for (auto &rx : rx_) {
		if (!rx.defined)
			continue;
		const auto &definition = device_def_.receivers[rx.tuner];
		command::ReceiverInfo info = {};
		wcscpy_s(info.device_name, device_def_.name.c_str());
		info.device_guid = device_def_.guid;
		wcscpy_s(info.receiver_name, definition.name.c_str());
		info.receiver_guid = definition.guid;
		info.systems = definition.systems;
		info.index = definition.index;
		if (!receiver_manager_.Register(info, rx.receiver.get())) {
			/* 登録済みの系統を外す */
			for (auto &done : rx_)
				if (&done != &rx && done.defined && done.receiver)
					receiver_manager_.Unregister(done.receiver.get());
			return -EEXIST;
		}
	}
	return 0;
}

void Hz2wDevice::KeepaliveThread()
{
	using clock = std::chrono::steady_clock;
	auto next_state = clock::now();
	auto next_watchdog = next_state;
	unsigned int failures = 0;
	for (;;) {
		{
			std::unique_lock<std::mutex> lock(keepalive_mutex_);
			keepalive_cond_.wait_until(lock, (std::min)(next_state, next_watchdog),
						   [this] { return keepalive_stop_; });
			if (keepalive_stop_)
				return;
		}
		if (!available_)
			return;
		int ret = 0;
		{
			std::lock_guard<std::mutex> lock(bus_mutex_);
			/* Term() が閉じる手順を済ませた後は何も送らない */
			if (!board_open_)
				return;
			const auto now = clock::now();
			if (now >= next_state) {
				ret = hz2w_keepalive_card_state(&bridge_);
				next_state = now + kCardStatePeriod;
			}
			/* watchdog はカード状態の成否と独立に送る (状態の要求が続けて失敗しても 0x22 を止めない) */
			if (ret != -ENODEV && now >= next_watchdog) {
				const int wd = asv5211_keepalive_watchdog(&bridge_);
				next_watchdog = now + kWatchdogPeriod;
				if (!ret || wd == -ENODEV)
					ret = wd;
			}
		}
		if (ret == -ENODEV) {
			available_ = false;
			card_open_ = false;
			return;
		}
		if (ret) {
			if (++failures == kKeepaliveFailureReport)
				msg_err("HZ2W: the keep-alive requests keep failing (%d); the device may disappear from USB\n", ret);
		} else {
			failures = 0;
		}
	}
}

void Hz2wDevice::StopKeepalive()
{
	{
		std::lock_guard<std::mutex> lock(keepalive_mutex_);
		keepalive_stop_ = true;
	}
	keepalive_cond_.notify_all();
	if (keepalive_thread_.joinable())
		keepalive_thread_.join();
}

void Hz2wDevice::Term()
{
	/* 受信機の登録を外してから、受信を止める (新しい要求を受けない) */
	if (rx_enabled_ && initialized_.exchange(false)) {
		for (auto &rx : rx_)
			if (rx.defined && rx.receiver)
				receiver_manager_.Unregister(rx.receiver.get());
	}
	std::array<std::shared_ptr<ReceiverBase::StreamBuffer>, HZ2W_RX_TUNERS> failed_buffers;
	if (rx_enabled_) {
		for (auto &rx : rx_) {
			if (!rx.defined)
				continue;
			std::lock_guard<std::recursive_mutex> lock(rx.mutex);
			/* TS の URB を止める (機器が残っている間に、受信を止めてから閉じる手順を送る)。 */
			StopUsbStream(rx);
			if (rx.buffer_started && rx.buffer)
				rx.buffer->Stop();
			rx.buffer_started = false;
			rx.receiver_open = false;
			failed_buffers[rx.tuner] = rx.buffer;
		}
	}
	for (auto &buffer : failed_buffers)
		if (buffer)
			buffer->NotifyStreamFailure();
	/* 周期処理を止める前に閉じる手順を送る (逆順だと約 20 秒で機器が USB から消える)。 */
	card_open_ = false;
	if (board_open_) {
		std::lock_guard<std::mutex> lock(bus_mutex_);
		if (available_) {
			hz2w_card_power_down(&card_);
			hz2w_board_close(&bridge_);
		}
		board_open_ = false;
	}
	StopKeepalive();
	initialized_ = false;
	available_ = false;
	std::array<std::unique_ptr<Receiver>, HZ2W_RX_TUNERS> receivers;
	for (auto &rx : rx_) {
		std::lock_guard<std::recursive_mutex> lock(rx.mutex);
		if (rx.bus_initialized) {
			itedtv_bus_term(&rx.bus);
			rx.bus_initialized = false;
		}
		/* 受信機の破棄は、クライアントの Close() を待つため、系統のロックを解いてから行う。 */
		receivers[rx.tuner] = std::move(rx.receiver);
		rx.buffer.reset();
	}
#if defined(_WIN32) || defined(_WIN64)
	if (control_event_) {
		CloseHandle(control_event_);
		control_event_ = nullptr;
	}
#endif
	{
		std::lock_guard<std::mutex> lock(bus_mutex_);
		hz2w_card_discard(&card_);
	}
	for (auto &receiver : receivers)
		receiver.reset();
}

void Hz2wDevice::SetAvailability(bool available)
{
	std::array<std::shared_ptr<ReceiverBase::StreamBuffer>, HZ2W_RX_TUNERS> failed_buffers;
	available_ = available;
	if (!available) {
		card_open_ = false;
		for (auto &rx : rx_) {
			if (!rx.defined)
				continue;
			std::lock_guard<std::recursive_mutex> lock(rx.mutex);
			failed_buffers[rx.tuner] = rx.buffer;
		}
		/* 進行中のカード操作を回収してから、カードの状態を捨てる (Control は以後 -ENODEV を返す)。 */
		std::lock_guard<std::mutex> lock(bus_mutex_);
		hz2w_card_discard(&card_);
	}
	for (auto &buffer : failed_buffers)
		if (buffer)
			buffer->NotifyStreamFailure();
}

ReceiverBase *Hz2wDevice::GetReceiver(int id) const
{
	if (!rx_enabled_ || id < 0 || static_cast<unsigned int>(id) >= HZ2W_RX_TUNERS || !rx_[id].defined)
		throw std::out_of_range("receiver id out of range");
	return rx_[id].receiver.get();
}

int Hz2wDevice::NoteResult(int ret)
{
	if (ret == -ENODEV) {
		available_ = false;
		card_open_ = false;
	}
	return ret;
}

int Hz2wDevice::OpenCard()
{
	if (!available_ || !initialized_)
		return -ENODEV;
	/* CloseCard() の終了処理 (bus_mutex_ の中) が済むまでは開かない */
	std::lock_guard<std::mutex> lock(bus_mutex_);
	bool expected = false;
	return card_open_.compare_exchange_strong(expected, true) ? 0 : -EALREADY;
}

void Hz2wDevice::CloseCard()
{
	/* 電源断と状態の破棄が済むまで card_open_ を残し、次のセッションを開かせない。 */
	std::lock_guard<std::mutex> lock(bus_mutex_);
	if (!card_open_)
		return;
	bool power_down_failed = false;
	if (available_) {
		const int ret = NoteResult(hz2w_card_power_down(&card_));
		if (ret) {
			msg_warn("HZ2W %s: CloseCard: power down failed: %d\n", dev_.device_name, ret);
			/* 機器が消えたのでなければ、次の ResetCard が電源断をやり直せるよう powered を残す */
			power_down_failed = ret != -ENODEV;
		}
	}
	hz2w_card_discard(&card_);
	if (power_down_failed)
		card_.powered = true;
	card_open_ = false;
}

int Hz2wDevice::DetectCard(bool &detected)
{
	if (!card_open_)
		return -ENODEV;
	std::lock_guard<std::mutex> lock(bus_mutex_);
	const int ret = NoteResult(hz2w_card_detect(&card_, &detected));
	if (ret)
		msg_warn("HZ2W %s: DetectCard failed: %d\n", dev_.device_name, ret);
	return ret;
}

int Hz2wDevice::ResetCard()
{
	if (!card_open_)
		return -ENODEV;
	std::lock_guard<std::mutex> lock(bus_mutex_);
	card_op_active_ = true;
	const int ret = NoteResult(hz2w_card_reset(&card_));
	card_op_active_ = false;
	if (ret)
		msg_warn("HZ2W %s: ResetCard failed: %d\n", dev_.device_name, ret);
	return ret;
}

/*
 * ASIE5606B がボーレートを自動で扱う。ベンダーのドライバーも ATR の後に速度の設定を送らないため、
 * 要求は受け付けるだけで、機器へは何も送らない。
 */
int Hz2wDevice::SetCardBaudrate(std::uint32_t baudrate)
{
	if (!card_open_)
		return -ENODEV;
	if (baudrate != 9600 && baudrate != 19200 && baudrate != 38400)
		return -EINVAL;
	return 0;
}

int Hz2wDevice::IsCardDataReady(bool &ready)
{
	if (!card_open_)
		return -ENODEV;
	std::lock_guard<std::mutex> lock(bus_mutex_);
	return hz2w_card_rx_ready(&card_, &ready);
}

/* カードの送受信のバイト列をデバッグレベルで残す (B-CAS の応答には個体の情報が含まれるため、既定のレベルでは出さない)。 */
void Hz2wDevice::LogBytes(const char *what, const std::uint8_t *data, std::uint8_t length, std::uint8_t capacity)
{
	char text[3 * 255 + 1] = {};
	char *p = text;
	for (unsigned i = 0; i < length; ++i)
		p += std::snprintf(p, 4, "%02x ", data[i]);
	msg_log_at(PX4_LOG_DEBUG, PX4_LOG_CAT_DEVICE, "HZ2W %s: card %s (%u bytes, capacity %u): %s\n",
		   dev_.device_name, what, static_cast<unsigned>(length), static_cast<unsigned>(capacity), text);
}

int Hz2wDevice::ReadCardData(std::uint8_t *buf, std::uint8_t &len)
{
	if (!card_open_)
		return -ENODEV;
	if (!buf)
		return -EINVAL;
	std::lock_guard<std::mutex> lock(bus_mutex_);
	const std::uint8_t capacity = len;
	const int ret = hz2w_card_read(&card_, buf, &len);
	if (!ret && len)
		LogBytes("read", buf, len, capacity);
	return ret;
}

int Hz2wDevice::WriteCardData(const std::uint8_t *buf, std::uint8_t len)
{
	if (!card_open_)
		return -ENODEV;
	if (!buf)
		return -EINVAL;
	std::lock_guard<std::mutex> lock(bus_mutex_);
	LogBytes("write", buf, len, len);
	card_op_active_ = true;
	const int ret = NoteResult(hz2w_card_write(&card_, buf, len));
	card_op_active_ = false;
	if (ret)
		msg_warn("HZ2W %s: WriteCardData failed: %d\n", dev_.device_name, ret);
	return ret;
}

int Hz2wDevice::SetCardIoTimeout(std::uint32_t timeout_ms)
{
	if (!card_open_)
		return -ENODEV;
	std::lock_guard<std::mutex> lock(bus_mutex_);
	hz2w_card_set_timeout(&card_, timeout_ms);
	return 0;
}

/* ---- 受信 ---- */

/*
 * デバイスの起動時 (Init) に、定義のある全系統の復調器の初期化と解除を、まとめて 1 回行う。復調器は 0x30 を先に、続けて 0x34 を初期化する
 * (0x34 は 0x30 の初期化で作られる状態に依存する)。解除は、両系統の ASIE5606B の TS の暗号のシード (全部 0) と、
 * チューナー直接 I2C の認証を書く。以後の選局ごとの認証は hz2w_rx_tune が行う。
 * 受信機を開くたびにやり直さないのは、受信中の他の系統と、開いているカードのセッションを壊さないため。
 */
int Hz2wDevice::PrepareRx()
{
	std::lock_guard<std::mutex> prepare_lock(prepare_mutex_);
	if (rx_prepared_)
		return 0;
	std::lock_guard<std::mutex> bus_lock(bus_mutex_);
	int ret = 0;
	for (const auto &rx : rx_) {
		if (!rx.defined)
			continue;
		ret = NoteResult(hz2w_rx_demod_init(&bridge_, rx.tuner));
		if (ret)
			break;
	}
	if (!ret)
		ret = NoteResult(hz2w_rx_unlock(&bridge_));
	if (ret) {
		msg_err("HZ2W %s: receiver setup failed: %d\n", dev_.device_name, ret);
		return ret;
	}
	rx_prepared_ = true;
	return 0;
}

/*
 * TS の受信を始める。順序は、バルク IN の URB を並べてから、フィルタ経路と 0x06 (hz2w_rx_stream_start)、ロックの再確認。
 * ロックを再確認するまでの TS は捨てる。フィルタのリセットの直後は、復調器が数百ミリ秒ロックしていないと読める回があり、
 * その間の TS を受け入れると、受信の先頭に連続性エラーが 1〜3 件出ることを、実機で確認した。
 */
int Hz2wDevice::StartUsbStream(Rx &rx)
{
	if (!available_ || !rx.bus_initialized)
		return -ENODEV;
	if (rx.streaming)
		return rx.stream_failed ? -EIO : 0;
	if (!rx.tuned)
		return -EINVAL;
	rx.stream_failed = false;
	rx.accept = false;
	int ret = itedtv_bus_start_streaming(&rx.bus, StreamHandler, &rx);
	if (ret)
		return ret;
	{
		std::lock_guard<std::mutex> bus_lock(bus_mutex_);
		ret = NoteResult(hz2w_rx_stream_start(&bridge_, rx.tuner));
	}
	if (ret) {
		itedtv_bus_stop_streaming(&rx.bus);
		return ret;
	}
	rx.streaming = true;
	rx.hw_streaming = true;
	const auto until = std::chrono::steady_clock::now() + kStartLockTimeout;
	for (;;) {
		bool locked = false;
		{
			std::lock_guard<std::mutex> bus_lock(bus_mutex_);
			ret = NoteResult(hz2w_rx_lock(&bridge_, rx.tuner, &locked, nullptr, nullptr));
		}
		/* 再ロックの待ちの間に USB の転送が終わったときは、ロックを確認できても、受信は始まっていない */
		if (rx.stream_failed) {
			ret = -EIO;
			break;
		}
		if (ret || locked)
			break;
		if (std::chrono::steady_clock::now() >= until) {
			ret = -ETIMEDOUT;
			break;
		}
		std::this_thread::sleep_for(kStartLockPoll);
	}
	if (ret) {
		StopUsbStream(rx);
		return ret;
	}
	asie5606_aligner_init(rx.aligner.get(), 0);
	rx.accept = true;
	return 0;
}

/* 読み出しを止め、機器の TS も止める */
int Hz2wDevice::StopUsbStream(Rx &rx)
{
	rx.accept = false;
	int ret = 0;
	if (rx.bus_initialized && rx.streaming)
		ret = itedtv_bus_stop_streaming(&rx.bus);
	rx.streaming = false;
	/*
	 * 機器の TS の停止は、URB の停止と別に管理する。停止命令が失敗したときは、機器が TS を出し続けているため、
	 * hw_streaming を残し、次の停止 (SetCapture(false)、選局、Term) で再び送る。切断後は、機器へ書かない。
	 */
	if (rx.hw_streaming) {
		if (!available_) {
			rx.hw_streaming = false;
		} else {
			std::lock_guard<std::mutex> bus_lock(bus_mutex_);
			const int step = NoteResult(hz2w_rx_stream_stop(&bridge_, rx.tuner));
			if (!step || !available_)
				rx.hw_streaming = false;
			if (!ret)
				ret = step;
		}
	}
	return ret;
}

int Hz2wDevice::StreamHandler(void *context, void *data, u32 size)
{
	auto &rx = *static_cast<Rx *>(context);
	auto &device = *rx.device;
	if (!data || !size) {
		rx.stream_failed = true;
		if (rx.buffer)
			rx.buffer->NotifyStreamFailure();
		return -EIO;
	}
	if (size > kStreamBufferSize) {
		rx.stream_failed = true;
		if (rx.buffer)
			rx.buffer->NotifyStreamFailure();
		return -EOVERFLOW;
	}
	if (!rx.buffer || !device.available_ || !rx.aligner)
		return -ENODEV;
	/* ロックの再確認まで (accept が偽の間) の TS は捨てる */
	if (!rx.accept)
		return 0;
	std::array<std::uint8_t, kAlignedOutSize> output{};
	const std::size_t output_size = asie5606_aligner_feed(rx.aligner.get(),
		static_cast<const std::uint8_t *>(data), size, output.data());
	if (!output_size)
		return 0;
	std::size_t written = output_size;
	if (!rx.buffer->Write(output.data(), written)) {
		rx.stream_failed = true;
		rx.buffer->NotifyStreamFailure();
		return -ENOBUFS;
	}
	rx.buffer->NotifyWrite();
	return 0;
}

/*
 * クライアントの接続は、機材の抜去の後にも、受信機の Close() を呼ぶ。Close() が戻るまで受信機を破棄しないと、
 * 破棄済みのオブジェクトの仮想関数を呼ぶ。他の機種の受信機と同じ契約。
 */
Hz2wDevice::Receiver::~Receiver()
{
	std::unique_lock<std::recursive_mutex> lock(rx_.mutex);
	parent_.close_cond_.wait(lock, [this] { return !rx_.client_open; });
}

int Hz2wDevice::Receiver::Open()
{
	std::lock_guard<std::recursive_mutex> lock(rx_.mutex);
	if (!parent_.available_ || !parent_.board_open_)
		return -ENODEV;
	if (rx_.receiver_open)
		return -EALREADY;
	rx_.receiver_open = true;
	rx_.client_open = true;
	return 0;
}

void Hz2wDevice::Receiver::Close()
{
	SetCapture(false);
	std::lock_guard<std::recursive_mutex> lock(rx_.mutex);
	rx_.receiver_open = false;
	rx_.tuned = false;
	rx_.client_open = false;
	parent_.close_cond_.notify_all();
}

int Hz2wDevice::Receiver::SetLnbVoltage(std::int32_t voltage)
{
	return voltage == 0 ? 0 : -ENOSYS;
}

int Hz2wDevice::Receiver::PrepareTune()
{
	if (!parent_.available_ || !rx_.receiver_open)
		return -ENODEV;
	if (params_.system != SystemType::ISDB_T)
		return -ENOSYS;
	if (params_.bandwidth && params_.bandwidth != 6)
		return -EINVAL;
	if (params_.freq < kMinFreqKhz || params_.freq > kMaxFreqKhz)
		return -EINVAL;
	return 0;
}

int Hz2wDevice::Receiver::SetFrequency()
{
	std::lock_guard<std::recursive_mutex> lock(rx_.mutex);
	const bool resume = rx_.streaming || rx_.buffer_started;
	int ret = 0;
	if (rx_.streaming)
		ret = parent_.StopUsbStream(rx_);
	if (!ret && rx_.buffer && !rx_.buffer->Purge(rx_.deadline))
		ret = -EIO;
	rx_.tuned = false;
	if (!ret) {
		std::lock_guard<std::mutex> bus_lock(parent_.bus_mutex_);
		ret = parent_.NoteResult(hz2w_rx_tune(&parent_.bridge_, tuner_, params_.freq * 1000U));
	}
	if (!ret)
		rx_.tuned = true;
	if (resume) {
		if (rx_.defer_restart) {
			/* TuneOverride が、ロックを確認してから再開する */
			rx_.restart_pending = true;
		} else if (!ret) {
			ret = parent_.StartUsbStream(rx_);
		}
	}
	return ret;
}

int Hz2wDevice::Receiver::CheckLock(bool &locked)
{
	std::lock_guard<std::recursive_mutex> lock(rx_.mutex);
	locked = false;
	if (!parent_.available_ || !rx_.receiver_open)
		return -ENODEV;
	std::lock_guard<std::mutex> bus_lock(parent_.bus_mutex_);
	return parent_.NoteResult(hz2w_rx_lock(&parent_.bridge_, tuner_, &locked, nullptr, nullptr));
}

int Hz2wDevice::Receiver::SetCapture(bool capture)
{
	std::lock_guard<std::recursive_mutex> lock(rx_.mutex);
	if (!parent_.available_ || !rx_.receiver_open)
		return -ENODEV;
	if (capture == rx_.buffer_started) {
		/*
		 * 受信中の選局で USB の受信の再開に失敗すると、buffer_started は真のまま、streaming は偽になる。再試行で再開できるようにする。
		 * 受信中に USB の転送が失敗した後 (stream_failed) は、streaming が真のままなので、StartUsbStream が -EIO を返す。
		 */
		if (capture && rx_.tuned)
			return parent_.StartUsbStream(rx_);
		return 0;
	}
	if (capture) {
		rx_.buffer->Start();
		rx_.buffer_started = true;
		/* 選局の前の開始は、選局の完了 (TuneOverride) まで、USB の受信を始めない */
		if (!rx_.tuned)
			return 0;
		const int ret = parent_.StartUsbStream(rx_);
		if (ret) {
			rx_.buffer_started = false;
			rx_.buffer->Stop();
		}
		return ret;
	}
	const int ret = parent_.StopUsbStream(rx_);
	rx_.buffer_started = false;
	rx_.buffer->Stop();
	return ret;
}

int Hz2wDevice::Receiver::ReadStat(command::StatType type, std::int32_t &value)
{
	std::lock_guard<std::recursive_mutex> lock(rx_.mutex);
	if (!parent_.available_ || !rx_.receiver_open)
		return -ENODEV;
	if (type != command::StatType::CNR)
		return -ENOSYS;
	u32 cndat = 0;
	{
		std::lock_guard<std::mutex> bus_lock(parent_.bus_mutex_);
		const int ret = parent_.NoteResult(hz2w_rx_cnr_raw(&parent_.bridge_, tuner_, &cndat));
		if (ret)
			return ret;
	}
	s32 mdb = 0;
	/* 未ロックのときは 0 が返り、換算できない (UT100B と同じ TC90522 系の換算) */
	if (signal_cn_tc90522_t_mdb(cndat, &mdb))
		return -EAGAIN;
	value = mdb;
	return 0;
}

int Hz2wDevice::Receiver::SetStreamId()
{
	return -ENOSYS;
}

bool Hz2wDevice::Receiver::TuneOverride(std::uint32_t timeout, bool &result)
{
	std::lock_guard<std::recursive_mutex> lock(rx_.mutex);
	result = false;
	const auto start = std::chrono::steady_clock::now();
	rx_.deadline = start + std::chrono::milliseconds(timeout);
	const std::uint64_t tune_start_ms = msg_now_ms();
	int ret = PrepareTune();
	rx_.defer_restart = true;
	rx_.restart_pending = false;
	if (!ret)
		ret = SetFrequency();
	rx_.defer_restart = false;
	const std::uint64_t freq_done_ms = msg_now_ms();
	bool locked = false;
	while (!ret && std::chrono::steady_clock::now() < rx_.deadline) {
		ret = CheckLock(locked);
		if (ret || locked)
			break;
		const auto remaining = rx_.deadline - std::chrono::steady_clock::now();
		if (remaining > std::chrono::steady_clock::duration::zero())
			std::this_thread::sleep_for((std::min)(remaining,
				std::chrono::duration_cast<std::chrono::steady_clock::duration>(
					std::chrono::milliseconds(20))));
	}
	if (!ret && !locked)
		ret = -ETIMEDOUT;
	/*
	 * 選局で止めた受信を、ロックを確認してから再開する。受信を始めていた (SetCapture 済み) のに、
	 * 選局の前に始められなかったときも、ここで始める。ロックしなかったときも、受信中だった状態 (SetCapture) は保つ。
	 */
	if (rx_.restart_pending) {
		rx_.restart_pending = false;
		if (!ret) {
			const int restart_ret = parent_.StartUsbStream(rx_);
			if (restart_ret)
				ret = restart_ret;
		}
	}
	result = !ret && locked;
	if (result) {
		stream_buf_->ArmTuneTiming(tune_start_ms, freq_done_ms - tune_start_ms,
					   msg_now_ms() - tune_start_ms,
					   params_.system, params_.freq);
	} else {
		stream_buf_->CancelTuneTiming();
		msg_log_at(ret == -ECANCELED ? PX4_LOG_DEBUG : PX4_LOG_WARN,
			   PX4_LOG_CAT_TS,
			   "HZ2W tuner %u tune failed: freq_khz=%u locked=%u result=%d\n",
			   tuner_, params_.freq, locked ? 1U : 0U, ret);
	}
	rx_.deadline = (std::chrono::steady_clock::time_point::max)();
	return true;
}

} // namespace px4
