// SPDX-License-Identifier: GPL-2.0-only

#include "fsusb2n_device.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <cstdlib>
#include <chrono>
#include <cstdio>
#include <limits>
#include <new>
#include <stdexcept>
#include <thread>

#if defined(__APPLE__) || defined(PX4_USERLAND)
#include <libusb.h>
#endif
#if defined(_WIN32) || defined(_WIN64)
#include <windows.h>
#endif

#include "card_command.hpp"
#include "msg.h"
#include "util.hpp"

namespace px4 {
namespace {
	constexpr unsigned int kControlTimeoutMs = 1000;
	constexpr unsigned int kStreamEndpoint = 0x84;
	/* 1 回の転送の長さ (32 KiB)。受信の確認ツール (tools/fsusb2n_rx_check.c) で測った暫定の値 */
	constexpr unsigned int kStreamBufferSize = 32768;
	/* TS のインターフェースと、開始、停止の代替設定 (観測) */
	constexpr int kTsAltStart = 1;
	constexpr int kTsAltStop = 0;
	/* 既定は 300 ms。StartUsbStream は mutex_ を保持して待つため、設定の誤りで抜去や選局が長時間止まらないよう、上限を設ける。 */
	constexpr unsigned int kLockSettleMsMax = 5000;
	/*
	 * 設定値を 10 進の数字だけの文字列として読む。util::wtoui() は符号と桁あふれを検出せず、4294967297 が 1 になる。
	 * 前後の空白は許し、負号、数字以外、空、max を超える値は拒否する。
	 */
	bool ParseUnsigned(const std::wstring &text, unsigned long max, unsigned long &value)
	{
		const std::wstring::size_type begin = text.find_first_not_of(L" \t");
		if (begin == std::wstring::npos)
			return false;
		const std::wstring::size_type end = text.find_last_not_of(L" \t") + 1;
		unsigned long result = 0;
		for (std::wstring::size_type i = begin; i < end; i++) {
			if (text[i] < L'0' || text[i] > L'9')
				return false;
			const unsigned long digit = static_cast<unsigned long>(text[i] - L'0');
			if (result > (max - digit) / 10)
				return false;
			result = result * 10 + digit;
		}
		value = result;
		return true;
	}
	constexpr std::uint32_t kUsbVendor = EM2874_USB_VENDOR;
	constexpr std::uint32_t kUsbProduct = EM2874_USB_PRODUCT_KTV1;
}

class Fsusb2nDevice::Receiver final : public ReceiverBase {
public:
	explicit Receiver(Fsusb2nDevice &parent) : ReceiverBase(0), parent_(parent) {}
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
	Fsusb2nDevice &parent_;
	unsigned int channel_ = 0;
};

Fsusb2nDevice::Fsusb2nDevice(const std::wstring &path, const DeviceDefinition &definition,
			     std::uintptr_t index, ReceiverManager &receiver_manager)
	: DeviceBase(path, definition, index, receiver_manager)
{
	if (definition.receivers.size() != 1 || definition.receivers[0].index != 0 ||
	    definition.receivers[0].systems != SystemType::ISDB_T)
		throw DeviceError("FSUSB2N requires exactly one ISDB-T receiver.");
	const auto vendor = static_cast<unsigned long>(
		std::wcstoul(definition.configs.Get(L"VendorId", L"0").c_str(), nullptr, 0));
	const auto product = static_cast<unsigned long>(
		std::wcstoul(definition.configs.Get(L"ProductId", L"0").c_str(), nullptr, 0));
	if (vendor != kUsbVendor || product != kUsbProduct)
		throw DeviceError("FSUSB2N: unexpected USB ID in the device definition.");
	/*
	 * 機器名と受信機名は、ReceiverInfo の固定長の配列 (96 文字、終端を含む) へコピーする。収まらない名前を wcscpy_s へ渡すと、
	 * 無効パラメーターハンドラーが DriverHost_PX4 ごと終了させ、同じプロセスで受信中の他の機器も止まる。
	 */
	constexpr std::size_t kNameCapacity = sizeof(command::ReceiverInfo::device_name) / sizeof(wchar_t);
	if (definition.name.size() >= kNameCapacity || definition.receivers[0].name.size() >= kNameCapacity)
		throw DeviceError("FSUSB2N: the device or receiver name in the device definition is too long.");
	/*
	 * カードリーダー名は DeviceBase が機器名へ接尾辞 (ID を含む) を付けて作る。LIST_READERS の IPC は 1 件を
	 * MAX_READER_NAME (終端を含む) へ収めるため、超えると他機器を含む一覧全体が -ENAMETOOLONG で失敗する。
	 */
	if (GetCardReaderName().size() >= card_command::MAX_READER_NAME)
		throw DeviceError("FSUSB2N: the card reader name derived from the device name is too long.");
}

Fsusb2nDevice::~Fsusb2nDevice()
{
	Term();
}

int Fsusb2nDevice::ControlCallback(void *context, u8 request_type, u8 request,
				   u16 value, u16 index, void *buffer, u16 length, u32 timeout_ms)
{
	return static_cast<Fsusb2nDevice *>(context)->Control(request_type, request, value, index, buffer,
							       length, timeout_ms);
}

void Fsusb2nDevice::SleepCallback(void *, u32 milliseconds)
{
	std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

u64 Fsusb2nDevice::NowCallback(void *)
{
	return static_cast<u64>(std::chrono::duration_cast<std::chrono::milliseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count());
}

void Fsusb2nDevice::LogCallback(void *context, int level, const char *format, ...)
{
	auto *device = static_cast<Fsusb2nDevice *>(context);
	char text[256];
	va_list args;
	va_start(args, format);
	std::vsnprintf(text, sizeof(text), format, args);
	va_end(args);
	if (level <= EM2874_LOG_ERR)
		msg_err("FSUSB2N %s: %s\n", device->dev_.device_name, text);
	else if (level == EM2874_LOG_INFO)
		msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE, "FSUSB2N %s: %s\n", device->dev_.device_name, text);
	else
		msg_log_at(PX4_LOG_DEBUG, PX4_LOG_CAT_DEVICE, "FSUSB2N %s: %s\n", device->dev_.device_name, text);
}

int Fsusb2nDevice::Control(u8 request_type, u8 request, u16 value, u16 index, void *buffer, u16 length,
			   unsigned int timeout)
{
	if (!available_)
		return -ENODEV;
	if (length && !buffer)
		return -EINVAL;
	if (!timeout)
		timeout = kControlTimeoutMs;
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
					msg_warn("FSUSB2N: USB 制御転送の timeout 後、キャンセル完了を待っています\n");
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

/* TS のインターフェース (0) の代替設定を切り替える。SET_INTERFACE は、OS が持つ代替設定の記録と合わせるため、OS の API で行う。 */
int Fsusb2nDevice::SetAltSetting(int alt)
{
	/*
	 * 代替設定の変更は、制御転送 (カード) と同じ bus_mutex_ で直列化する。WinUSB は、保留中の制御転送があるときの
	 * 代替設定の変更を失敗させ、正常な選局が失敗する。呼び出し側は bus_mutex_ を持たない。
	 */
	std::lock_guard<std::mutex> bus_lock(bus_mutex_);
	/* 切断を返したときは、制御転送の経路と同じく、利用可能状態とカードの状態を無効にする (NoteResult) */
	return NoteResult(SetAltSettingRaw(alt));
}

int Fsusb2nDevice::SetAltSettingRaw(int alt)
{
	if (!available_)
		return -ENODEV;
#if defined(__APPLE__) || defined(PX4_USERLAND)
	const int ret = libusb_set_interface_alt_setting(usb_dev_.handle, 0, alt);
	if (ret < 0)
		return ret == LIBUSB_ERROR_NO_DEVICE ? -ENODEV : -EIO;
	return 0;
#else
	if (!WinUsb_SetCurrentAlternateSetting(usb_dev_.winusb, static_cast<UCHAR>(alt))) {
		const DWORD error = GetLastError();
		return (error == ERROR_DEVICE_NOT_CONNECTED || error == ERROR_NO_SUCH_DEVICE) ? -ENODEV : -EIO;
	}
	return 0;
#endif
}

int Fsusb2nDevice::NoteResult(int ret)
{
	if (ret == -ENODEV) {
		available_ = false;
		card_open_ = false;
	}
	return ret;
}

int Fsusb2nDevice::Init()
{
	std::lock_guard<std::recursive_mutex> lock(mutex_);
	if (initialized_)
		return -EALREADY;
#if defined(_WIN32) || defined(_WIN64)
	if (!control_event_) {
		control_event_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
		if (!control_event_)
			return -EIO;
	}
#endif
	const auto &config = device_def_.configs;
	unsigned long packets_value = 0, urbs_value = 0, settle_value = 0;
	if (!ParseUnsigned(config.Get(L"ReceiverMaxPackets", L"16384"), (std::numeric_limits<std::uint32_t>::max)(), packets_value) ||
	    !ParseUnsigned(config.Get(L"Fsusb2nMaxUrbs", L"8"), 64, urbs_value) ||
	    !ParseUnsigned(config.Get(L"Fsusb2nLockSettleMs", L"300"), kLockSettleMsMax, settle_value))
		return -EINVAL;
	const unsigned int packets = static_cast<unsigned int>(packets_value);
	max_urbs_ = static_cast<unsigned int>(urbs_value);
	lock_settle_ms_ = static_cast<unsigned int>(settle_value);
	if (!packets || packets > (std::numeric_limits<std::uint32_t>::max)() / 188U ||
	    !max_urbs_ || max_urbs_ > 64)
		return -EINVAL;
	receiver_packets_ = packets;

	static const struct em2874_ops ops = {
		&Fsusb2nDevice::ControlCallback,
		&Fsusb2nDevice::NowCallback,
		&Fsusb2nDevice::SleepCallback,
		&Fsusb2nDevice::LogCallback,
	};
	em2874_init(&em2874_dev_, &ops, this, 0);

	int ret;
	{
		std::lock_guard<std::mutex> bus_lock(bus_mutex_);
		ret = em2874_init_bridge(&em2874_dev_);
		if (ret) {
			msg_err("FSUSB2N bridge setup failed: %d\n", ret);
			return ret;
		}
		bridge_open_ = true;
		/*
		 * 観測した順序では、カードのリセット (GPIO を 7e にする手順を含む) が、チューナーの識別より前にある。
		 * カードを使わなくても省略できるかは未確認 (--no-card では識別が -ENXIO で失敗した) のため、
		 * カードの失敗 (抜去など) は、受信を妨げず、記録だけにする。
		 */
		const int card_ret = em2874_card_reset(&em2874_dev_);
		if (card_ret)
			msg_warn("FSUSB2N %s: card reset at start failed: %d\n", dev_.device_name, card_ret);
		else
			em2874_dev_.card.rx_len = em2874_dev_.card.rx_pos = 0;
		ret = fsusb2n_rx_identify(&em2874_dev_);
		if (ret) {
			msg_err("FSUSB2N identify failed: %d\n", ret);
			em2874_shutdown(&em2874_dev_);
			bridge_open_ = false;
			return ret;
		}
	}

	if (t230c_ts_sync_init(&sync_, sync_buffer_, sizeof(sync_buffer_)))
		return -EINVAL;
	stream_bus_.dev = &dev_;
	stream_bus_.type = ITEDTV_BUS_USB;
	stream_bus_.usb.dev = &usb_dev_;
	stream_bus_.usb.ctrl_timeout = kControlTimeoutMs;
	stream_bus_.usb.streaming.endpoint = kStreamEndpoint;
	stream_bus_.usb.streaming.urb_buffer_size = kStreamBufferSize;
	stream_bus_.usb.streaming.urb_num = max_urbs_;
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
	if (!buffer_->Alloc(static_cast<std::size_t>(receiver_packets_) * 188U))
		return -ENOMEM;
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
	msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE,
		   "FSUSB2N ready: host_index=%s\n", dev_.device_name);
	return 0;
}

void Fsusb2nDevice::Term()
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
		card_open_ = false;
		failed_buffer = buffer_;
	}
	if (failed_buffer)
		failed_buffer->NotifyStreamFailure();
	/* 機器が残っている間に、観測した順序で閉じる (停止の要求は、成否にかかわらず停止済みとして扱う)。 */
	if (bridge_open_) {
		/*
		 * tuned_ は、Close() と SetFrequency() が mutex_ の下で読み書きする。抜去と重なっても競合しないよう、bus_mutex_ とは
		 * 入れ子にせず (取得順は mutex_、bus_mutex_ の順)、mutex_ の下で別に読み書きする。
		 */
		bool was_tuned;
		{
			std::lock_guard<std::recursive_mutex> lock(mutex_);
			was_tuned = tuner_active_;
		}
		{
			std::lock_guard<std::mutex> lock(bus_mutex_);
			if (available_) {
				if (was_tuned)
					fsusb2n_rx_standby(&em2874_dev_);
				em2874_shutdown(&em2874_dev_);
			}
			bridge_open_ = false;
		}
		std::lock_guard<std::recursive_mutex> lock(mutex_);
		tuned_ = false;
		tuner_active_ = false;
	}
	available_ = false;
	{
		std::lock_guard<std::recursive_mutex> lock(mutex_);
		if (bus_initialized_) {
			itedtv_bus_term(&stream_bus_);
			bus_initialized_ = false;
		}
#if defined(_WIN32) || defined(_WIN64)
		if (control_event_) {
			CloseHandle(control_event_);
			control_event_ = nullptr;
		}
#endif
		/* 受信機の破棄は、クライアントの Close() を待つため、機材のロックを解いてから行う。 */
		receiver = std::move(receiver_);
		buffer_.reset();
	}
	{
		std::lock_guard<std::mutex> lock(bus_mutex_);
		em2874_set_available(&em2874_dev_, false);
	}
	receiver.reset();
}

void Fsusb2nDevice::SetAvailability(bool available)
{
	std::shared_ptr<ReceiverBase::StreamBuffer> failed_buffer;
	{
		std::lock_guard<std::recursive_mutex> lock(mutex_);
		available_ = available;
		if (!available) {
			card_open_ = false;
			failed_buffer = buffer_;
		}
	}
	if (!available) {
		/* 進行中の操作を回収してから、共通層の状態 (GPIO の記録、カードの受信バッファ) を捨てる。 */
		std::lock_guard<std::mutex> lock(bus_mutex_);
		em2874_set_available(&em2874_dev_, false);
		/*
		 * OpenCard() は bus_mutex_ の中で available_ を確かめた後に card_open_ を真にする。上の無効化の後でこのロックを待つ間に
		 * OpenCard() が先に取っていると、真が残り、切断の後も DetectCard() がカードありを返す。ロックを得てから、改めて落とす。
		 */
		card_open_ = false;
	}
	if (failed_buffer)
		failed_buffer->NotifyStreamFailure();
}

ReceiverBase *Fsusb2nDevice::GetReceiver(int id) const
{
	if (id != 0)
		throw std::out_of_range("receiver id out of range");
	return receiver_.get();
}

/* 選局の後に、TS を有効にし (0x5f)、代替設定 1 にして、転送を出す。この順序は観測による。 */
int Fsusb2nDevice::StartUsbStream()
{
	if (!available_ || !bus_initialized_ || !tuned_)
		return -ENODEV;
	if (streaming_)
		return stream_failed_ ? -EIO : 0;
	stream_failed_ = false;
	/* 止めている間に信号が落ちて戻ったとき、古いロックの時刻では安定待ちが足りない。再開は、ロックを確かめ直す */
	if (lock_stale_) {
		u8 state = 0;
		int ret;
		{
			std::lock_guard<std::mutex> bus_lock(bus_mutex_);
			em2874_set_deadline(&em2874_dev_, ~static_cast<u64>(0));
			ret = NoteResult(fsusb2n_rx_read_state(&em2874_dev_, &state));
		}
		if (ret)
			return ret;
		lock_seen_ = state >= FSUSB2N_DEMOD_STATE_LOCKED;
		if (lock_seen_)
			lock_time_ = std::chrono::steady_clock::now();
	}
	/* 選局の直後は、ロックから一定の時間が経つまで待つ (ロックしていない搬送波は待たない) */
	if (lock_seen_) {
		const auto until = lock_time_ + std::chrono::milliseconds(lock_settle_ms_);
		const auto now = std::chrono::steady_clock::now();
		if (now < until)
			std::this_thread::sleep_for(until - now);
	}
	/*
	 * ここから先の失敗は、次の開始でロックを読み直す (失敗の間に、信号が落ちて戻ることがある)。選局の直後の最初の開始が
	 * 成功するときは、選局時のロックの時刻を使う。
	 */
	lock_stale_ = true;
	/* 前のチャンネルの端数を、次へ引き継がない */
	t230c_ts_sync_reset(&sync_);
	/* 機器の FIFO に残った前の TS を捨てる (理由と実測は FSUSB2N_TS_START_DISCARD_BYTES)。受信の通知の開始より前に設定する。 */
	start_discard_remaining_ = FSUSB2N_TS_START_DISCARD_BYTES;
	int ret;
	{
		std::lock_guard<std::mutex> bus_lock(bus_mutex_);
		em2874_set_deadline(&em2874_dev_, ~static_cast<u64>(0));
		ret = NoteResult(em2874_ts_enable(&em2874_dev_, true));
	}
	if (ret) {
		/* 書き込みが失敗を返しても、機器側では TS が有効になっていることがある (応答だけが時間切れの場合)。次の停止で無効化する */
		stop_pending_ = true;
		return ret;
	}
	ret = SetAltSetting(kTsAltStart);
	if (!ret)
		ret = itedtv_bus_start_streaming(&stream_bus_, StreamHandler, this);
	/*
	 * 初回の転送を投入した後、戻る前に、最初の完了エラーをワーカーが処理していることがある。その失敗は配信側へ通知済みで、
	 * 選局を成功として確定すると、データ接続が空のバッファーから失敗を受けて閉じる。確定の前に判定し、止めて失敗を返す。
	 */
	if (!ret) {
		/*
		 * 失敗の記録と、公開の開始を同じロックで判定する。分けると、確認の後、公開の前に起きたワーカーの失敗を見ないまま、
		 * 選局が成功を返す。
		 */
		bool failed;
		{
			std::lock_guard<std::mutex> commit_lock(stream_commit_mutex_);
			failed = stream_failed_;
			if (!failed)
				publish_enabled_ = true;
		}
		if (failed) {
			(void)itedtv_bus_stop_streaming(&stream_bus_);
			ret = -EIO;
		}
	}
	if (ret) {
		publish_enabled_ = false;
		const int alt = SetAltSetting(kTsAltStop);
		int step;
		{
			std::lock_guard<std::mutex> bus_lock(bus_mutex_);
			step = em2874_ts_enable(&em2874_dev_, false);
		}
		/* 後処理も失敗したときは、機器側が動いたままになる。停止の再試行 (stop_pending_) に残す */
		stop_pending_ = alt || step;
		/* 開始の途中で完了した転送が、新チャンネルの TS を配信バッファーへ書いていることがある。失敗した選局の後には残さない */
		if (buffer_)
			buffer_->Purge();
		return ret;
	}
	streaming_ = true;
	stop_pending_ = false;
	/* 開始が成功したときだけ、ロックの確認を済んだことにする */
	lock_stale_ = false;
	return 0;
}

/* 読み出しを止め、機器の TS も止める。 */
int Fsusb2nDevice::StopUsbStream()
{
	int ret = 0;
	publish_enabled_ = false;
	if (bus_initialized_ && streaming_)
		ret = itedtv_bus_stop_streaming(&stream_bus_);
	/* URB の停止が済んでいても、機器側の停止 (TS の無効化、alt 0) が失敗したままなら、機器側の手順をやり直す */
	const bool device_stop = streaming_ || stop_pending_;
	if (streaming_)
		lock_stale_ = true;
	streaming_ = false;
	stop_pending_ = false;
	if (device_stop && available_) {
		{
			std::lock_guard<std::mutex> bus_lock(bus_mutex_);
			em2874_set_deadline(&em2874_dev_, ~static_cast<u64>(0));
			const int step = NoteResult(em2874_ts_enable(&em2874_dev_, false));
			if (step)
				stop_pending_ = true;
			if (!ret)
				ret = step;
		}
		const int alt = SetAltSetting(kTsAltStop);
		if (alt)
			stop_pending_ = true;
		if (!ret)
			ret = alt;
	}
	return ret;
}

/* 失敗の記録は、開始の確定 (StartUsbStream) と同じロックで行う。 */
void Fsusb2nDevice::MarkStreamFailed()
{
	std::lock_guard<std::mutex> lock(stream_commit_mutex_);
	stream_failed_ = true;
}

void Fsusb2nDevice::EmitPacket(void *context, const t230c_ts_u8 *packet)
{
	auto &device = *static_cast<Fsusb2nDevice *>(context);
	std::size_t length = T230C_TS_PACKET_SIZE;
	if (!device.buffer_->Write(packet, length)) {
		device.MarkStreamFailed();
		device.buffer_->NotifyStreamFailure();
	}
}

int Fsusb2nDevice::StreamHandler(void *context, void *data, u32 size)
{
	auto &device = *static_cast<Fsusb2nDevice *>(context);
	if (!data) {
		device.MarkStreamFailed();
		if (device.buffer_)
			device.buffer_->NotifyStreamFailure();
		return -EIO;
	}
	/* バルク転送は、長さ 0 で正常に完了することがある。データのない完了として扱い、受信の失敗にしない */
	if (!size)
		return 0;
	if (size > kStreamBufferSize) {
		device.MarkStreamFailed();
		if (device.buffer_)
			device.buffer_->NotifyStreamFailure();
		return -EOVERFLOW;
	}
	if (!device.buffer_ || !device.available_)
		return -ENODEV;
	/* 1 回の転送は、188 バイトの境界と一致するとは限らない。端数は同期層が次の転送へ持ち越す。 */
	const t230c_ts_u8 *payload = static_cast<const t230c_ts_u8 *>(data);
	if (device.start_discard_remaining_) {
		const std::size_t discard = (std::min)(device.start_discard_remaining_, static_cast<std::size_t>(size));
		device.start_discard_remaining_ -= discard;
		payload += discard;
		size -= static_cast<u32>(discard);
	}
	/* 開始が確定するまでは、TS を配信側へ渡さない (開始が失敗したとき、送信済みの TS を回収できないため) */
	if (!device.publish_enabled_)
		return 0;
	if (size)
		t230c_ts_sync_push(&device.sync_, payload, size, EmitPacket, &device);
	if (device.stream_failed_)
		return -ENOBUFS;
	device.buffer_->NotifyWrite();
	return 0;
}

/* ---- 内蔵カード (T=1 のブロックを、解釈せずに共通層へ受け渡す) ---- */

/*
 * 期限つきの bus_mutex_。選局が約 1.4 秒保持している間も、期限で諦める (std::mutex には時間切れ付きの取得がないため、
 * 短い間隔で取り直す。カードの I/O は 10 ms 以上かかる操作で、この待ちは問題にならない)。
 * deadline_ms が 0 のときは、期限なしで待つ。取得できなかったときは、owns_lock() が偽の値を返す。
 */
std::unique_lock<std::mutex> Fsusb2nDevice::LockBusUntil(std::uint64_t deadline_ms)
{
	std::unique_lock<std::mutex> lock(bus_mutex_, std::defer_lock);
	if (!deadline_ms) {
		lock.lock();
		return lock;
	}
	while (!lock.try_lock()) {
		if (NowCallback(nullptr) >= deadline_ms)
			return lock;
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	/* 期限の直前の取得が失敗し、期限の後の取得が成功することがある。期限の後は、状態を変える前に断る */
	if (NowCallback(nullptr) >= deadline_ms)
		lock.unlock();
	return lock;
}

/*
 * RESET か WRITE がロック待ちで失敗したとき、共通層が前の応答を捨てる前に戻る。失敗を記録し、次にロックを取った操作が
 * 前の応答を捨てる (捨てないと、失敗した要求の後の READ が、前の要求の応答を返す)。呼び出し側は bus_mutex_ を持つ。
 */
void Fsusb2nDevice::DropStaleCardResponse()
{
	if (card_rx_stale_.exchange(false)) {
		em2874_dev_.card.rx_len = 0;
		em2874_dev_.card.rx_pos = 0;
	}
	/* RESET がロック待ちで失敗した。前のセッションの ready が残らないよう、無効にする (成功した RESET で復旧する) */
	if (card_session_stale_.exchange(false)) {
		em2874_dev_.card.rx_len = 0;
		em2874_dev_.card.rx_pos = 0;
		em2874_dev_.card.ready = false;
	}
}

int Fsusb2nDevice::OpenCard()
{
	if (!available_ || !initialized_)
		return -ENODEV;
	std::lock_guard<std::mutex> lock(bus_mutex_);
	if (!available_)
		return -ENODEV;
	/* 重複した open は、有効なセッションの期限と失敗の記録へ触れずに断る */
	if (card_open_)
		return -EALREADY;
	/* 前のセッションの期限と、失敗の記録を、新しいセッションへ持ち越さない。公開 (card_open_) より前に消す */
	card_deadline_ms_ = 0;
	card_rx_stale_ = false;
	card_session_stale_ = false;
	card_session_++;
	card_open_ = true;
	return 0;
}

void Fsusb2nDevice::CloseCard()
{
	std::lock_guard<std::mutex> lock(bus_mutex_);
	if (!card_open_)
		return;
	/* 共通層には、カードだけの電源断がない (終了の手順がチューナーと共有する GPIO を使う)。受信バッファだけを捨てる。 */
	em2874_dev_.card = {};
	card_deadline_ms_ = 0;
	card_session_++;
	card_open_ = false;
}

/* カードの有無を知るレジスターは未確認。内蔵のカードがあるものとして扱い、不在は、リセットの失敗 (-EIO) で現れる。 */
int Fsusb2nDevice::DetectCard(bool &detected)
{
	if (!card_open_)
		return -ENODEV;
	detected = true;
	return 0;
}

int Fsusb2nDevice::ResetCard()
{
	if (!card_open_)
		return -ENODEV;
	const std::uint64_t session = card_session_;
	const std::uint64_t deadline_ms = card_deadline_ms_.exchange(0);
	auto lock = LockBusUntil(deadline_ms);
	if (!lock.owns_lock()) {
		if (card_session_ == session) {
			card_rx_stale_ = true;
			card_session_stale_ = true;
		}
		return -ETIMEDOUT;
	}
	/* ロックを待つ間にセッションが終わり、次のセッションが始まっていることがある。古い要求を新しいセッションへ送らない */
	if (!card_open_ || card_session_ != session)
		return -ENODEV;
	DropStaleCardResponse();
	em2874_set_deadline(&em2874_dev_, deadline_ms ? deadline_ms : ~static_cast<u64>(0));
	const int ret = NoteResult(em2874_card_reset(&em2874_dev_));
	em2874_set_deadline(&em2874_dev_, ~static_cast<u64>(0));
	if (ret)
		msg_warn("FSUSB2N %s: ResetCard failed: %d\n", dev_.device_name, ret);
	return ret;
}

/* 通信の速度は、機器が扱う (観測した IFS と APDU は、速度の指定なしで往復した)。要求は受け付けるだけ。 */
int Fsusb2nDevice::SetCardBaudrate(std::uint32_t baudrate)
{
	if (!card_open_)
		return -ENODEV;
	if (baudrate != 9600 && baudrate != 19200 && baudrate != 38400)
		return -EINVAL;
	return 0;
}

int Fsusb2nDevice::IsCardDataReady(bool &ready)
{
	if (!card_open_)
		return -ENODEV;
	/* 選局が bus_mutex_ を長く保持している間は、期限で諦める。取れた後も、期限後の応答照会を成功として返さない */
	const std::uint64_t session = card_session_;
	const std::uint64_t deadline_ms = card_deadline_ms_.exchange(0);
	auto lock = LockBusUntil(deadline_ms);
	if (!lock.owns_lock())
		return -ETIMEDOUT;
	if (!card_open_ || card_session_ != session)
		return -ENODEV;
	DropStaleCardResponse();
	if (deadline_ms && NowCallback(nullptr) >= deadline_ms)
		return -ETIMEDOUT;
	return em2874_card_rx_ready(&em2874_dev_, &ready);
}

int Fsusb2nDevice::ReadCardData(std::uint8_t *buf, std::uint8_t &len)
{
	if (!card_open_)
		return -ENODEV;
	if (!buf)
		return -EINVAL;
	/* 期限後は、受信バッファの位置を進めずに断る (応答は残り、次の期限つきの読み出しで取れる) */
	const std::uint64_t session = card_session_;
	const std::uint64_t deadline_ms = card_deadline_ms_.exchange(0);
	auto lock = LockBusUntil(deadline_ms);
	if (!lock.owns_lock())
		return -ETIMEDOUT;
	if (!card_open_ || card_session_ != session)
		return -ENODEV;
	DropStaleCardResponse();
	if (deadline_ms && NowCallback(nullptr) >= deadline_ms)
		return -ETIMEDOUT;
	return em2874_card_read(&em2874_dev_, buf, &len);
}

int Fsusb2nDevice::WriteCardData(const std::uint8_t *buf, std::uint8_t len)
{
	if (!card_open_)
		return -ENODEV;
	if (!buf)
		return -EINVAL;
	const std::uint64_t session = card_session_;
	const std::uint64_t deadline_ms = card_deadline_ms_.exchange(0);
	auto lock = LockBusUntil(deadline_ms);
	if (!lock.owns_lock()) {
		if (card_session_ == session)
			card_rx_stale_ = true;
		return -ETIMEDOUT;
	}
	/* ロックを待つ間にセッションが終わり、次のセッションが始まっていることがある。古い要求を新しいセッションへ送らない */
	if (!card_open_ || card_session_ != session)
		return -ENODEV;
	DropStaleCardResponse();
	em2874_set_deadline(&em2874_dev_, deadline_ms ? deadline_ms : ~static_cast<u64>(0));
	const int ret = NoteResult(em2874_card_write(&em2874_dev_, buf, len));
	em2874_set_deadline(&em2874_dev_, ~static_cast<u64>(0));
	if (ret)
		msg_warn("FSUSB2N %s: WriteCardData failed: %d\n", dev_.device_name, ret);
	return ret;
}

int Fsusb2nDevice::SetCardIoTimeout(std::uint32_t timeout_ms)
{
	if (!card_open_)
		return -ENODEV;
	/*
	 * 選局は約 1.4 秒、bus_mutex_ を保持する。保存だけのためにこのロックを待つと、1 秒の期限の状態照会が、
	 * 期限で戻れない。期限は bus_mutex_ とは別に保存し、使う操作がロックを得た後に確かめる。
	 */
	const std::uint64_t deadline_ms = NowCallback(nullptr) + timeout_ms;
	/* 期限切れの設定は保存しない (次の操作が、前の期限で失敗する) */
	if (NowCallback(nullptr) >= deadline_ms)
		return -ETIMEDOUT;
	card_deadline_ms_ = deadline_ms;
	/* 保存の間に抜去やカードの終了があったときは、期限を残して成功を返さない (OpenCard が、新しいセッションの前に消す) */
	if (!available_ || !card_open_) {
		card_deadline_ms_ = 0;
		return -ENODEV;
	}
	return 0;
}

/* ---- 受信機 ---- */

/*
 * クライアントの接続は、機材の抜去の後にも、受信機の Close() を呼ぶ。Close() が戻るまで受信機を破棄しないと、
 * 破棄済みのオブジェクトの仮想関数を呼ぶ。他の機種の受信機と同じ契約。
 */
Fsusb2nDevice::Receiver::~Receiver()
{
	std::unique_lock<std::recursive_mutex> lock(parent_.mutex_);
	parent_.close_cond_.wait(lock, [this] { return !parent_.client_open_; });
}

int Fsusb2nDevice::Receiver::Open()
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	if (!parent_.available_ || !parent_.bridge_open_)
		return -ENODEV;
	if (parent_.receiver_open_)
		return -EALREADY;
	parent_.receiver_open_ = true;
	parent_.client_open_ = true;
	return 0;
}

void Fsusb2nDevice::Receiver::Close()
{
	SetCapture(false);
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	/*
	 * 次のクライアントが、前のセッションのチャンネルの TS を受け取らないようにする。tuned_ を残すと、OpenTuner() が
	 * 初回の選局より前に呼ぶ SetCapture(true) で、前のチャンネルの受信が再開する。未読の TS も捨てる。
	 */
	parent_.tuned_ = false;
	parent_.tune_unconfirmed_ = false;
	parent_.lock_seen_ = false;
	parent_.lock_stale_ = false;
	/*
	 * 読み書きが止まらず捨てられなかったときも、閉じる処理は進める。次のセッションの最初の選局が、周波数を書く前に期限つきの Purge() を
	 * 行い、捨てられなければ選局を失敗させるため、古い TS は選局後の配信へ混ざらない。
	 */
	if (parent_.buffer_ && !parent_.buffer_->Purge())
		msg_log_at(PX4_LOG_WARN, PX4_LOG_CAT_TS, "FSUSB2N Close: failed to purge the stream buffer\n");
	parent_.receiver_open_ = false;
	parent_.client_open_ = false;
	parent_.close_cond_.notify_all();
}

int Fsusb2nDevice::Receiver::SetLnbVoltage(std::int32_t voltage)
{
	return voltage == 0 ? 0 : -ENOSYS;
}

int Fsusb2nDevice::Receiver::PrepareTune()
{
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	if (params_.system != SystemType::ISDB_T)
		return -ENOSYS;
	if (params_.bandwidth && params_.bandwidth != 6)
		return -EINVAL;
	/* 周波数から UHF のチャンネルを求める。中心から外れた周波数、UHF の外 (VHF、CATV) は選局しない。 */
	return fsusb2n_tuner_channel_from_khz(params_.freq, &channel_);
}

int Fsusb2nDevice::Receiver::SetFrequency()
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	const bool resume = parent_.streaming_;
	int ret = 0;
	/* 前の停止が機器側で完了していないとき (stop_pending_) も、止め直してから選局を書く。止められなければ、選局へ進まない */
	if (resume || parent_.stop_pending_)
		ret = parent_.StopUsbStream();
	if (!ret && parent_.buffer_ && !parent_.buffer_->Purge(parent_.deadline_))
		ret = -EIO;
	if (!ret) {
		/* 周波数を書き換える直前に、前のチャンネルの状態を無効にする (書き換え前の失敗では、前のチャンネルの設定が残る) */
		parent_.tuned_ = false;
		parent_.tune_unconfirmed_ = false;
		parent_.lock_seen_ = false;
		parent_.lock_stale_ = false;
		/* 選局の列は、待ちを含めて約 1.4 秒。この間、カードの操作は bus_mutex_ を待つ。 */
		std::lock_guard<std::mutex> bus_lock(parent_.bus_mutex_);
		em2874_set_deadline(&parent_.em2874_dev_, ~static_cast<u64>(0));
		/* 書き込みの途中で失敗しても、チューナーは動き出していることがあるため、閉じるときに待機を送る */
		parent_.tuner_active_ = true;
		ret = parent_.NoteResult(fsusb2n_rx_tune(&parent_.em2874_dev_, channel_));
		if (!ret) {
			parent_.tuned_ = true;
			/* TuneOverride が、選局の成功 (ロックの確認と受信の再開) を返すときに解除する */
			parent_.tune_unconfirmed_ = true;
		}
	}
	if (resume) {
		if (ret && parent_.tuned_) {
			/*
			 * 周波数を書き換える前に失敗した。前のチャンネルのまま設定が残っているため、その受信を戻す。
			 * 戻せなければ、配信側は TS を待ち続けてしまうため、受信の異常として通知する。選局の失敗 (ret) は保つ。
			 */
			if (parent_.StartUsbStream() && parent_.buffer_)
				parent_.buffer_->NotifyStreamFailure();
		} else if (parent_.defer_restart_) {
			/* TuneOverride が、ロックを確認してから再開する */
			parent_.restart_pending_ = true;
		} else {
			const int restart_ret = parent_.StartUsbStream();
			if (!ret)
				ret = restart_ret;
		}
	}
	return ret;
}

int Fsusb2nDevice::Receiver::CheckLock(bool &locked)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	locked = false;
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	if (!parent_.tuned_)
		return 0;
	std::lock_guard<std::mutex> bus_lock(parent_.bus_mutex_);
	em2874_set_deadline(&parent_.em2874_dev_, ~static_cast<u64>(0));
	u8 state = 0;
	const int ret = parent_.NoteResult(fsusb2n_rx_read_state(&parent_.em2874_dev_, &state));
	if (!ret)
		locked = state >= FSUSB2N_DEMOD_STATE_LOCKED;
	/* 未ロックを確認したら安定待ちの起点を捨てる。古い時刻のまま受信を再開すると、待たずに TS を有効にする。 */
	if (!ret && !locked)
		parent_.lock_seen_ = false;
	if (!ret && locked && !parent_.lock_seen_) {
		parent_.lock_seen_ = true;
		parent_.lock_time_ = std::chrono::steady_clock::now();
	}
	return ret;
}

int Fsusb2nDevice::Receiver::SetCapture(bool capture)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	if (capture == parent_.buffer_started_) {
		/* USB の異常 (ワーカーの転送エラー) が記録されたまま、稼働中として成功を返さない */
		if (capture && parent_.streaming_ && parent_.stream_failed_)
			return -EIO;
		/* 受信中の選局で USB の受信の再開に失敗すると、buffer_started_ は真のまま、streaming_ は偽になる。 */
		if (capture && !parent_.streaming_ && parent_.tuned_ && !parent_.tune_unconfirmed_)
			return parent_.StartUsbStream();
		/* 前の SetCapture(false) で機器側の停止だけが失敗していたときは、やり直す */
		if (!capture && parent_.stop_pending_)
			return parent_.StopUsbStream();
		return 0;
	}
	if (capture) {
		parent_.buffer_->Start();
		parent_.buffer_started_ = true;
		/* 選局の前の開始は、TS を流さない。選局の完了 (TuneOverride) が、受信を始める。 */
		if (!parent_.tuned_ || parent_.tune_unconfirmed_)
			return 0;
		const int ret = parent_.StartUsbStream();
		if (ret) {
			parent_.buffer_started_ = false;
			parent_.buffer_->Stop();
		}
		return ret;
	}
	const int ret = parent_.StopUsbStream();
	parent_.buffer_started_ = false;
	parent_.buffer_->Stop();
	return ret;
}

/* 信号品質を読むレジスターは、観測した録画中の読み出し (0x45〜0x47) の意味が未確認のため、対応しない。 */
int Fsusb2nDevice::Receiver::ReadStat(command::StatType, std::int32_t &)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	return -ENOSYS;
}

int Fsusb2nDevice::Receiver::SetStreamId()
{
	return -ENOSYS;
}

bool Fsusb2nDevice::Receiver::TuneOverride(std::uint32_t timeout, bool &result)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	result = false;
	const auto start = std::chrono::steady_clock::now();
	parent_.deadline_ = start + std::chrono::milliseconds(timeout);
	const std::uint64_t tune_start_ms = msg_now_ms();
	int ret = PrepareTune();
	parent_.defer_restart_ = true;
	parent_.restart_pending_ = false;
	if (!ret)
		ret = SetFrequency();
	parent_.defer_restart_ = false;
	const std::uint64_t freq_done_ms = msg_now_ms();
	bool locked = false;
	while (!ret && std::chrono::steady_clock::now() < parent_.deadline_) {
		ret = CheckLock(locked);
		/* バスの待ちや読み出しの最中に期限を超えたときは、そのロックを受理しない (選局の列は中断しない) */
		if (!ret && locked && std::chrono::steady_clock::now() >= parent_.deadline_)
			locked = false;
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
	/*
	 * ロックの確認までの時間は、受信の再開 (ロックからの安定待ちを含む) の前に確定する。選局の時間の内訳は、最初の TS が届く前に
	 * 用意する。再開の後だと、再開の直後に届いた TS の後で用意することになり、その選局の内訳が出ない。
	 */
	const bool timing_armed = !ret && locked;
	if (timing_armed) {
		stream_buf_->ArmTuneTiming(tune_start_ms, freq_done_ms - tune_start_ms,
					   msg_now_ms() - tune_start_ms,
					   params_.system, params_.freq);
	}
	/*
	 * 選局で止めた受信は、ロックを確認できたときだけ再開する。ロックしなかった周波数の TS は、選局の失敗をクライアントへ返した後に
	 * 流さない (後からロックした別の周波数の TS が、現在のチャンネルとして届く)。受信中だった状態 (SetCapture) は保つ。
	 */
	if (parent_.restart_pending_) {
		parent_.restart_pending_ = false;
		if (!ret)
			ret = parent_.StartUsbStream();
	} else if (!ret && locked && parent_.buffer_started_ && !parent_.streaming_) {
		/* 選局の前に SetCapture(true) が済んでいた場合 (TS は、選局の完了から流す) */
		ret = parent_.StartUsbStream();
	}
	result = !ret && locked;
	/*
	 * 選局の失敗をクライアントへ返した後は、ロックを確認できた周波数でも、受信の再開に失敗していれば、SetCapture(true) から流さない
	 * (クライアントは、失敗前のチャンネルを保持している)。選局し直せば、回復する。
	 */
	if (result)
		parent_.tune_unconfirmed_ = false;
	if (!result) {
		stream_buf_->CancelTuneTiming();
		msg_log_at(ret == -ECANCELED ? PX4_LOG_DEBUG : PX4_LOG_WARN,
			   PX4_LOG_CAT_TS,
			   "FSUSB2N tune failed: freq_khz=%u locked=%u result=%d\n",
			   params_.freq, locked ? 1U : 0U, ret);
	}
	parent_.deadline_ = (std::chrono::steady_clock::time_point::max)();
	return true;
}

} // namespace px4
