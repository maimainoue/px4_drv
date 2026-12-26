// SPDX-License-Identifier: GPL-2.0-only

#include "dt181_device.hpp"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <new>
#include <random>
#include <thread>

#if defined(__APPLE__) || defined(PX4_USERLAND)
#include <libusb.h>
#include <exe_path.h>
#endif

#include "msg.h"
#include "util.hpp"

namespace px4 {
namespace {
	/* TS の読み出しは 32 KiB (復号器が 1 回に処理する塊の上限と同じ) の URB を使う。 */
	constexpr unsigned int kStreamBufferSize = 32768;
	constexpr std::uint8_t kStreamEndpoint = DT181_EP_TS_IN;
	/* ファームウェア束 (P181A1) の全体の大きさ。セクションごとの長さは dt181_core.h と fwtool/dt181fw.h の値。 */
	constexpr std::size_t kBundleSize = 699773;
	constexpr std::size_t kBootstrapSize = 16;
	constexpr std::size_t kValidationSize = 64;
	constexpr char kBundleMagic[8] = { 'P', '1', '8', '1', 'A', '1', '\0', '\0' };

	std::uint32_t ReadLe32(const std::uint8_t *p)
	{
		return static_cast<std::uint32_t>(p[0]) |
			(static_cast<std::uint32_t>(p[1]) << 8) |
			(static_cast<std::uint32_t>(p[2]) << 16) |
			(static_cast<std::uint32_t>(p[3]) << 24);
	}
}

class Dt181Device::Receiver final : public ReceiverBase {
public:
	explicit Receiver(Dt181Device &parent) : ReceiverBase(0), parent_(parent) {}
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
	Dt181Device &parent_;
	/* TuneOverride が受けた要求期限 (ms)。SetFrequency が消費する。0 は期限なし */
	std::uint32_t tune_timeout_ms_ = 0;
	/* TuneOverride が要求を受けた時刻。受信の停止などで消費した分を、期限から差し引く */
	std::uint64_t tune_begin_ms_ = 0;
};

Dt181Device::Dt181Device(const std::wstring &path,
			 const DeviceDefinition &definition,
			 std::uintptr_t index,
			 ReceiverManager &receiver_manager)
	: DeviceBase(path, definition, index, receiver_manager),
	  card_link_([this](const std::uint8_t *apdu, std::size_t apdu_len,
			    std::uint8_t *response, std::size_t response_capacity,
			    std::size_t &response_len) {
		  return RelayCardApdu(apdu, apdu_len, response, response_capacity, response_len);
	  })
{
	if (definition.receivers.size() != 1 || definition.receivers[0].index != 0 ||
	    definition.receivers[0].systems != SystemType::ISDB_T)
		throw DeviceError("DT181 requires exactly one ISDB-T receiver.");
}

Dt181Device::~Dt181Device()
{
	Term();
}

/*
 * ファームウェアのファイルは利用者が用意する。設定の相対パスは実行ファイルの場所を基準にする
 * (TBS 5530 と同じ)。束 (P181A1) の形式は厳密に確かめ、大きさやセクション長が 1 つでも合わない
 * 束は、転送を一切送らずに失敗にする (版の異なる validation を機器が却下することは確認済みで、
 * 形式の違う束を FPGA 投入へ進める理由がない)。
 */
int Dt181Device::LoadFirmware()
{
	std::wstring name = device_def_.configs.Get(L"Dt181Firmware", L"dt181.bin");
	std::filesystem::path file(name);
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
		msg_err("DT181: firmware file not found: %s (extract dt181.bin from the vendor application with fwtool)\n",
			file.string().c_str());
		return -ENOENT;
	}
	const std::vector<std::uint8_t> bundle((std::istreambuf_iterator<char>(stream)),
					       std::istreambuf_iterator<char>());
	if (bundle.size() != kBundleSize) {
		msg_err("DT181: unexpected firmware bundle size %zu (expected %zu)\n",
			bundle.size(), kBundleSize);
		return -EINVAL;
	}
	if (std::memcmp(bundle.data(), kBundleMagic, sizeof(kBundleMagic)) != 0) {
		msg_err("DT181: firmware bundle magic is not P181A1\n");
		return -EINVAL;
	}
	const std::uint32_t fpga_len = ReadLe32(bundle.data() + 8);
	const std::uint32_t bootstrap_len = ReadLe32(bundle.data() + 12);
	const std::uint32_t validation_len = ReadLe32(bundle.data() + 16);
	if (fpga_len != DT181_FPGA_SIZE || bootstrap_len != kBootstrapSize ||
	    validation_len != kValidationSize) {
		msg_err("DT181: unexpected firmware section sizes fpga=%u bootstrap=%u validation=%u\n",
			fpga_len, bootstrap_len, validation_len);
		return -EINVAL;
	}
	const std::uint8_t *section = bundle.data() + 20;
	fpga_.assign(section, section + fpga_len);
	section += fpga_len;
	std::memcpy(bootstrap_.data(), section, bootstrap_len);
	section += bootstrap_len;
	std::memcpy(validation_.data(), section, validation_len);
	return 0;
}

int Dt181Device::Init()
{
	std::lock_guard<std::recursive_mutex> lock(mutex_);
	if (initialized_)
		return -EALREADY;
	const auto &config = device_def_.configs;
	const unsigned int packets = util::wtoui(config.Get(L"ReceiverMaxPackets", L"16384"));
	max_urbs_ = util::wtoui(config.Get(L"Dt181MaxUrbs", L"16"));
	if (!packets || packets > (std::numeric_limits<std::uint32_t>::max)() / 188U ||
	    !max_urbs_ || max_urbs_ > 64)
		return -EINVAL;
	receiver_packets_ = packets;

	/*
	 * 受信のモード。device は機器内蔵のカードで復号した TS、raw は復号しない全 TS、raw_fix は raw に
	 * スクランブルフラグを書き戻した TS (設計 D4、D6)。値が 3 つ以外のときは、device へ黙って
	 * 切り替えず失敗にする (利用者が raw を受信しているつもりで、復号済みの TS を録画し続けるため)。
	 * raw_fix がカードを必要とするかは、カードの有無が読めるセッション確立の後に確かめる。
	 */
	const std::wstring stream_mode = config.Get(L"Dt181StreamMode", L"device");
	if (stream_mode == L"device")
		stream_mode_ = StreamMode::kDevice;
	else if (stream_mode == L"raw")
		stream_mode_ = StreamMode::kRaw;
	else if (stream_mode == L"raw_fix")
		stream_mode_ = StreamMode::kRawFix;
	else {
		msg_err("DT181: invalid Dt181StreamMode (expected device, raw or raw_fix)\n");
		return -EINVAL;
	}

	int ret = LoadFirmware();
	if (ret)
		return ret;

	static const struct dt181_ops ops = {
		&Dt181Device::BulkOutCallback,
		&Dt181Device::BulkInCallback,
		&Dt181Device::SleepCallback,
		&Dt181Device::NowCallback,
		&Dt181Device::LogCallback,
		&Dt181Device::RandCallback,
	};
	dt181_dev_init(&core_, &ops, this);

	/*
	 * 初期化の順序は実機で確認した制約。FPGA が未構成の状態でコマンド経路へパケットを送ると
	 * FX2 のエンドポイントが詰まり、回復は USB リセットか抜き差しになる。そのため、電源投入と
	 * FPGA 投入 (dt181_power) が完了するまで、セッション確立などのコマンドは送らない。
	 * 順序は固定で、失敗したら後続の手順へ進まない。
	 */
	{
		std::lock_guard<std::mutex> control_lock(control_mutex_);
		ret = dt181_power(&core_, fpga_.data(), fpga_.size());
		if (ret) {
			msg_err("DT181: FPGA configuration failed: %d\n", ret);
			return ret;
		}
		powered_ = true;
		ret = dt181_session(&core_, bootstrap_.data(), validation_.data());
		if (ret) {
			msg_err("DT181: session establishment failed: %d\n", ret);
			return ret;
		}
		ret = dt181_tuner_init(&core_);
		if (ret) {
			msg_err("DT181: tuner initialization failed: %d\n", ret);
			return ret;
		}
		/* カードの有無は、FPGA 投入とセッション確立の後でなければ読めない */
		u8 status[9] = {};
		ret = dt181_status(&core_, status, &card_present_);
		if (ret) {
			msg_err("DT181: status failed: %d\n", ret);
			return ret;
		}
	}
	/* raw_fix はカードが挿さっている場合だけ動く (設計 D6)。raw はカード無しでも動く */
	if (stream_mode_ == StreamMode::kRawFix && !card_present_) {
		msg_err("DT181: Dt181StreamMode=raw_fix requires a B-CAS card, but no card is inserted\n");
		return -ENODEV;
	}
	session_ = true;
	msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE, "DT181: B-CAS card %s\n",
		   card_present_ ? "inserted" : "not inserted");

	stream_bus_.dev = &dev_;
	stream_bus_.type = ITEDTV_BUS_USB;
	stream_bus_.usb.dev = &usb_dev_;
	stream_bus_.usb.ctrl_timeout = 3000;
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
		   "DT181 ready: host_index=%s usb_serial=%ls mode=%ls\n",
		   dev_.device_name, usb_serial_number_.c_str(), stream_mode.c_str());
	/* セッションは放置すると失効する (下記の CertifyLoop の注記) ため、維持はここから始める */
	last_certify_ = std::chrono::steady_clock::now();
	StartCertifyThread();
	return 0;
}

void Dt181Device::StartCertifyThread()
{
	certify_stop_ = false;
	certify_thread_ = std::thread(&Dt181Device::CertifyLoop, this);
}

void Dt181Device::StopCertifyThread()
{
	certify_stop_ = true;
	if (certify_thread_.joinable())
		certify_thread_.join();
}

void Dt181Device::Term()
{
	if (initialized_.exchange(false) && receiver_)
		receiver_manager_.Unregister(receiver_.get());
	std::shared_ptr<ReceiverBase::StreamBuffer> failed_buffer;
	std::unique_ptr<Receiver> receiver;
	{
		std::lock_guard<std::recursive_mutex> lock(mutex_);
		StopCertifyThread();
		StopStream();
		/* カードのエミュレーション状態 (連番、組み立て中 APDU、応答保持) も一括して破棄する */
		card_link_.ResetEmulation();
		if (buffer_started_ && buffer_)
			buffer_->Stop();
		buffer_started_ = false;
		receiver_open_ = false;
		capture_ = false;
		locked_ = false;
		/* 電源を落とし、セッション鍵とトークン、CTR の状態を一括して破棄する */
		if (powered_ && available_) {
			std::lock_guard<std::mutex> control_lock(control_mutex_);
			dt181_shutdown(&core_);
		}
		powered_ = false;
		session_ = false;
		available_ = false;
		failed_buffer = buffer_;
	}
	if (failed_buffer)
		failed_buffer->NotifyStreamFailure();
	{
		std::lock_guard<std::recursive_mutex> lock(mutex_);
		if (bus_initialized_) {
			itedtv_bus_term(&stream_bus_);
			bus_initialized_ = false;
		}
		/* 受信機の破棄は、クライアントの Close() を待つため、機材のロックを解いてから行う。 */
		receiver = std::move(receiver_);
		buffer_.reset();
		fpga_.clear();
		fpga_.shrink_to_fit();
	}
	receiver.reset();
}

void Dt181Device::SetAvailability(bool available)
{
	std::shared_ptr<ReceiverBase::StreamBuffer> failed_buffer;
	{
		std::lock_guard<std::recursive_mutex> lock(mutex_);
		available_ = available;
		if (!available) {
			/* 切断時は受信を止め、電源を落として、セッションの状態を一括して破棄する (再接続後に古い鍵を使わない) */
			StopCertifyThread();
			StopStream();
			card_link_.ResetEmulation();
			if (powered_) {
				std::lock_guard<std::mutex> control_lock(control_mutex_);
				dt181_shutdown(&core_);
			}
			powered_ = false;
			session_ = false;
			capture_ = false;
			locked_ = false;
			{
				std::lock_guard<std::mutex> decoder_lock(decoder_mutex_);
				std::memset(&decoder_, 0, sizeof(decoder_));
			}
			failed_buffer = buffer_;
		}
	}
	if (failed_buffer)
		failed_buffer->NotifyStreamFailure();
}

ReceiverBase *Dt181Device::GetReceiver(int id) const
{
	if (id != 0)
		throw std::out_of_range("receiver id out of range");
	return receiver_.get();
}

/*
 * カードのリレー実体。セッションはデバイスが所有し、利用者が個別に張ることはない。
 * 共通層の呼び出しはすべて control_mutex_ の下で行う (取得順は card_link_ の
 * mutex_ の後に control_mutex_)。受信中のリレーは実機で TS への影響が無いことを
 * 確認済みで、制御側の経路だけで完結させる。
 */
int Dt181Device::RelayCardApdu(const std::uint8_t *apdu, std::size_t apdu_len,
			       std::uint8_t *response, std::size_t response_capacity,
			       std::size_t &response_len)
{
	std::lock_guard<std::mutex> control_lock(control_mutex_);
	if (!available_ || !session_)
		return -ENODEV;
	std::size_t out_len = 0;
	const int ret = dt181_bcas_relay(&core_, apdu, apdu_len, response,
					 response_capacity, &out_len);
	if (ret)
		return ret;
	response_len = out_len;
	return 0;
}

int Dt181Device::OpenCard()
{
	/* セッションが確立しているときだけカードを開ける。セッション自体は閉じない */
	if (!available_ || !session_)
		return -ENODEV;
	return card_link_.OpenCard();
}

void Dt181Device::CloseCard()
{
	/* セッションはデバイスの所有のため、ここではエミュレーションの状態だけを閉じる */
	card_link_.CloseCard();
}

int Dt181Device::DetectCard(bool &detected)
{
	if (!available_ || !session_)
		return -ENODEV;
	bool present = false;
	u8 status[9] = {};
	{
		std::lock_guard<std::mutex> control_lock(control_mutex_);
		/*
		 * 状態取得の失敗は失敗として返す。以前の挿入状態を成功として返すと、
		 * SmartCard が通信失敗に気づけず、古い ATR と T=1 状態を保持し続ける。
		 */
		const int ret = dt181_status(&core_, status, &present);
		if (ret)
			return ret;
	}
	card_present_ = present;
	detected = present;
	return 0;
}

int Dt181Device::ResetCard()
{
	if (!available_ || !session_)
		return -ENODEV;
	return card_link_.ResetCard();
}

int Dt181Device::SetCardBaudrate(std::uint32_t)
{
	/* 物理リンクの速度は FPGA が管理し、ホストから設定する手段は無いため、切り替えは不要で成功にする */
	return 0;
}

int Dt181Device::SetCardIoTimeout(std::uint32_t timeout_ms)
{
	/* 期限の適用はカードリンクのリレー直前で行う (リレーは同期転送 1 回で完結する) */
	return card_link_.SetIoTimeout(timeout_ms);
}

int Dt181Device::IsCardDataReady(bool &ready)
{
	return card_link_.IsCardDataReady(ready);
}

int Dt181Device::ReadCardData(std::uint8_t *buf, std::uint8_t &len)
{
	return card_link_.ReadCardData(buf, len);
}

int Dt181Device::WriteCardData(const std::uint8_t *buf, std::uint8_t len)
{
	return card_link_.WriteCardData(buf, len);
}

int Dt181Device::BulkOutCallback(void *context, u8 endpoint, const void *buffer,
				 std::size_t length, u32 timeout_ms)
{
	return static_cast<Dt181Device *>(context)->Bulk(false, endpoint,
		const_cast<void *>(buffer), length, timeout_ms);
}

int Dt181Device::BulkInCallback(void *context, u8 endpoint, void *buffer,
				std::size_t length, u32 timeout_ms)
{
	return static_cast<Dt181Device *>(context)->Bulk(true, endpoint, buffer, length, timeout_ms);
}

int Dt181Device::Bulk(bool in, u8 endpoint, void *buffer, std::size_t length,
		      unsigned int timeout_ms)
{
	if (!available_)
		return -ENODEV;
	if (length && !buffer)
		return -EINVAL;
	if (length > (std::numeric_limits<int>::max)())
		return -EINVAL;
	/* 方向はエンドポイントの向きで決まる。呼び出し側 (共通層) の指定と食い違う転送は送らない。 */
	if (!in != !(endpoint & 0x80))
		return -EINVAL;
#if defined(__APPLE__) || defined(PX4_USERLAND)
	int transferred = 0;
	const int ret = libusb_bulk_transfer(usb_dev_.handle, endpoint,
		static_cast<unsigned char *>(buffer), static_cast<int>(length),
		&transferred, timeout_ms);
	if (ret == LIBUSB_ERROR_TIMEOUT)
		return -ETIMEDOUT;
	if (ret == LIBUSB_ERROR_NO_DEVICE)
		return -ENODEV;
	if (ret)
		return -EIO;
	return transferred;
#else
	/*
	 * WinUSB の転送は、パイプの timeout を設定しないと無期限に待つ (既定は 0 = 無期限)。
	 * 機器が応答しないとき control_mutex_ を持ったまま戻らず、certify も終了処理の join も
	 * 止まるため、呼び出し側が渡した timeout_ms を転送ごとに設定する。
	 * 設定に失敗したまま転送すると無期限待ちに戻るので、転送せず失敗にする。
	 */
	{
		ULONG pipe_timeout = timeout_ms;
		if (!WinUsb_SetPipePolicy(usb_dev_.winusb, endpoint, PIPE_TRANSFER_TIMEOUT,
					  sizeof(pipe_timeout), &pipe_timeout))
			return -EIO;
	}
	/*
	 * USB 抜去の直後は、SetAvailability(false) が反映される前に転送が先に失敗する。
	 * この失敗を -EIO にすると、カードの要求が SCARD_F_INTERNAL_ERROR で返り、
	 * 切断として扱われない。他の機種と同じく -ENODEV へ変換する。
	 */
	const auto transfer_error = [](DWORD error) {
		if (error == ERROR_SEM_TIMEOUT)
			return -ETIMEDOUT;
		/* certify は -EIO だけを猶予時間内に再試行するため、切断と確定できる値だけを -ENODEV にする */
		if (error == ERROR_DEVICE_NOT_CONNECTED || error == ERROR_NO_SUCH_DEVICE)
			return -ENODEV;
		return -EIO;
	};
	if (in) {
		ULONG transferred = 0;
		if (!WinUsb_ReadPipe(usb_dev_.winusb, endpoint,
				     static_cast<PUCHAR>(buffer), static_cast<ULONG>(length),
				     &transferred, nullptr)) {
			return transfer_error(GetLastError());
		}
		return static_cast<int>(transferred);
	}
	ULONG transferred = 0;
	if (!WinUsb_WritePipe(usb_dev_.winusb, endpoint,
			      static_cast<PUCHAR>(buffer), static_cast<ULONG>(length),
			      &transferred, nullptr)) {
		return transfer_error(GetLastError());
	}
	return static_cast<int>(transferred);
#endif
}

void Dt181Device::SleepCallback(void *, unsigned int milliseconds)
{
	std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

u64 Dt181Device::NowCallback(void *)
{
	return msg_now_ms();
}

void Dt181Device::LogCallback(void *, int level, const char *format, ...)
{
	char message[512] = {};
	va_list args;
	va_start(args, format);
	std::vsnprintf(message, sizeof(message), format, args);
	va_end(args);
	if (level <= DT181_LOG_ERR)
		msg_err("dt181: %s\n", message);
	else if (level == DT181_LOG_INFO)
		msg_info("dt181: %s\n", message);
	else
		msg_dbg("dt181: %s\n", message);
}

/* セッション確立の RSA 鍵生成に使う乱数。OS の乱数源 (std::random_device) を使う。 */
int Dt181Device::RandCallback(void *, void *buffer, std::size_t length)
{
	try {
		std::random_device source;
		auto *bytes = static_cast<std::uint8_t *>(buffer);
		std::size_t i = 0;
		while (i < length) {
			const unsigned int word = source();
			for (unsigned int k = 0; k < sizeof(word) && i < length; ++k, ++i)
				bytes[i] = static_cast<std::uint8_t>(word >> (8 * k));
		}
		return 0;
	} catch (...) {
		return -EIO;
	}
}

void Dt181Device::FailStream()
{
	stream_failed_ = true;
	if (buffer_)
		buffer_->NotifyStreamFailure();
}

/*
 * 復号済み TS の受け口。復号器は 188 バイト単位で呼ぶ。device と raw はそのまま
 * 受信機のバッファへ書く。raw_fix は補正器のキューへ積むだけで戻る (補正には ECM の
 * リレーが伴い、受け口の中で同期転送をすると LIBUSB_ERROR_BUSY になるため、
 * certify と同じ理由で専用スレッドへ分ける)。
 */
int Dt181Device::TsSink(void *context, const u8 *data, std::size_t length)
{
	auto &device = *static_cast<Dt181Device *>(context);
	if (device.stream_mode_ == StreamMode::kRawFix)
		return device.EnqueueFixerPacket(data, length);
	if (!device.buffer_)
		return -ENODEV;
	std::size_t written = length;
	if (!device.buffer_->Write(data, written))
		return -ENOBUFS;
	device.buffer_->NotifyWrite();
	return 0;
}

int Dt181Device::EnqueueFixerPacket(const u8 *data, std::size_t length)
{
	if (!data || length != 188)
		return -EINVAL;
	{
		std::lock_guard<std::mutex> lock(fixer_queue_mutex_);
		if (fixer_stop_)
			return -ENODEV;
		if (fixer_queue_.size() >= kFixerQueueMaxPackets) {
			/*
			 * 補正が受信に追いつかない状態で黙って捨てると、欠けた TS が
			 * 正常な録画に見える。失敗を返して受信全体の失敗にする
			 * (復号器の失敗と同じ扱い)。
			 */
			msg_err("dt181: raw_fix queue overflow (%zu packets)\n",
				fixer_queue_.size());
			return -ENOBUFS;
		}
		std::array<std::uint8_t, 188> packet;
		std::memcpy(packet.data(), data, length);
		fixer_queue_.push_back(packet);
	}
	fixer_queue_cond_.notify_one();
	return 0;
}

void Dt181Device::StartFixerThread()
{
	{
		std::lock_guard<std::mutex> lock(fixer_queue_mutex_);
		fixer_queue_.clear();
		fixer_stop_ = false;
	}
	fixer_thread_ = std::thread(&Dt181Device::FixerLoop, this);
}

void Dt181Device::StopFixerThread()
{
	{
		std::lock_guard<std::mutex> lock(fixer_queue_mutex_);
		fixer_stop_ = true;
	}
	fixer_queue_cond_.notify_all();
	if (fixer_thread_.joinable())
		fixer_thread_.join();
	fixer_.reset();
}

/*
 * raw_fix の補正スレッド。キューを 1 パケットずつ補正器へ渡し、補正器の書き出しは
 * そのまま受信機のバッファへ行く。停止時はキューを空にしてから補正器を閉じ、
 * 尾の区間も書き出してから統計をログへ出す (recpixy の Close と同じ扱い)。
 * 補正の失敗は受信の失敗として通知する。
 */
void Dt181Device::FixerLoop()
{
	/*
	 * ECM リレーの失敗は補正器が数えるだけで、従来は停止時の統計まで表に出なかった。
	 * 録画中にカードが抜けたりセッションが失効したりすると、parity の付かない TS が
	 * 出続けるため、失敗の開始と回復はその時点でログへ出す。統計の確認は
	 * 1024 パケットごとで、補正の経路に負荷を掛けない。
	 */
	std::uint64_t fed = 0;
	int last_relay_ng = 0;
	int relay_ok_at_alert = 0;
	bool relay_alerted = false;
	for (;;) {
		std::array<std::uint8_t, 188> packet;
		{
			std::unique_lock<std::mutex> lock(fixer_queue_mutex_);
			fixer_queue_cond_.wait(lock, [this] {
				return fixer_stop_ || !fixer_queue_.empty();
			});
			if (fixer_queue_.empty())
				break;	/* 停止要求で、残りは無い */
			packet = fixer_queue_.front();
			fixer_queue_.pop_front();
		}
		const int ret = fixer_->Feed(packet.data(), packet.size());
		if (ret) {
			msg_err("dt181: raw_fix fixer failed (%d)\n", ret);
			FailStream();
			return;
		}
		if (++fed % 1024 == 0) {
			const Dt181ParityFixer::Stats stats = fixer_->GetStats();
			if (stats.relay_ng > last_relay_ng) {
				if (!relay_alerted) {
					msg_err("dt181: raw_fix ECM relay is failing (ng=%d); "
						"output continues without parity labels\n",
						stats.relay_ng);
					relay_alerted = true;
					relay_ok_at_alert = stats.relay_ok;
				}
				last_relay_ng = stats.relay_ng;
			}
			if (relay_alerted && stats.relay_ok > relay_ok_at_alert) {
				msg_info("dt181: raw_fix ECM relay recovered\n");
				relay_alerted = false;
			}
		}
	}
	const int ret = fixer_->Close();
	if (ret) {
		msg_err("dt181: raw_fix fixer close failed (%d)\n", ret);
		FailStream();
		return;
	}
	const Dt181ParityFixer::Stats stats = fixer_->GetStats();
	msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE,
		   "DT181 raw_fix: anchored=%d flips=%llu relabeled=%llu passed=%llu "
		   "uncertain=%llu relay_ok=%d relay_ng=%d max_pending=%zu\n",
		   stats.anchored ? 1 : 0,
		   static_cast<unsigned long long>(stats.flips),
		   static_cast<unsigned long long>(stats.relabeled),
		   static_cast<unsigned long long>(stats.passed),
		   static_cast<unsigned long long>(stats.uncertain),
		   stats.relay_ok, stats.relay_ng, stats.max_pending);
}

/*
 * 受信のスレッド。届いた塊を復号器へ渡すだけにし、長い待ちを持ち込まない。
 * セッション維持の certify は CertifyLoop のスレッドが担う。復号の失敗は受信の失敗として通知する。
 */
int Dt181Device::StreamHandler(void *context, void *data, u32 size)
{
	auto &device = *static_cast<Dt181Device *>(context);
	if (!data || !size) {
		device.FailStream();
		return -EIO;
	}
	if (size > kStreamBufferSize) {
		device.FailStream();
		return -EOVERFLOW;
	}
	if (!device.buffer_ || !device.available_)
		return -ENODEV;
	std::lock_guard<std::mutex> decoder_lock(device.decoder_mutex_);
	const int ret = dt181_ts_feed(&device.decoder_, static_cast<const u8 *>(data), size);
	if (ret) {
		msg_err("dt181: TS decoder failed (%d)\n", ret);
		device.FailStream();
		return ret;
	}
	return 0;
}

/*
 * セッション維持 (certify) のスレッド。セッションが生きている間は、受信の有無によらず
 * 約 1 秒ごとに certify を送る (公式の作法で、recpixy の録画ループと同じ間隔)。
 * 実機確認では、無通信のまま放置するとセッションが失効する (50 秒ではカードリレーが通り、
 * 100 秒ではリレーも録画開始も失敗した) ため、維持は受信中だけに限らない。
 * 受信の処理の中から送ると libusb の転送コールバックの中での同期転送になり、実機で
 * LIBUSB_ERROR_BUSY になることを確認したため、専用のスレッドから送る。
 * 共通層の呼び出しは control_mutex_ の下で行い、このスレッドは mutex_ を取らない (取得順は
 * mutex_ の後に control_mutex_)。
 * 1 回の失敗でセッションを失ったとは限らない (転送の一時的な失敗や、遅れて届いた古い応答)。
 * 再実行して安全な失敗は、最後の成功から DT181_CERTIFY_GRACE_MS の間だけ次の周期で
 * 再試行し、その間も受信は止めない。猶予を過ぎるか、再試行しても回復しない失敗 (切断など)
 * では、セッションは失われたものとしてスレッドを終え、受信中なら受信の失敗としても通知する。
 * 以後の操作は各自の呼び出しで明示的に失敗する。
 */
void Dt181Device::CertifyLoop()
{
	auto last_ok = std::chrono::steady_clock::now();
	bool retrying = false;
	while (!certify_stop_) {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		if (certify_stop_)
			break;
		const auto now = std::chrono::steady_clock::now();
		if (now - last_certify_ < std::chrono::seconds(1))
			continue;
		last_certify_ = now;
		int ret;
		{
			std::lock_guard<std::mutex> control_lock(control_mutex_);
			ret = dt181_certify(&core_);
		}
		if (!ret) {
			if (retrying)
				msg_info("dt181: certify recovered\n");
			retrying = false;
			last_ok = now;
			continue;
		}
		const auto since_ok = std::chrono::duration_cast<std::chrono::milliseconds>(
			now - last_ok).count();
		if (dt181_certify_may_retry(ret, static_cast<u64>(since_ok))) {
			msg_err("dt181: certify failed (%d), retrying (%lld ms since last success)\n",
				ret, static_cast<long long>(since_ok));
			retrying = true;
			continue;
		}
		msg_err("dt181: certify failed (%d), session lost\n", ret);
		if (streaming_)
			FailStream();
		return;
	}
}

int Dt181Device::StartStream()
{
	if (!available_ || !session_ || !bus_initialized_)
		return -ENODEV;
	if (streaming_)
		return stream_failed_ ? -EIO : 0;
	stream_failed_ = false;
	/*
	 * バッファ側の失敗状態も合わせて解除する。再選局後の再開は SetCapture を
	 * 通らないため、ここで解除しないと、バッファが空になった時点で読み出しが
	 * 再び失敗を返し続ける。
	 */
	if (buffer_)
		buffer_->ClearStreamFailure();
	/*
	 * 前のセッションの残りが TS 側 FIFO にあると、受信の先頭がパケットの途中から
	 * 始まり、復号器が鍵テーブルの途中へ合流して失敗する。開始前に FIFO を空にし、
	 * 受信の URB を先に投げてから開始コマンドを送る (pix-userland / recpixy の順序)。
	 * 復号器の初期化は開始コマンドの直後で、最初の塊が届く前に終わる。
	 * ECM 探索モードは FIFO を空にした直後に毎回明示的に設定する。受信の再開で
	 * 前のモードが残ると、device の受信へ raw の TS が混ざるため、開始のたびに
	 * モードと一致させる (device は 0、raw 系は 1)。
	 */
	{
		std::lock_guard<std::mutex> control_lock(control_mutex_);
		int ret = dt181_fifo_clear(&core_);
		if (ret)
			return ret;
		const u8 ecm_mode = stream_mode_ == StreamMode::kDevice ? 0 : 1;
		ret = dt181_ecm_search_mode(&core_, ecm_mode);
		if (ret) {
			msg_err("DT181: ECM search mode %u failed: %d\n", ecm_mode, ret);
			return ret;
		}
	}
	if (stream_mode_ == StreamMode::kRawFix) {
		/*
		 * 補正に必要な初期設定条件 (INT) は選局に依らないため、受信の開始前に
		 * カードから引いて補正器を用意する (recpixy は選局前に引く。ここでは
		 * 選局と受信開始の間が、ホスト側で対応する位置)。
		 * リレーは RelayCardApdu 経由で control_mutex_ を取るため、この呼び出しは
		 * control_mutex_ を保持していない状態で行う。
		 */
		static constexpr std::uint8_t kIntApdu[] = { 0x90, 0x30, 0x00, 0x00, 0x00 };
		std::uint8_t response[DT181_CMD_PACKET_MAX];
		std::size_t response_len = 0;
		int ret = RelayCardApdu(kIntApdu, sizeof(kIntApdu), response,
					sizeof(response), response_len);
		if (ret) {
			msg_err("DT181: INT relay for raw_fix failed: %d\n", ret);
			return ret;
		}
		Dt181CardInit card_init;
		ret = Dt181ParseCardInit(response, response_len, card_init);
		if (ret) {
			msg_err("DT181: INT response for raw_fix is invalid: %d\n", ret);
			return ret;
		}
		/*
		 * 未確定のまま溜める上限は、受信機のバッファの半分までにする。ECM のリレーが
		 * 失敗し続けると、溜めた分を 1 回でまとめて書き出す。バッファと同じ大きさでは
		 * そこへ収まらず、書き出しが失敗して受信全体が止まる (カードの抜去で実機確認)。
		 * 通常時に溜まる最大は、実機 (ch27、raw_fix、3 分) で 2,960 パケットだったため、
		 * 既定のバッファ 16,384 パケットの半分 8,192 は、通常の処理を切らない余裕がある。
		 */
		const std::size_t fixer_max_pending = (std::min)(
			Dt181ParityFixer::kDefaultMaxPending,
			static_cast<std::size_t>(receiver_packets_) / 2);
		try {
			fixer_.reset(new Dt181ParityFixer(card_init,
				[this](const std::uint8_t *apdu, std::size_t apdu_len,
				       std::uint8_t *resp, std::size_t capacity,
				       std::size_t &resp_len) {
					return RelayCardApdu(apdu, apdu_len, resp,
							     capacity, resp_len);
				},
				[this](const std::uint8_t *data, std::size_t length) {
					if (!buffer_)
						return -ENODEV;
					std::size_t written = length;
					if (!buffer_->Write(data, written))
						return -ENOBUFS;
					buffer_->NotifyWrite();
					return 0;
				}, fixer_max_pending));
		} catch (const std::bad_alloc &) {
			return -ENOMEM;
		}
		StartFixerThread();
	}
	int ret = itedtv_bus_start_streaming(&stream_bus_, StreamHandler, this);
	if (ret) {
		StopFixerThread();
		return ret;
	}
	u8 context[32] = {};
	{
		std::lock_guard<std::mutex> control_lock(control_mutex_);
		ret = dt181_start(&core_, context);
	}
	if (ret) {
		itedtv_bus_stop_streaming(&stream_bus_);
		StopFixerThread();
		return ret;
	}
	{
		/* 初期化の完了まで、受信コールバックは decoder_mutex_ の向こうで待つ */
		std::lock_guard<std::mutex> decoder_lock(decoder_mutex_);
		ret = dt181_ts_init(&decoder_, context, sizeof(context), &Dt181Device::TsSink, this);
	}
	if (ret) {
		itedtv_bus_stop_streaming(&stream_bus_);
		{
			std::lock_guard<std::mutex> control_lock(control_mutex_);
			dt181_stop(&core_);
		}
		StopFixerThread();
		return ret;
	}
	streaming_ = true;
	return 0;
}

int Dt181Device::StopStream()
{
	int ret = 0;
	if (bus_initialized_ && streaming_)
		ret = itedtv_bus_stop_streaming(&stream_bus_);
	streaming_ = false;
	if (available_ && session_) {
		std::lock_guard<std::mutex> control_lock(control_mutex_);
		const int stop_ret = dt181_stop(&core_);
		if (!ret)
			ret = stop_ret;
	}
	/*
	 * 補正スレッドの回収は control_mutex_ を解いてから行う。補正器の ECM リレーは
	 * control_mutex_ を取るため、保持したまま join すると止まらなくなる。
	 * 読み出しが止まった後なので、キューへ新たに入ることはない。
	 */
	StopFixerThread();
	return ret;
}

/*
 * クライアントの接続は、機材の抜去の後にも、受信機の Close() を呼ぶ。Close() が戻るまで受信機を破棄しないと、
 * 破棄済みのオブジェクトの仮想関数を呼ぶ。他の機種の受信機と同じ契約。
 */
Dt181Device::Receiver::~Receiver()
{
	std::unique_lock<std::recursive_mutex> lock(parent_.mutex_);
	parent_.close_cond_.wait(lock, [this] { return !parent_.client_open_; });
}

int Dt181Device::Receiver::Open()
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	if (!parent_.available_ || !parent_.session_)
		return -ENODEV;
	if (parent_.receiver_open_)
		return -EALREADY;
	parent_.receiver_open_ = true;
	parent_.client_open_ = true;
	return 0;
}

void Dt181Device::Receiver::Close()
{
	SetCapture(false);
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	parent_.receiver_open_ = false;
	parent_.client_open_ = false;
	parent_.locked_ = false;
	parent_.close_cond_.notify_all();
}

/* 地上波専用機に LNB 給電はなく、OFF だけを受け付ける (DT295、DT-H11/U2 と同じ)。 */
int Dt181Device::Receiver::SetLnbVoltage(std::int32_t voltage)
{
	return voltage == 0 ? 0 : -ENOSYS;
}

int Dt181Device::Receiver::PrepareTune()
{
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	if (params_.system != SystemType::ISDB_T)
		return -ENOSYS;
	if (params_.bandwidth && params_.bandwidth != 6)
		return -EINVAL;
	/* 周波数は kHz。UHF 13〜62ch (473.143〜767.143 MHz) の範囲だけを受け付ける */
	if (params_.freq < 470000 || params_.freq > 770000)
		return -EINVAL;
	return 0;
}

int Dt181Device::Receiver::SetFrequency()
{
	int ret = 0;
	/* 受信中の選局は、受信を止めてから行う (前のチャンネルの TS とバッファの端数を次へ持ち越さない) */
	if (parent_.streaming_)
		ret = parent_.StopStream();
	if (!ret && parent_.buffer_ && !parent_.buffer_->Purge())
		ret = -EIO;
	if (!ret) {
		parent_.locked_ = false;
		/*
		 * 地上波は LNA なし (recpixy の選局と同じ。公式の既定は地上波が LNA なし、衛星があり)。
		 * ロックの確認は共通層の選局が内部で最大約 3 秒待つため、CheckLock はこの結果を返す。
		 * 呼び出し側の要求期限があるときは、ロック待ちはその期限で打ち切る。
		 */
		const std::uint32_t timeout_ms = tune_timeout_ms_;
		tune_timeout_ms_ = 0;
		std::lock_guard<std::mutex> control_lock(parent_.control_mutex_);
		/*
		 * 要求期限は操作全体の絶対期限として扱う。受信の停止や制御ロックの待ちで
		 * 使った分を引いた残りを共通層へ渡す。0 は期限なしを表すため、使い切った
		 * 場合は選局を始めずに打ち切る。
		 */
		std::uint32_t remaining_ms = timeout_ms;
		if (timeout_ms) {
			const std::uint64_t elapsed_ms = msg_now_ms() - tune_begin_ms_;
			if (elapsed_ms >= timeout_ms)
				ret = -ETIMEDOUT;
			else
				remaining_ms = timeout_ms - static_cast<std::uint32_t>(elapsed_ms);
		}
		if (!ret)
			ret = dt181_tune_terrestrial(&parent_.core_, params_.freq * 1000U, false,
						     remaining_ms);
		if (!ret)
			parent_.locked_ = true;
	}
	return ret;
}

int Dt181Device::Receiver::CheckLock(bool &locked)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	locked = false;
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	/* ロックは選局 (dt181_tune_terrestrial) が内部で待って確定している。状態取得の応答には信号の情報が無いため、ここでは転送しない */
	locked = parent_.locked_;
	return 0;
}

int Dt181Device::Receiver::SetCapture(bool capture)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	if (capture == parent_.buffer_started_)
		return 0;
	if (capture) {
		parent_.buffer_->Start();
		parent_.buffer_started_ = true;
		parent_.capture_ = true;
		/* 選局でロックを確認できていれば、すぐ始める。まだなら、選局の完了で始まる */
		if (parent_.locked_) {
			const int ret = parent_.StartStream();
			if (ret) {
				parent_.buffer_started_ = false;
				parent_.capture_ = false;
				parent_.buffer_->Stop();
			}
			return ret;
		}
		return 0;
	}
	const int ret = parent_.StopStream();
	parent_.capture_ = false;
	parent_.buffer_started_ = false;
	parent_.buffer_->Stop();
	return ret;
}

int Dt181Device::Receiver::ReadStat(command::StatType, std::int32_t &)
{
	/*
	 * 状態取得の応答はカードの有無だけで、C/N などの信号の値を持たない。換算できない値を
	 * 返さないため、すべての種類を未対応にする (DT295 と同じ判断)。
	 */
	return -ENOSYS;
}

int Dt181Device::Receiver::SetStreamId()
{
	/* 地上波に TS の選択はないため、何もしない成功にする */
	return 0;
}

bool Dt181Device::Receiver::TuneOverride(std::uint32_t timeout, bool &result)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	result = false;
	/* 要求期限は SetFrequency 経由で共通層の選局のロック待ちへ渡す */
	tune_timeout_ms_ = timeout;
	const std::uint64_t tune_start_ms = msg_now_ms();
	tune_begin_ms_ = tune_start_ms;
	int ret = PrepareTune();
	if (!ret)
		ret = SetFrequency();
	const std::uint64_t freq_done_ms = msg_now_ms();
	const bool locked = !ret && parent_.locked_;
	/* 受信中だった場合は、ロックの確認後に受信を始める (SetFrequency が止めている) */
	if (locked && parent_.capture_) {
		const int start_ret = parent_.StartStream();
		if (start_ret) {
			ret = start_ret;
			parent_.locked_ = false;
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
			   "DT181 tune failed: freq_khz=%u locked=%u result=%d\n",
			   params_.freq, locked ? 1U : 0U, ret);
	}
	return true;
}

} // namespace px4
