// SPDX-License-Identifier: GPL-2.0-only

#include "fz_device.hpp"

#include <algorithm>
#include <cinttypes>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <new>
#include <thread>

#if defined(__APPLE__) || defined(PX4_USERLAND)
#include <libusb.h>
#include <exe_path.h>
#endif

#include "msg.h"
#include "util.hpp"

namespace px4 {
namespace {
	/* TS の読み出しは 32 KiB の URB を使う (recgvmvpfz の実機確認で使った大きさ)。 */
	constexpr unsigned int kStreamBufferSize = 32768;
	constexpr std::uint8_t kStreamEndpoint = FZ_EP_TS_IN;
	/* ファームウェアの大きさ。版の違うファイルは転送を送らずに失敗にする (設計 D2)。 */
	constexpr std::size_t kIdleFirmwareSize = 232000;
	constexpr std::size_t kTrcFirmwareSize = 834944;
	/* 周期対の間隔と定常ポーリングの周期。どちらも recgvmvpfz の実機確認の値で、対が止まると約 61 秒で機器がハングする。 */
	constexpr auto kPairInterval = std::chrono::seconds(31);
	constexpr auto kPollInterval = std::chrono::milliseconds(58);

	/* 中心周波数 (kHz) から物理チャンネルを出す。中心周波数は ch*6000 + 395143 (kHz)。 */
	bool ChannelFromFreq(std::uint32_t freq_khz, int &channel)
	{
		if (freq_khz < 395143U + 13U * 6000U - 3000U ||
		    freq_khz > 395143U + 62U * 6000U + 3000U)
			return false;
		channel = static_cast<int>((freq_khz - 395143U + 3000U) / 6000U);
		return channel >= 13 && channel <= 62;
	}
}

class FzDevice::Receiver final : public ReceiverBase {
public:
	explicit Receiver(FzDevice &parent) : ReceiverBase(0), parent_(parent) {}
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
	FzDevice &parent_;
};

FzDevice::FzDevice(const std::wstring &path,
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
		throw DeviceError("FZ requires exactly one ISDB-T receiver.");
}

FzDevice::~FzDevice()
{
	Term();
}

/*
 * ファームウェアのファイルは利用者が用意する。設定の相対パスは実行ファイルの場所を基準にする
 * (DT181、TBS 5530 と同じ)。大きさとマジックが合わないファイルは、機器へ何も送らずに失敗にする。
 */
int FzDevice::LoadFirmwareFile(const wchar_t *config_key, const wchar_t *default_name,
			       std::size_t expected_size, std::vector<std::uint8_t> &out)
{
	std::wstring name = device_def_.configs.Get(config_key, default_name);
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
		msg_err("FZ: firmware file not found: %s (extract it from the vendor support software with fwtool)\n",
			file.string().c_str());
		return -ENOENT;
	}
	const std::vector<std::uint8_t> data((std::istreambuf_iterator<char>(stream)),
					     std::istreambuf_iterator<char>());
	if (data.size() != expected_size) {
		msg_err("FZ: unexpected firmware size %zu for %s (expected %zu)\n",
			data.size(), file.string().c_str(), expected_size);
		return -EINVAL;
	}
	if (std::memcmp(data.data(), FZ_FW_MAGIC, 8) != 0) {
		msg_err("FZ: firmware magic is not MB8AC018: %s\n", file.string().c_str());
		return -EINVAL;
	}
	out = data;
	return 0;
}

int FzDevice::LoadFirmware()
{
	int ret = LoadFirmwareFile(L"FzIdleFirmware", L"gvmvpfz_idle.bin",
				   kIdleFirmwareSize, idle_fw_);
	if (ret)
		return ret;
	return LoadFirmwareFile(L"FzTrcFirmware", L"gvmvpfz_trc.bin",
				kTrcFirmwareSize, trc_fw_);
}

int FzDevice::Init()
{
	std::lock_guard<std::recursive_mutex> lock(mutex_);
	if (initialized_)
		return -EALREADY;
	const auto &config = device_def_.configs;
	const unsigned int packets = util::wtoui(config.Get(L"ReceiverMaxPackets", L"16384"));
	max_urbs_ = util::wtoui(config.Get(L"FzMaxUrbs", L"16"));
	if (!packets || packets > (std::numeric_limits<std::uint32_t>::max)() / 188U ||
	    !max_urbs_ || max_urbs_ > 64)
		return -EINVAL;
	receiver_packets_ = packets;

	/*
	 * 受信のモード。device は Contents Key で復号した TS、raw は EP 0x81 のバイト列を
	 * そのまま出す TS (設計 D4)。値が 2 つ以外のときは、device へ黙って切り替えず
	 * 失敗にする (利用者が raw を受信しているつもりで、復号済みの TS を録画し続けるため)。
	 */
	const std::wstring stream_mode = config.Get(L"FzStreamMode", L"device");
	if (stream_mode == L"device")
		stream_mode_ = StreamMode::kDevice;
	else if (stream_mode == L"raw")
		stream_mode_ = StreamMode::kRaw;
	else {
		msg_err("FZ: invalid FzStreamMode (expected device or raw)\n");
		return -EINVAL;
	}

	int ret = LoadFirmware();
	if (ret)
		return ret;

	static const struct fz_ops ops = {
		&FzDevice::ControlInCallback,
		&FzDevice::ControlOutCallback,
		&FzDevice::BulkOutCallback,
		&FzDevice::InterruptInCallback,
		&FzDevice::ClearHaltCallback,
		&FzDevice::SleepCallback,
		&FzDevice::LogCallback,
	};
	/* 前のセッションの状態 (鍵、カウンタ) が残っていたら、ここで一括して捨てる */
	std::memset(&core_, 0, sizeof(core_));
	fz_dev_init(&core_, &ops, this, FZ_EP_FW_OUT, FZ_EP_TS_IN, FZ_EP_INT_IN);

	{
		std::lock_guard<std::mutex> control_lock(control_mutex_);
		ret = StartSession();
	}
	if (ret)
		return ret;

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
		   "FZ ready: host_index=%s usb_serial=%ls mode=%ls\n",
		   dev_.device_name, usb_serial_number_.c_str(), stream_mode.c_str());
	/* セッションの維持はここから始める (対は確立の直後に 1 回送り、以後は周期で送る) */
	StartMaintenanceThread();
	return 0;
}

/*
 * セッションの確立。機器の状態ごとに、recgvmvpfz で実機確認した列をたどる。
 * - 常駐 (0x0000): idle 投入、認証、IDLE コマンド
 * - Secure (0x0010): 認証、IDLE コマンド
 * - IDLE (0x0011): 前のセッションの残り。認証だけを試みる。解放まで済んだ
 *   IDLE では CER_START が status 1 で失敗する。再試行は繰り返さず、抜き挿しが
 *   必要な状態として失敗をそのまま返す
 * - TRC 系 (0x0001 / 0x0002 / 0x0004): 前のホストが残した状態。2 段階停止で
 *   IDLE へ戻してから認証する
 * - 異常 (0xffff): 回復は電源断だけ。転送を重ねずに失敗にする
 * 認証の後に失敗したときは、解放まで済ませてから戻る。解放を省くと機器が
 * 数分で 0xffff へ落ちるため、失敗の経路でも終了処理を通す。
 */
int FzDevice::StartSession()
{
	u16 state = 0;
	int ret = fz_read_state(&core_, &state);
	if (ret)
		return ret;
	if (state == FZ_STATE_ERROR) {
		msg_err("FZ: the device is in the error state (0xffff); unplug and replug it\n");
		return -EIO;
	}
	const u16 entry_state = state;
	bool need_idle_cmd = false;
	if (state == FZ_STATE_RESIDENT) {
		ret = fz_boot(&core_, idle_fw_.data(), idle_fw_.size(), &state);
		if (ret)
			return ret;
		if (state != FZ_STATE_SECURE) {
			msg_err("FZ: unexpected STATE 0x%04x after boot\n", state);
			return -EIO;
		}
		need_idle_cmd = true;
	} else if (state == FZ_STATE_TRC || state == FZ_STATE_TRC_IRQ ||
		   state == FZ_STATE_STOPPED) {
		ret = fz_return_to_idle(&core_, &state);
		if (ret)
			return ret;
	} else if (state == FZ_STATE_SECURE) {
		need_idle_cmd = true;
	} else if (state != FZ_STATE_IDLE) {
		msg_err("FZ: unexpected STATE 0x%04x\n", state);
		return -EIO;
	}

	ret = fz_authenticate(&core_);
	if (ret) {
		if (entry_state == FZ_STATE_IDLE)
			msg_err("FZ: the session was already released; unplug and replug the device\n");
		return ret;
	}
	session_ = true;
	if (need_idle_cmd) {
		ret = fz_go_idle(&core_, &state);
		if (!ret && state != FZ_STATE_IDLE)
			ret = -EIO;
		if (ret) {
			fz_shutdown(&core_);
			session_ = false;
			return ret;
		}
	}

	/*
	 * B-CAS 初期化 (カード情報の取得と Contents Key の取得) は両モードで
	 * 同じに行う。raw の経路は復号を持たないが、データ経路であるセキュア
	 * EP のセッション確立 (retain) は受信そのものに要る。retain を省いた
	 * 実機確認では、選局と開始の応答は正常でも 60 秒で 0 バイトとなり、
	 * 機器が 0xffff へ落ちた。そのため初期化の失敗は両モードとも Init の
	 * 失敗として表に出す (黙って 0 バイトを録れる方が悪い)。
	 */
	{
		struct fz_card_info info = {};
		ret = fz_bcas_init(&core_, &info);
		if (ret) {
			fz_shutdown(&core_);
			session_ = false;
			return ret;
		}
		card_info_ = info;
		card_info_valid_ = true;
		msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE,
			   "FZ: B-CAS card ID %" PRIu64 "\n",
			   static_cast<std::uint64_t>(card_info_.card_id));
	}

	ret = fz_set_gpio(&core_);
	if (!ret) {
		u8 reg03 = 0;
		ret = fz_tuner_init(&core_, &reg03);
		if (!ret)
			msg_dbg("FZ: tuner init reg03=0x%02x\n", reg03);
	}
	if (ret) {
		fz_shutdown(&core_);
		session_ = false;
		return ret;
	}
	return 0;
}

void FzDevice::StartMaintenanceThread()
{
	/* 最初の対はスレッドの開始直後に送る (recgvmvpfz の +0 秒の発火と同じ) */
	last_pair_ = std::chrono::steady_clock::now() - kPairInterval;
	maintenance_stop_ = false;
	maintenance_thread_ = std::thread(&FzDevice::MaintenanceLoop, this);
}

void FzDevice::StopMaintenanceThread()
{
	maintenance_stop_ = true;
	if (maintenance_thread_.joinable())
		maintenance_thread_.join();
}

/*
 * セッション維持のスレッド。周期対 (約 31 秒) と定常ポーリング (約 58 ミリ秒) を、
 * 制御側の経路だけで回す。TS の受信スレッドと受信バッファへは待ちを持ち込まない。
 * ポーリングは割り込みメッセージの受けと IRQ の書き戻しで、停止遷移の前提になる。
 * 対の失敗はセッションが失われたことを意味するため、受信中なら受信の失敗として
 * 通知し、このスレッドを終える。以後の操作は各自の呼び出しで明示的に失敗する。
 * ポーリングの一時的な失敗はログに 1 度だけ残して続ける (対が生きていれば
 * セッションは保てるため)。
 */
void FzDevice::MaintenanceLoop()
{
	auto next_poll = std::chrono::steady_clock::now();
	bool poll_failed = false;
	while (!maintenance_stop_) {
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
		if (maintenance_stop_)
			break;
		const auto now = std::chrono::steady_clock::now();
		if (now - last_pair_ >= kPairInterval) {
			u32 status1 = 0, status2 = 0;
			int ret;
			{
				std::lock_guard<std::mutex> control_lock(control_mutex_);
				ret = fz_periodic_pair(&core_, &status1, &status2);
			}
			if (ret || status1 || status2) {
				msg_err("FZ: periodic pair failed (ret=%d status=0x%08x/0x%08x); the session is lost\n",
					ret, status1, status2);
				session_lost_ = true;
				if (streaming_)
					FailStream();
				return;
			}
			last_pair_ = now;
		}
		if (now >= next_poll) {
			next_poll = now + kPollInterval;
			int ret;
			{
				std::lock_guard<std::mutex> control_lock(control_mutex_);
				ret = fz_poll_status(&core_, nullptr, nullptr);
			}
			if (ret == -ENODEV) {
				msg_err("FZ: status polling lost the device (%d)\n", ret);
				session_lost_ = true;
				if (streaming_)
					FailStream();
				return;
			}
			if (ret && !poll_failed) {
				msg_err("FZ: status polling failed (%d)\n", ret);
				poll_failed = true;
			} else if (!ret) {
				poll_failed = false;
			}
		}
	}
}

void FzDevice::Term()
{
	if (initialized_.exchange(false) && receiver_)
		receiver_manager_.Unregister(receiver_.get());
	std::shared_ptr<ReceiverBase::StreamBuffer> failed_buffer;
	std::unique_ptr<Receiver> receiver;
	{
		std::lock_guard<std::recursive_mutex> lock(mutex_);
		StopMaintenanceThread();
		/* カードのエミュレーション状態 (連番、組み立て中 APDU、応答保持) も一括して破棄する */
		card_link_.ResetEmulation();
		/*
		 * 終了処理は TS の受信を回したまま行う。受信を止めてから停止コマンドを
		 * 送ると機器側の遷移が始まらない (実機確認)。そのため、バスの読み出しを
		 * 止める前に fz_shutdown を通す。解放まで済ませると、機器は健全な
		 * IDLE に残る。
		 */
		if (session_ && available_) {
			std::lock_guard<std::mutex> control_lock(control_mutex_);
			fz_shutdown(&core_);
		}
		session_ = false;
		card_info_valid_ = false;
		if (bus_initialized_ && streaming_)
			itedtv_bus_stop_streaming(&stream_bus_);
		streaming_ = false;
		carry_.clear();
		if (buffer_started_ && buffer_)
			buffer_->Stop();
		buffer_started_ = false;
		receiver_open_ = false;
		capture_ = false;
		locked_ = false;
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
		idle_fw_.clear();
		idle_fw_.shrink_to_fit();
		trc_fw_.clear();
		trc_fw_.shrink_to_fit();
	}
	receiver.reset();
}

void FzDevice::SetAvailability(bool available)
{
	std::shared_ptr<ReceiverBase::StreamBuffer> failed_buffer;
	{
		std::lock_guard<std::recursive_mutex> lock(mutex_);
		available_ = available;
		if (!available) {
			/* 切断時は受信を止め、セッションの状態を一括して破棄する (再接続後に古い鍵を使わない) */
			StopMaintenanceThread();
			card_link_.ResetEmulation();
			StopStream();
			session_ = false;
			trc_stopped_ = false;
			card_info_valid_ = false;
			capture_ = false;
			locked_ = false;
			std::memset(&core_, 0, sizeof(core_));
			failed_buffer = buffer_;
		}
	}
	if (failed_buffer)
		failed_buffer->NotifyStreamFailure();
}

ReceiverBase *FzDevice::GetReceiver(int id) const
{
	if (id != 0)
		throw std::out_of_range("receiver id out of range");
	return receiver_.get();
}

/*
 * カードの中継の実体。セッションはデバイスが所有し、利用者が個別に張ることはない。
 * 共通層の呼び出しはすべて control_mutex_ の下で行う (取得順は card_link_ の
 * mutex_ の後に control_mutex_)。中継は制御側の経路だけで完結させ、受信中の
 * 中継が TS へ与える影響は実機試験で確かめる (設計の「先に確かめるべき危険」)。
 */
int FzDevice::RelayCardApdu(const std::uint8_t *apdu, std::size_t apdu_len,
			    std::uint8_t *response, std::size_t response_capacity,
			    std::size_t &response_len)
{
	std::lock_guard<std::mutex> control_lock(control_mutex_);
	if (!SessionUsable())
		return -ENODEV;
	std::size_t out_len = 0;
	const int ret = fz_bcas_relay(&core_, apdu, apdu_len, response,
				      response_capacity, &out_len);
	if (ret)
		return ret;
	response_len = out_len;
	return 0;
}

int FzDevice::OpenCard()
{
	/* セッションとリーダ初期化が済んでいるときだけカードを開ける。セッション自体は閉じない */
	if (!SessionUsable() || !card_info_valid_)
		return -ENODEV;
	return card_link_.OpenCard();
}

void FzDevice::CloseCard()
{
	/* セッションはデバイスの所有のため、ここではエミュレーションの状態だけを閉じる */
	card_link_.CloseCard();
}

int FzDevice::DetectCard(bool &detected)
{
	if (!SessionUsable())
		return -ENODEV;
	/* 挿入の検出はリーダ初期化 (INT の中継) の成否が根拠。検出用の状態読みは持たない */
	detected = card_info_valid_;
	return 0;
}

int FzDevice::ResetCard()
{
	if (!SessionUsable() || !card_info_valid_)
		return -ENODEV;
	return card_link_.ResetCard();
}

int FzDevice::SetCardBaudrate(std::uint32_t)
{
	/* 物理リンクは機器側が管理し、ホストから設定する手段は無いため、切り替えは不要で成功にする */
	return 0;
}

int FzDevice::IsCardDataReady(bool &ready)
{
	return card_link_.IsCardDataReady(ready);
}

int FzDevice::ReadCardData(std::uint8_t *buf, std::uint8_t &len)
{
	return card_link_.ReadCardData(buf, len);
}

int FzDevice::WriteCardData(const std::uint8_t *buf, std::uint8_t len)
{
	return card_link_.WriteCardData(buf, len);
}

void FzDevice::FailStream()
{
	stream_failed_ = true;
	if (buffer_)
		buffer_->NotifyStreamFailure();
}

/*
 * TS の受け口。届いた塊をそのまま処理せず、188 バイトのパケットへそろえてから
 * 受信機のバッファへ書く。device モードではパケットごとに Contents Key で復号する。
 * 同期を失った場合は、次のパケット境界 (0x47 が 188 バイト先にもある位置) まで
 * 捨てて回復する。長い待ちは持ち込まない。
 */
int FzDevice::StreamHandler(void *context, void *data, u32 size)
{
	auto &device = *static_cast<FzDevice *>(context);
	if (!data || !size) {
		device.FailStream();
		return -EIO;
	}
	if (!device.buffer_ || !device.available_)
		return -ENODEV;
	const auto *bytes = static_cast<const std::uint8_t *>(data);
	device.carry_.insert(device.carry_.end(), bytes, bytes + size);
	std::size_t pos = 0;
	bool wrote = false;
	while (device.carry_.size() - pos >= 188) {
		if (device.carry_[pos] != 0x47) {
			std::size_t next = pos + 1;
			bool found = false;
			for (; next + 188 < device.carry_.size(); ++next) {
				if (device.carry_[next] == 0x47 &&
				    device.carry_[next + 188] == 0x47) {
					found = true;
					break;
				}
			}
			if (!found) {
				/* 確認できる境界が無い部分は捨て、末尾の 188 バイトだけを次の塊とのつなぎに残す */
				if (device.carry_.size() - pos > 188)
					pos = device.carry_.size() - 188;
				break;
			}
			pos = next;
			continue;
		}
		const std::uint8_t *packet = device.carry_.data() + pos;
		/*
		 * raw の実機確認用: スクランブルのかかった最初のパケット (PID と
		 * スクランブル制御) を受信の開始ごとに 1 度だけログへ出す。raw の
		 * 出力は EP のバイト列そのまま (設計 D5) のため、放送の ES では
		 * 制御が 0 以外 (暗号化あり) のパケットが届く。device の出力は
		 * 復号で制御が 0 に戻るため、ログとファイルの双方で見分けられる。
		 * PSI など制御 0 のパケットでは出さない (誤読を避けるため)。
		 */
		if (device.stream_mode_ == StreamMode::kRaw &&
		    !device.raw_scramble_logged_ && (packet[3] & 0xc0)) {
			device.raw_scramble_logged_ = true;
			msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_TS,
				   "FZ: raw stream: first scrambled packet pid=0x%04x, scrambling control=%u (EP bytes pass through)\n",
				   ((packet[1] & 0x1f) << 8) | packet[2],
				   (packet[3] >> 6) & 0x3);
		}
		std::size_t written = 188;
		if (device.stream_mode_ == StreamMode::kDevice &&
		    device.core_.has_contents_key) {
			std::array<std::uint8_t, 188> scratch;
			std::memcpy(scratch.data(), packet, 188);
			fz_ts_decrypt_packet(device.core_.contents_key, scratch.data());
			if (!device.buffer_->Write(scratch.data(), written)) {
				device.carry_.erase(device.carry_.begin(),
						    device.carry_.begin() + pos);
				return -ENOBUFS;
			}
		} else {
			if (!device.buffer_->Write(packet, written)) {
				device.carry_.erase(device.carry_.begin(),
						    device.carry_.begin() + pos);
				return -ENOBUFS;
			}
		}
		wrote = true;
		pos += 188;
	}
	device.carry_.erase(device.carry_.begin(), device.carry_.begin() + pos);
	if (wrote)
		device.buffer_->NotifyWrite();
	return 0;
}

int FzDevice::StartStream()
{
	if (!SessionUsable() || !bus_initialized_)
		return -ENODEV;
	if (streaming_)
		return stream_failed_ ? -EIO : 0;
	stream_failed_ = false;
	carry_.clear();
	raw_scramble_logged_ = false;
	/*
	 * 開始の順序は固定 (ClearHalt、START、ACK、100 ミリ秒待ちは共通層が持つ)。
	 * 読み出しは START の後に始める。PID フィルタの登録は device モードの
	 * 公式フローで、登録列が ch27 の分しか無いため ch27 のときだけ行う
	 * (登録がなくても TS は流れることは実機で確認済み)。
	 */
	{
		std::lock_guard<std::mutex> control_lock(control_mutex_);
		int ret = fz_start_stream(&core_);
		if (ret)
			return ret;
		if (stream_mode_ == StreamMode::kDevice && channel_ == 27) {
			ret = fz_register_pid_filter(&core_);
			if (ret) {
				fz_stop_stream(&core_);
				return ret;
			}
		}
	}
	const int ret = itedtv_bus_start_streaming(&stream_bus_, StreamHandler, this);
	if (ret) {
		std::lock_guard<std::mutex> control_lock(control_mutex_);
		fz_stop_stream(&core_);
		return ret;
	}
	streaming_ = true;
	/* 受信が始まったので、次回の停止では停止対が要る */
	trc_stopped_ = false;
	return 0;
}

int FzDevice::StopStream()
{
	int ret = 0;
	/*
	 * 停止対は EP TS の読み出しを回したままでないと進まない
	 * (PROTOCOL.md §13、実機確認)。そのため、読み出しを止める前に、
	 * 受信中のまま停止対でストリーム機構を静定させる。以前の形
	 * (停止コマンドのサブ 0x00 だけを送って読み出しを止める) では
	 * STATE が 0x0002 に残り、再選局で送る停止対が STATE_CHANGE を
	 * 受けられずに失敗した。対が済んだことは trc_stopped_ へ記録し、
	 * 再選局では対を送り直さない。
	 */
	if (available_ && session_) {
		std::lock_guard<std::mutex> control_lock(control_mutex_);
		u16 state = 0;
		if (fz_read_state(&core_, &state)) {
			msg_err("FZ: stream stop: STATE unreadable\n");
			fz_stop_stream(&core_);
		} else if (state == FZ_STATE_TRC || state == FZ_STATE_TRC_IRQ ||
			   state == FZ_STATE_STOPPED) {
			u16 after = 0;
			if (!fz_stop_pair(&core_, &after))
				trc_stopped_ = true;
			else
				fz_stop_stream(&core_);
		} else {
			fz_stop_stream(&core_);
		}
	}
	if (bus_initialized_ && streaming_)
		ret = itedtv_bus_stop_streaming(&stream_bus_);
	streaming_ = false;
	carry_.clear();
	return ret;
}

int FzDevice::ControlInCallback(void *context, u8 request_type, u8 request,
				u16 value, u16 index, void *buffer,
				std::size_t length, u32 timeout_ms)
{
	return static_cast<FzDevice *>(context)->Control(true, request_type, request,
		value, index, buffer, length, timeout_ms);
}

int FzDevice::ControlOutCallback(void *context, u8 request_type, u8 request,
				 u16 value, u16 index, const void *buffer,
				 std::size_t length, u32 timeout_ms)
{
	return static_cast<FzDevice *>(context)->Control(false, request_type, request,
		value, index, const_cast<void *>(buffer), length, timeout_ms);
}

int FzDevice::Control(bool in, u8 request_type, u8 request, u16 value, u16 index,
		      void *buffer, std::size_t length, unsigned int timeout_ms)
{
	if (!available_)
		return -ENODEV;
	if (length && !buffer)
		return -EINVAL;
	if (length > 0xffff)
		return -EINVAL;
	/* 方向は request_type の最上位ビットで決まる。呼び出し側 (共通層) の指定と食い違う転送は送らない。 */
	if (!in != !(request_type & 0x80))
		return -EINVAL;
#if defined(__APPLE__) || defined(PX4_USERLAND)
	const int ret = libusb_control_transfer(usb_dev_.handle, request_type, request,
		value, index, static_cast<unsigned char *>(buffer),
		static_cast<std::uint16_t>(length), timeout_ms);
	if (ret == LIBUSB_ERROR_TIMEOUT)
		return -ETIMEDOUT;
	if (ret == LIBUSB_ERROR_NO_DEVICE)
		return -ENODEV;
	if (ret < 0)
		return -EIO;
	return ret;
#else
	WINUSB_SETUP_PACKET setup = {};
	setup.RequestType = request_type;
	setup.Request = request;
	setup.Value = value;
	setup.Index = index;
	setup.Length = static_cast<USHORT>(length);
	ULONG transferred = 0;
	/*
	 * 共通層は OUT のデータに読み取り専用の定数を渡す。WinUSB は読み取り専用の
	 * 領域を ERROR_NOACCESS で拒むため、OUT は書き込める領域へ写してから送る。
	 */
	std::vector<u8> out_data;
	PUCHAR data = static_cast<PUCHAR>(buffer);
	if (!in && length) {
		try {
			out_data.assign(data, data + length);
		} catch (const std::bad_alloc &) {
			return -ENOMEM;
		}
		data = out_data.data();
	}
	if (!WinUsb_ControlTransfer(usb_dev_.winusb, setup,
				    data,
				    static_cast<ULONG>(length), &transferred, nullptr))
		return GetLastError() == ERROR_SEM_TIMEOUT ? -ETIMEDOUT : -EIO;
	return static_cast<int>(transferred);
#endif
}

#if !defined(__APPLE__) && !defined(PX4_USERLAND)
/*
 * WinUSB のバルクと割り込みのパイプは、既定ではタイムアウトしない。通知の無い
 * 割り込みの読み出しが戻らないと、control_mutex_ を持ったまま止まって周期対を
 * 送れなくなるため、転送のたびに呼び出し側の期限を設定する。
 */
bool FzDevice::SetPipeTimeout(u8 endpoint, unsigned int timeout_ms)
{
	ULONG value = timeout_ms;
	return WinUsb_SetPipePolicy(usb_dev_.winusb, endpoint, PIPE_TRANSFER_TIMEOUT,
				    sizeof(value), &value) != FALSE;
}
#endif

int FzDevice::BulkOutCallback(void *context, u8 endpoint, const void *buffer,
			      std::size_t length, u32 timeout_ms)
{
	return static_cast<FzDevice *>(context)->BulkOut(endpoint, buffer, length,
							 timeout_ms);
}

int FzDevice::BulkOut(u8 endpoint, const void *buffer, std::size_t length,
		      unsigned int timeout_ms)
{
	if (!available_)
		return -ENODEV;
	if (length && !buffer)
		return -EINVAL;
	if (length > static_cast<std::size_t>((std::numeric_limits<int>::max)()))
		return -EINVAL;
	/* 方向はエンドポイントの向きで決まる。OUT のエンドポイント以外への書き込みは送らない。 */
	if (endpoint & 0x80)
		return -EINVAL;
#if defined(__APPLE__) || defined(PX4_USERLAND)
	int transferred = 0;
	const int ret = libusb_bulk_transfer(usb_dev_.handle, endpoint,
		static_cast<unsigned char *>(const_cast<void *>(buffer)),
		static_cast<int>(length), &transferred, timeout_ms);
	if (ret == LIBUSB_ERROR_TIMEOUT)
		return transferred > 0 ? transferred : -ETIMEDOUT;
	if (ret == LIBUSB_ERROR_NO_DEVICE)
		return -ENODEV;
	if (ret)
		return -EIO;
	return transferred;
#else
	if (!SetPipeTimeout(endpoint, timeout_ms))
		return -EIO;
	ULONG transferred = 0;
	if (!WinUsb_WritePipe(usb_dev_.winusb, endpoint,
			      static_cast<PUCHAR>(const_cast<void *>(buffer)),
			      static_cast<ULONG>(length), &transferred, nullptr))
		return GetLastError() == ERROR_SEM_TIMEOUT
			? (transferred > 0 ? static_cast<int>(transferred) : -ETIMEDOUT)
			: -EIO;
	return static_cast<int>(transferred);
#endif
}

int FzDevice::InterruptInCallback(void *context, u8 endpoint, void *buffer,
				  std::size_t length, u32 timeout_ms)
{
	return static_cast<FzDevice *>(context)->InterruptIn(endpoint, buffer, length,
							    timeout_ms);
}

int FzDevice::InterruptIn(u8 endpoint, void *buffer, std::size_t length,
			  unsigned int timeout_ms)
{
	if (!available_)
		return -ENODEV;
	if (length && !buffer)
		return -EINVAL;
	if (length > static_cast<std::size_t>((std::numeric_limits<int>::max)()))
		return -EINVAL;
	if (!(endpoint & 0x80))
		return -EINVAL;
#if defined(__APPLE__) || defined(PX4_USERLAND)
	int transferred = 0;
	const int ret = libusb_interrupt_transfer(usb_dev_.handle, endpoint,
		static_cast<unsigned char *>(buffer), static_cast<int>(length),
		&transferred, timeout_ms);
	if (ret == LIBUSB_ERROR_TIMEOUT)
		return transferred > 0 ? transferred : -ETIMEDOUT;
	if (ret == LIBUSB_ERROR_NO_DEVICE)
		return -ENODEV;
	if (ret)
		return -EIO;
	return transferred;
#else
	if (!SetPipeTimeout(endpoint, timeout_ms))
		return -EIO;
	ULONG transferred = 0;
	if (!WinUsb_ReadPipe(usb_dev_.winusb, endpoint,
			     static_cast<PUCHAR>(buffer),
			     static_cast<ULONG>(length), &transferred, nullptr))
		return GetLastError() == ERROR_SEM_TIMEOUT
			? (transferred > 0 ? static_cast<int>(transferred) : -ETIMEDOUT)
			: -EIO;
	return static_cast<int>(transferred);
#endif
}

int FzDevice::ClearHaltCallback(void *context, u8 endpoint)
{
	return static_cast<FzDevice *>(context)->ClearHalt(endpoint);
}

int FzDevice::ClearHalt(u8 endpoint)
{
	if (!available_)
		return -ENODEV;
#if defined(__APPLE__) || defined(PX4_USERLAND)
	const int ret = libusb_clear_halt(usb_dev_.handle, endpoint);
	if (ret == LIBUSB_ERROR_NO_DEVICE)
		return -ENODEV;
	return ret ? -EIO : 0;
#else
	return WinUsb_ResetPipe(usb_dev_.winusb, endpoint) ? 0 : -EIO;
#endif
}

void FzDevice::SleepCallback(void *, unsigned int milliseconds)
{
	std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

void FzDevice::LogCallback(void *, int level, const char *format, ...)
{
	char message[512] = {};
	va_list args;
	va_start(args, format);
	std::vsnprintf(message, sizeof(message), format, args);
	va_end(args);
	/* 共通層のメッセージは "fz:" の前置きと末尾の改行をすでに持つ */
	if (level <= FZ_LOG_ERR)
		msg_err("%s", message);
	else if (level == FZ_LOG_INFO)
		msg_info("%s", message);
	else
		msg_dbg("%s", message);
}

/*
 * クライアントの接続は、機材の抜去の後にも、受信機の Close() を呼ぶ。Close() が戻るまで受信機を破棄しないと、
 * 破棄済みのオブジェクトの仮想関数を呼ぶ。他の機種の受信機と同じ契約。
 */
FzDevice::Receiver::~Receiver()
{
	std::unique_lock<std::recursive_mutex> lock(parent_.mutex_);
	parent_.close_cond_.wait(lock, [this] { return !parent_.client_open_; });
}

int FzDevice::Receiver::Open()
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	if (!parent_.SessionUsable())
		return -ENODEV;
	if (parent_.receiver_open_)
		return -EALREADY;
	parent_.receiver_open_ = true;
	parent_.client_open_ = true;
	return 0;
}

void FzDevice::Receiver::Close()
{
	SetCapture(false);
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	parent_.receiver_open_ = false;
	parent_.client_open_ = false;
	parent_.locked_ = false;
	parent_.close_cond_.notify_all();
}

/* 地上波専用機に LNB 給電はなく、OFF だけを受け付ける (DT181、DT295 と同じ)。 */
int FzDevice::Receiver::SetLnbVoltage(std::int32_t voltage)
{
	return voltage == 0 ? 0 : -ENOSYS;
}

int FzDevice::Receiver::PrepareTune()
{
	if (!parent_.SessionUsable() || !parent_.receiver_open_)
		return -ENODEV;
	if (params_.system != SystemType::ISDB_T)
		return -ENOSYS;
	if (params_.bandwidth && params_.bandwidth != 6)
		return -EINVAL;
	/* 周波数は kHz。UHF 13〜62ch の中心周波数だけを受け付ける */
	int channel = 0;
	if (!ChannelFromFreq(params_.freq, channel))
		return -EINVAL;
	return 0;
}

int FzDevice::Receiver::SetFrequency()
{
	int ret = 0;
	/* 受信中の選局は、受信を止めてから行う (前のチャンネルの TS とバッファの端数を次へ持ち越さない) */
	if (parent_.streaming_)
		ret = parent_.StopStream();
	if (!ret && parent_.buffer_ && !parent_.buffer_->Purge())
		ret = -EIO;
	if (!ret) {
		parent_.locked_ = false;
		int channel = 0;
		if (!ChannelFromFreq(params_.freq, channel))
			return -EINVAL;
		bool locked = false;
		int strength = 0;
		u16 state = 0;
		{
			std::lock_guard<std::mutex> control_lock(parent_.control_mutex_);
			/*
			 * 再選局の分岐は、機器の STATE と、停止対が済んでいるか
			 * (trc_stopped_) で決める。停止対は EP TS の読み出しを
			 * 回したままでないと進まないため、受信中だったときは
			 * StopStream が読み出しを止める前に済ませている。ここで
			 * 対を送るのは、対が済んでいない TRC 系の残存状態
			 * (前のホストが残した状態など) だけに限る。対が済んで
			 * いれば、TRC ファームは投入したまま選局だけを行う。
			 * IDLE 状態からの初回の選局は従来どおり、選局の後に
			 * TRC を投入する。
			 */
			bool reload_trc = false;
			ret = fz_read_state(&parent_.core_, &state);
			if (!ret) {
				msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE,
					   "FZ: tune: STATE 0x%04x, TRC stopped: %d\n",
					   state, parent_.trc_stopped_ ? 1 : 0);
				if (state == FZ_STATE_IDLE) {
					reload_trc = true;
				} else if (state == FZ_STATE_TRC && parent_.trc_stopped_) {
					/* 停止対は済んでいる。対も TRC 投入も送らない */
				} else if (state == FZ_STATE_TRC || state == FZ_STATE_TRC_IRQ ||
					   state == FZ_STATE_STOPPED) {
					ret = fz_stop_pair(&parent_.core_, &state);
					if (!ret)
						parent_.trc_stopped_ = true;
				} else {
					ret = -EIO;
				}
			}
			if (!ret)
				ret = fz_tune(&parent_.core_, channel, &locked, &strength);
			if (!ret && !locked)
				ret = -ETIMEDOUT;
			/* TRC の投入は IDLE からの経路だけ。投入後の STATE が TRC (0x0001) であることまで確かめる */
			if (!ret && reload_trc) {
				ret = fz_load_trc(&parent_.core_, parent_.trc_fw_.data(),
						  parent_.trc_fw_.size(), &state);
				if (!ret && state != FZ_STATE_TRC)
					ret = -EIO;
				if (!ret)
					parent_.trc_stopped_ = true;
			}
		}
		if (!ret) {
			parent_.locked_ = true;
			parent_.strength_ = strength;
			parent_.channel_ = channel;
			msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE,
				   "FZ: tuned ch%d (strength %d/100)\n", channel, strength);
		}
	}
	return ret;
}

int FzDevice::Receiver::CheckLock(bool &locked)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	locked = false;
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	/* ロックは選局 (fz_tune) が内部で待って確定している。ここでは転送しない */
	locked = parent_.locked_;
	return 0;
}

int FzDevice::Receiver::SetCapture(bool capture)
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

int FzDevice::Receiver::ReadStat(command::StatType, std::int32_t &)
{
	/*
	 * 信号強度は公式の換算表による 0〜100 の値が選局時に得られるが、この枠組みの
	 * SIGNAL_STRENGTH の尺度は定まっていない。換算していない値を返さないため、
	 * すべての種類を未対応にする (DT181、DT295 と同じ判断)。強度は選局のログへ出す。
	 */
	return -ENOSYS;
}

int FzDevice::Receiver::SetStreamId()
{
	/* 地上波に TS の選択はないため、何もしない成功にする */
	return 0;
}

bool FzDevice::Receiver::TuneOverride(std::uint32_t timeout, bool &result)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	result = false;
	(void)timeout; /* ロックまでの待ちは共通層の選局が持ち、要求期限での打ち切りはしない */
	const std::uint64_t tune_start_ms = msg_now_ms();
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
			   "FZ tune failed: freq_khz=%u locked=%u result=%d\n",
			   params_.freq, locked ? 1U : 0U, ret);
	}
	return true;
}

} // namespace px4
