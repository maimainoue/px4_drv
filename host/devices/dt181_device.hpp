#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "device_base.hpp"
#include "itedtv_bus.h"
#include "dt181_card_link.hpp"
#include "dt181_core.h"
#include "dt181_parity_fix.hpp"
#include "dt181_ts.h"

namespace px4 {

/*
 * PIXELA PIX-DT181-PU0 (USB 06b8:102b) のホスト側の実装 (地上波 1 受信機)。
 * プロトコル (電源と FPGA 投入、RSA/AES-CTR のセッション確立、選局、TS の復号) は
 * 共通層 (driver/common/dt181) が持ち、このクラスは USB のバルク転送と受信機の契約だけを担う。
 * ファームウェアは利用者が fwtool で公式アプリから抽出した dt181.bin (P181A1 形式) を
 * 実行ファイルと同じディレクトリへ置く (リポジトリには含まれない)。
 * 受信のモードは INI の Dt181StreamMode で選ぶ (設計 D4)。device は機器内蔵のカードで
 * 復号した TS、raw は復号しない全 TS (op 0x20 の ECM 探索モード 1)、raw_fix は raw に
 * スクランブルフラグを書き戻した TS (Dt181ParityFixer、設計 D6)。raw 系では受信の開始ごとに
 * ECM 探索モードを明示的に設定するため、再開した受信へ前のモードが残ることはない。
 * raw_fix はカードが挿さっている場合だけ Init() が成功する。
 * 段階 4a で内蔵カードの提供 (CardServer) を実装し、HasCardReader() は真。カード経路は
 * APDU リレー (op 0x14) しかないため、T=1 の終端エミュレーション (Dt181CardLink) を介して
 * SmartCard へ接続する。設計と検証の範囲は docs/20261218_dt181_design.md を参照。
 */
class Dt181Device final : public DeviceBase {
public:
	Dt181Device(const std::wstring &path, const DeviceDefinition &definition,
		    std::uintptr_t index, ReceiverManager &receiver_manager);
	~Dt181Device() override;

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
	int SetCardIoTimeout(std::uint32_t timeout_ms) override;
	int IsCardDataReady(bool &ready) override;
	int ReadCardData(std::uint8_t *buf, std::uint8_t &len) override;
	int WriteCardData(const std::uint8_t *buf, std::uint8_t len) override;

private:
	class Receiver;

	static int BulkOutCallback(void *context, u8 endpoint, const void *buffer,
		std::size_t length, u32 timeout_ms);
	static int BulkInCallback(void *context, u8 endpoint, void *buffer,
		std::size_t length, u32 timeout_ms);
	static void SleepCallback(void *context, unsigned int milliseconds);
	static u64 NowCallback(void *context);
	static void LogCallback(void *context, int level, const char *format, ...);
	static int RandCallback(void *context, void *buffer, std::size_t length);
	static int StreamHandler(void *context, void *data, u32 size);
	static int TsSink(void *context, const u8 *data, std::size_t length);

	int Bulk(bool in, u8 endpoint, void *buffer, std::size_t length, unsigned int timeout_ms);
	int LoadFirmware();
	/* カードのリレー実体。Dt181CardLink から呼ばれ、control_mutex_ の下で dt181_bcas_relay() を呼ぶ。 */
	int RelayCardApdu(const std::uint8_t *apdu, std::size_t apdu_len,
			  std::uint8_t *response, std::size_t response_capacity,
			  std::size_t &response_len);
	/* 受信を始める: dt181_start で context を得て復号器を作り、EP 0x82 の読み出しを始める。mutex_ を保持して呼ぶ。 */
	int StartStream();
	/* 受信を止める: 読み出しを止めてから dt181_stop を送る。mutex_ を保持して呼ぶ。 */
	int StopStream();
	void FailStream();
	/*
	 * raw_fix 用の受け口と補正スレッド。TsSink (復号器のコールバック) はパケットを
	 * キューへ積むだけで戻り、補正 (ECM リレーを含む) は FixerLoop のスレッドが行う。
	 * リレーの同期転送を TS の受け口から行うと libusb の転送コールバックの中での
	 * 同期転送になり LIBUSB_ERROR_BUSY になる (certify と同じ制約、実機確認済み)。
	 */
	int EnqueueFixerPacket(const u8 *data, std::size_t length);
	void StartFixerThread();
	void StopFixerThread();
	void FixerLoop();
	/* セッション維持 (certify) のスレッドの開始と停止。停止はスレッドの終了まで待つ。 */
	void StartCertifyThread();
	void StopCertifyThread();
	/* セッション維持 (certify) のスレッド本体。セッションが生きている間ずっと動く。 */
	void CertifyLoop();

	mutable std::recursive_mutex mutex_;
	/*
	 * 共通層 (dt181_core) の呼び出しを 1 つずつ通す。共通層の dev 状態 (連番 seq と送受の CTR) は
	 * スレッド安全ではないため、選局、セッション維持 (certify)、開始と停止のすべてをこの排他の下で行う。
	 * バルク転送のコールバックは、共通層の呼び出しの中 (この排他を保持した状態) でだけ動くので、
	 * コールバック側では取らない。取得順は mutex_ の後に control_mutex_ で統一する。
	 */
	std::mutex control_mutex_;
	/*
	 * 復号器 (decoder_) の初期化と、受信コールバックからの読み書きを直列化する。
	 * 転送の投入 (itedtv_bus_start_streaming) の直後からコールバックが走るため、
	 * dt181_ts_init が終わる前に届いた塊が、初期化途中の復号器へ触れないようにする。
	 * 保持するのは 1 回の feed と初期化の間だけで、待ちはどちらも短い。
	 */
	std::mutex decoder_mutex_;
	std::unique_ptr<Receiver> receiver_;
	std::shared_ptr<ReceiverBase::StreamBuffer> buffer_;
	struct dt181_dev core_ = {};
	struct dt181_tsdec decoder_ = {};
	struct itedtv_bus stream_bus_ = {};
	/* ファームウェア束 (P181A1) のセクション。fpga は電源投入、残りはセッション確立で使う。 */
	std::vector<std::uint8_t> fpga_;
	std::array<u8, 16> bootstrap_ = {};
	std::array<u8, 64> validation_ = {};
	bool card_present_ = false;
	/*
	 * カード提供の T=1 終端エミュレーション。状態はこのクラス自身の mutex_ で守られ、
	 * リレーの呼び出しは RelayCardApdu() 経由で control_mutex_ を取る。
	 * 取得順は card_link_ の mutex_ の後に control_mutex_ で、逆順は作らない。
	 */
	Dt181CardLink card_link_;
	/* Init() で解釈した受信のモード (Dt181StreamMode)。受信の開始ごとの分岐はこの値で決まる */
	enum class StreamMode { kDevice, kRaw, kRawFix };
	StreamMode stream_mode_ = StreamMode::kDevice;
	/*
	 * raw_fix の補正器と、その入力キュー。補正器自体は FixerLoop のスレッドだけが触る。
	 * キューは fixer_queue_mutex_ で守り、上限を超えたら TsSink が失敗を返して
	 * 受信の失敗として通知する (黙って捨てると、欠けた TS が正常な録画に見えるため)。
	 * 上限は TS の速度 (約 11k パケット/秒) と ECM リレーの往復 (実測約 85 ms) から、
	 * リレーが数回続けて重なっても溢れない約 3 秒分にした。
	 */
	static constexpr std::size_t kFixerQueueMaxPackets = 32768;
	std::unique_ptr<Dt181ParityFixer> fixer_;
	std::thread fixer_thread_;
	std::mutex fixer_queue_mutex_;
	std::condition_variable fixer_queue_cond_;
	std::deque<std::array<std::uint8_t, 188>> fixer_queue_;
	bool fixer_stop_ = false;	/* fixer_queue_mutex_ の下で守る */
	/* certify のスレッドが間隔を測る。Init() でセッション確立時に戻す。 */
	std::chrono::steady_clock::time_point last_certify_{};
	std::thread certify_thread_;
	std::atomic_bool certify_stop_{false};

	unsigned int receiver_packets_ = 16384;
	unsigned int max_urbs_ = 16;
	std::atomic_bool available_{true};
	std::atomic_bool stream_failed_{false};
	std::atomic_bool initialized_{false};
	bool powered_ = false;	/* dt181_power が完了した (FPGA 投入済み) */
	bool session_ = false;	/* セッション確立とチューナー初期化が完了した */
	bool bus_initialized_ = false;
	/* certify のスレッドからも読むため atomic にする */
	std::atomic_bool streaming_{false};
	bool receiver_open_ = false;
	/* クライアントが Open した受信機を、まだ Close していない。機材の抜去の後も、Close が戻るまで受信機を破棄しない。 */
	bool client_open_ = false;
	std::condition_variable_any close_cond_;
	bool buffer_started_ = false;
	/* SetCapture(true) の状態と、選局でロックを確認できたか (選局は共通層がロックまで待つ) */
	bool capture_ = false;
	bool locked_ = false;
};

} // namespace px4
