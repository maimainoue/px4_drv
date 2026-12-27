#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "device_base.hpp"
#include "itedtv_bus.h"
#include "fz_card_link.hpp"
#include "fz_core.h"
#include "fz_ts.h"

namespace px4 {

/*
 * I-O DATA GV-MVP/FZ 系 (USB 04bb:0533 / 0539 / 053e / 053d) のホスト側の実装
 * (地上波 1 受信機と内蔵カード)。プロトコル (idle ファームウェア投入、Secure Auth、
 * B-CAS 中継、選局、TRC 投入、周期セキュアコマンド対、終了処理、TS の復号) は
 * 共通層 (driver/common/fz) が持ち、このクラスは USB の転送と受信機の契約だけを担う。
 * ファームウェアは利用者が fwtool で公式サポートソフトから抽出した
 * gvmvpfz_idle.bin と gvmvpfz_trc.bin を実行ファイルと同じディレクトリへ置く
 * (リポジトリには含まれない)。
 * 受信のモードは INI の FzStreamMode で選ぶ (設計 D4)。device は Contents Key で
 * 復号した TS、raw は EP 0x81 のバイト列をそのまま出す TS。raw の経路は
 * Contents Key の取得と復号を持たないが、カード提供のためにリーダの初期化
 * (fz_bcas_init_reader) だけは raw でも行う。カードが無い raw の利用を妨げない
 * ため、raw ではリーダ初期化の失敗を Init の失敗にしない (カードの操作は
 * その場合 -ENODEV で明示的に失敗する)。
 * セッションは電源サイクルごとに 1 回だけしか張れない (解放済み IDLE からは
 * 再認証できない)。セッションが開いている間は、受信の有無によらず周期対
 * (約 31 秒) と定常ポーリング (約 58 ミリ秒) を制御側のスレッドで維持する。
 * 対が止まると約 61 秒で機器がハングし、回復は抜き挿しだけになる。
 * カードの提供は CardServer の枠組みへ接続する (設計 D3)。カード経路は
 * セキュアチャネル経由の APDU 中継しかないため、T=1 の終端エミュレーション
 * (FzCardLink) を介して SmartCard へ接続する。セッションはデバイスが所有し、
 * 中継は control_mutex_ の下で受信の維持 (周期対、ポーリング) と直列化する。
 * 設計と検証の範囲は docs/20261224_fz_design.md を参照。
 */
class FzDevice final : public DeviceBase {
public:
	FzDevice(const std::wstring &path, const DeviceDefinition &definition,
		 std::uintptr_t index, ReceiverManager &receiver_manager);
	~FzDevice() override;

	int Init() override;
	void Term() override;
	void SetAvailability(bool available) override;
	ReceiverBase *GetReceiver(int id) const override;
	bool HasCardReader() const noexcept override { return true; }
	/* セッションは電源投入ごとに 1 回だけのため、生きている間はホストを常駐させる */
	bool RequiresResidentHost() const noexcept override { return SessionUsable(); }
	int OpenCard() override;
	void CloseCard() override;
	int DetectCard(bool &detected) override;
	int ResetCard() override;
	int SetCardBaudrate(std::uint32_t baudrate) override;
	int IsCardDataReady(bool &ready) override;
	int ReadCardData(std::uint8_t *buf, std::uint8_t &len) override;
	int WriteCardData(const std::uint8_t *buf, std::uint8_t len) override;

private:
	class Receiver;

	static int ControlInCallback(void *context, u8 request_type, u8 request,
		u16 value, u16 index, void *buffer, std::size_t length, u32 timeout_ms);
	static int ControlOutCallback(void *context, u8 request_type, u8 request,
		u16 value, u16 index, const void *buffer, std::size_t length, u32 timeout_ms);
	static int BulkOutCallback(void *context, u8 endpoint, const void *buffer,
		std::size_t length, u32 timeout_ms);
	static int InterruptInCallback(void *context, u8 endpoint, void *buffer,
		std::size_t length, u32 timeout_ms);
	static int ClearHaltCallback(void *context, u8 endpoint);
	static void SleepCallback(void *context, unsigned int milliseconds);
	static void LogCallback(void *context, int level, const char *format, ...);
	static int StreamHandler(void *context, void *data, u32 size);

	/* カードの中継の実体。FzCardLink から呼ばれ、control_mutex_ の下で fz_bcas_relay() を呼ぶ。 */
	int RelayCardApdu(const std::uint8_t *apdu, std::size_t apdu_len,
			  std::uint8_t *response, std::size_t response_capacity,
			  std::size_t &response_len);
	int Control(bool in, u8 request_type, u8 request, u16 value, u16 index,
		    void *buffer, std::size_t length, unsigned int timeout_ms);
	int BulkOut(u8 endpoint, const void *buffer, std::size_t length,
		    unsigned int timeout_ms);
	int InterruptIn(u8 endpoint, void *buffer, std::size_t length,
			unsigned int timeout_ms);
	int ClearHalt(u8 endpoint);
#if !defined(__APPLE__) && !defined(PX4_USERLAND)
	bool SetPipeTimeout(u8 endpoint, unsigned int timeout_ms);
#endif
	/* ファームウェア 1 本を読み、大きさとマジックを確かめて out へ入れる。 */
	int LoadFirmwareFile(const wchar_t *config_key, const wchar_t *default_name,
			     std::size_t expected_size, std::vector<std::uint8_t> &out);
	int LoadFirmware();
	/*
	 * セッションの確立: 状態に応じた起動列 (idle 投入、残存状態の後始末)、
	 * Secure Auth、IDLE 化、B-CAS 初期化 (device モードだけ)、チューナー初期化。
	 * mutex_ と control_mutex_ を保持して呼ぶ。失敗したときは、セッションが
	 * 張れた後なら fz_shutdown で解放まで済ませてから戻る。
	 */
	int StartSession();
	/* 受信を始める: START と PID フィルタ登録 (device モードだけ) の後に読み出しを始める。mutex_ を保持して呼ぶ。 */
	int StartStream();
	/* 受信を止める: 読み出しを回したまま停止対で静定させてから読み出しを止める。mutex_ を保持して呼ぶ。 */
	int StopStream();
	void FailStream();
	/* セッション維持 (周期対と定常ポーリング) のスレッドの開始と停止。停止はスレッドの終了まで待つ。 */
	void StartMaintenanceThread();
	void StopMaintenanceThread();
	/* セッション維持のスレッド本体。制御側の経路だけで完結し、受信の経路へ待ちを持ち込まない。 */
	void MaintenanceLoop();

	/*
	 * カード提供の T=1 終端。リレーは RelayCardApdu() 経由で control_mutex_ を取る。
	 * 取得順は card_link_ の mutex_ の後に control_mutex_ で、逆順は作らない。
	 */
	FzCardLink card_link_;
	mutable std::recursive_mutex mutex_;
	/*
	 * 共通層 (fz_core) の呼び出しを 1 つずつ通す。共通層の dev 状態 (連番と
	 * セッション鍵、対のカウンタ) はスレッド安全ではないため、選局、セッション
	 * 維持、開始と停止、終了処理のすべてをこの排他の下で行う。転送のコール
	 * バックは、共通層の呼び出しの中 (この排他を保持した状態) でだけ動くので、
	 * コールバック側では取らない。取得順は mutex_ の後に control_mutex_ で統一する。
	 */
	std::mutex control_mutex_;
	std::unique_ptr<Receiver> receiver_;
	std::shared_ptr<ReceiverBase::StreamBuffer> buffer_;
	struct fz_dev core_ = {};
	struct itedtv_bus stream_bus_ = {};
	std::vector<std::uint8_t> idle_fw_;
	std::vector<std::uint8_t> trc_fw_;
	/* リーダ初期化で得たカード情報。device は fz_bcas_init、raw は fz_bcas_init_reader で得る。カード ID はログへ出す */
	struct fz_card_info card_info_ = {};
	bool card_info_valid_ = false;
	/* Init() で解釈した受信のモード (FzStreamMode)。受信の開始ごとの分岐はこの値で決まる */
	enum class StreamMode { kDevice, kRaw };
	StreamMode stream_mode_ = StreamMode::kDevice;
	/*
	 * TS の端数の持ち越し。届いた塊は 188 バイトの倍数とは限らないため、
	 * そろったパケットだけを処理し、端数は次の塊とつなぐ。触るのは
	 * 受信のハンドラと、読み出しが止まっている間の開始と停止だけ。
	 */
	std::vector<std::uint8_t> carry_;
	std::thread maintenance_thread_;
	std::atomic_bool maintenance_stop_{false};
	/* 周期対の前回成功時刻。Init() でセッション確立時に戻す */
	std::chrono::steady_clock::time_point last_pair_{};

	unsigned int receiver_packets_ = 16384;
	unsigned int max_urbs_ = 16;
	std::atomic_bool available_{true};
	std::atomic_bool stream_failed_{false};
	std::atomic_bool initialized_{false};
	std::atomic_bool session_{false};	/* Secure Auth が済み、終了処理 (解放) がまだの状態 */
	/* 周期対の失敗などでセッションを失った状態。session_ は終了処理で解放を試みるために残す */
	std::atomic_bool session_lost_{false};
	/* 新しい操作を受け付けられるか */
	bool SessionUsable() const noexcept { return available_ && session_ && !session_lost_; }
	/* raw の経路の確認用: 受信の開始ごとに、スクランブルのかかった最初のパケットを 1 度だけログへ出す */
	bool raw_scramble_logged_ = false;
	/*
	 * TRC が投入済みで、ストリーム機構が静定している (停止対が済んだ、
	 * または TRC 投入の直後)。再選局で停止対と TRC 投入を送り直さない
	 * ための記録で、受信を始めると偽へ戻す。停止対は EP TS の読み出しを
	 * 回したままでないと進まないため、対は受信の停止時に済ませ、
	 * この記録だけを再選局へ引き継ぐ。
	 */
	bool trc_stopped_ = false;
	bool bus_initialized_ = false;
	/* 受信のハンドラからも読むため atomic にする */
	std::atomic_bool streaming_{false};
	bool receiver_open_ = false;
	/* クライアントが Open した受信機を、まだ Close していない。機材の抜去の後も、Close が戻るまで受信機を破棄しない。 */
	bool client_open_ = false;
	std::condition_variable_any close_cond_;
	bool buffer_started_ = false;
	/* SetCapture(true) の状態と、選局でロックを確認できたか (選局は共通層がロックまで待つ) */
	bool capture_ = false;
	bool locked_ = false;
	int strength_ = 0;
	/* 最後に選局した物理チャンネル。PID フィルタの登録列が ch27 の分しか無いため、登録の判断に使う */
	int channel_ = 0;
};

} // namespace px4
