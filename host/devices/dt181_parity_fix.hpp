// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>

namespace px4 {

/*
 * カードの初期設定条件 (INT、APDU 90 30) の応答から読んだ、MULTI2 に必要な初期値。
 * 切り方は recpixy の internal/bcas ParseINT と同じ (返り値 [4:6] が 0x2100、
 * システム鍵 [16:48] の 32 バイト、CBC 初期値 [48:56] の 8 バイト)。
 */
struct Dt181CardInit final {
	std::uint16_t ca_system_id = 0;
	std::array<std::uint8_t, 32> system_key = {};
	std::array<std::uint8_t, 8> cbc_init = {};
};

/* INT の応答を読む。形が合わない応答は推測で直さず、負の errno を返す */
int Dt181ParseCardInit(const std::uint8_t *response, std::size_t response_len,
		       Dt181CardInit &init);

/*
 * PIX-DT181-PU0 の raw_fix 用スクランブルフラグ (parity) 補正器。
 *
 * ECM 探索モード 1 では FPGA が復号しないため、復号済みリンク復号の後の TS は
 * スクランブルされたまま出るが、TS ヘッダの tsc 2 ビットは USB リンク暗号化の
 * 表示に転用されて 0 に戻っている。このクラスは recpixy の internal/parity Fixer と
 * internal/bcas ECMTracker の方式を移したもので、PAT/PMT を学習して番組ごとの
 * ECM PID を追い、ECM の内容が変わるたびにカードへリレーして偶奇の鍵ペアを得て、
 * 映像・音声の unit start の先頭を両方の鍵で試し復号してその区間の parity を
 * 確定し、対象番組の ES パケットの tsc へ偶数なら 0b10、奇数なら 0b11 を
 * 書き戻す。ペイロードは復号しない。parity が確定しない区間のパケットは
 * tsc 0 のまま出す (推測で付けない)。
 *
 * リレーは RelayFunction として注入する (Dt181CardLink と同じ形)。
 * リレーはカード応答待ち (実測で ECM 約 85 ms) を含むため、このクラスの
 * Feed() は TS の受け口 (復号器の sink) から直接呼ばず、専用スレッドから
 * 呼ぶこと。書き出しは WriteFunction へ、確定した区間単位でまとめて渡す。
 * このクラス自体はスレッド安全ではない。呼び出しは 1 スレッドに限る。
 */
class Dt181ParityFixer final {
public:
	/* 戻り値は 0 または負の errno。response_len には応答 APDU (データ + SW1SW2) の長さが入る */
	using RelayFunction = std::function<int(const std::uint8_t *apdu, std::size_t apdu_len,
						std::uint8_t *response, std::size_t response_capacity,
						std::size_t &response_len)>;
	/* 戻り値は 0 または負の errno */
	using WriteFunction = std::function<int(const std::uint8_t *data, std::size_t length)>;

	/* recpixy の parity.Stats と同じ集計 */
	struct Stats final {
		bool anchored = false;		/* parity が一度でも確定したか */
		std::uint64_t flips = 0;	/* parity の切り替わり回数 */
		std::uint64_t relabeled = 0;	/* フラグを書き戻したパケット */
		std::uint64_t passed = 0;	/* そのまま出したパケット */
		std::uint64_t uncertain = 0;	/* parity 未確定のまま出した ES パケット */
		int relay_ok = 0;		/* ECM リレーの成功数 */
		int relay_ng = 0;		/* ECM リレーの失敗数 */
		std::size_t max_pending = 0;	/* 確定待ちに溜まったパケット数の最大 */
	};

	/*
	 * max_pending は、parity 未確定のまま溜める上限 (パケット数)。超えると、溜めた分を
	 * まとめて 1 回で書き出す。書き出す側のバッファより小さくすること。同じか大きいと、
	 * ECM のリレーが失敗し続けたときの書き出しがバッファへ収まらず、受信全体が失敗する。
	 * 0 は既定値 (kDefaultMaxPending)。
	 */
	static constexpr std::size_t kDefaultMaxPending = 16384;

	Dt181ParityFixer(const Dt181CardInit &init, RelayFunction relay, WriteFunction write,
			 std::size_t max_pending = 0);
	~Dt181ParityFixer();

	Dt181ParityFixer(const Dt181ParityFixer &) = delete;
	Dt181ParityFixer &operator=(const Dt181ParityFixer &) = delete;

	/*
	 * リンク復号後の TS のバイト列を入れる。188 バイト単位で処理し、
	 * 端数は次回へ持ち越す。書き出しの失敗はそのまま返す。
	 */
	int Feed(const std::uint8_t *data, std::size_t length);
	/* 残っているパケットを現在の parity (未確定なら tsc 0) で書き出す */
	int Close();
	Stats GetStats() const;

private:
	struct Impl;
	Impl *impl_;
};

} // namespace px4
