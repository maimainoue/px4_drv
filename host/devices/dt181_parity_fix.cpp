// SPDX-License-Identifier: GPL-2.0-only

#include "dt181_parity_fix.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <map>
#include <utility>
#include <vector>

#include "dt181_core.h"
#include "ts_sync.h"

namespace px4 {
namespace {

constexpr std::size_t kPacketSize = 188;
/* ECM の PID ごとに保持する鍵ペアの数 (recpixy の keepPairs と同じ) */
constexpr std::size_t kKeepPairs = 4;
/* リレーの 1 回の応答が入り切る大きさ (共通層のパケット上限、カードリンクと同じ) */
constexpr std::size_t kRelayBufferSize = DT181_CMD_PACKET_MAX;

/* ---------- MULTI2 (ARIB STD-B25) ---------- */

/*
 * recpixy の internal/multi2 の移し。試し復号に必要な範囲 (鍵スケジュールと
 * CBC 復号) だけを持つ。自動試験では、合成素材の暗号化にリポジトリ既存の
 * b25 の multi2.c を使い、移した復号と相互に照合する形にした。
 * リポジトリ既存の macos/src/tools/b25/multi2.c は、API 自体はこの用途に合う
 * (鍵ペアを 1 オブジェクトに持ち、decrypt の type 引数が tsc の値そのもの)
 * が、macOS ツール側のディレクトリに置かれたツール専用の実装で、winusb 側の
 * ツリーには対応物が無い。host/ の共有コードから参照すると機種共有の層が
 * 片方のツリーに依存するため、ここでは移す方を選んだ。
 */
struct Multi2Core {
	std::uint32_t l = 0;
	std::uint32_t r = 0;
};

std::uint32_t Rol(std::uint32_t x, unsigned int n)
{
	return static_cast<std::uint32_t>((x << n) | (x >> (32 - n)));
}

Multi2Core Pi1(Multi2Core s)
{
	return { s.l, s.r ^ s.l };
}

Multi2Core Pi2(Multi2Core s, std::uint32_t k1)
{
	const std::uint32_t t0 = s.r + k1;
	const std::uint32_t t1 = Rol(t0, 1) + t0 - 1;
	const std::uint32_t t2 = Rol(t1, 4) ^ t1;
	return { s.l ^ t2, s.r };
}

Multi2Core Pi3(Multi2Core s, std::uint32_t k2, std::uint32_t k3)
{
	const std::uint32_t t0 = s.l + k2;
	const std::uint32_t t1 = Rol(t0, 2) + t0 + 1;
	const std::uint32_t t2 = Rol(t1, 8) ^ t1;
	const std::uint32_t t3 = t2 + k3;
	const std::uint32_t t4 = Rol(t3, 1) - t3;
	const std::uint32_t t5 = Rol(t4, 16) ^ (t4 | s.l);
	return { s.l, s.r ^ t5 };
}

Multi2Core Pi4(Multi2Core s, std::uint32_t k4)
{
	const std::uint32_t t0 = s.r + k4;
	const std::uint32_t t1 = Rol(t0, 2) + t0 + 1;
	return { s.l ^ t1, s.r };
}

std::uint32_t ReadBe32(const std::uint8_t *p)
{
	return (static_cast<std::uint32_t>(p[0]) << 24) |
		(static_cast<std::uint32_t>(p[1]) << 16) |
		(static_cast<std::uint32_t>(p[2]) << 8) |
		static_cast<std::uint32_t>(p[3]);
}

void WriteBe32(std::uint8_t *p, std::uint32_t value)
{
	p[0] = static_cast<std::uint8_t>(value >> 24);
	p[1] = static_cast<std::uint8_t>(value >> 16);
	p[2] = static_cast<std::uint8_t>(value >> 8);
	p[3] = static_cast<std::uint8_t>(value);
}

class Multi2 final {
public:
	Multi2() = default;
	Multi2(const std::array<std::uint8_t, 32> &system_key,
	       const std::array<std::uint8_t, 8> &cbc_init)
	{
		for (std::size_t i = 0; i < 8; i++)
			sys_[i] = ReadBe32(system_key.data() + 4 * i);
		cbc_ = { ReadBe32(cbc_init.data()), ReadBe32(cbc_init.data() + 4) };
	}

	void SetScrambleKey(const std::array<std::uint8_t, 8> &key)
	{
		Multi2Core b = { ReadBe32(key.data()), ReadBe32(key.data() + 4) };
		b = Pi1(b);
		b = Pi2(b, sys_[0]);
		work_[0] = b.l;
		b = Pi3(b, sys_[1], sys_[2]);
		work_[1] = b.r;
		b = Pi4(b, sys_[3]);
		work_[2] = b.l;
		b = Pi1(b);
		work_[3] = b.r;
		b = Pi2(b, sys_[4]);
		work_[4] = b.l;
		b = Pi3(b, sys_[5], sys_[6]);
		work_[5] = b.r;
		b = Pi4(b, sys_[7]);
		work_[6] = b.l;
		b = Pi1(b);
		work_[7] = b.r;
	}

	/* ペイロードをその場で復号する。8 バイトごとに CBC、端数は OFB (STD-B25) */
	void Decrypt(std::uint8_t *data, std::size_t length) const
	{
		Multi2Core cbc = cbc_;
		const std::size_t blocks = length / 8;
		for (std::size_t i = 0; i < blocks; i++) {
			std::uint8_t *p = data + 8 * i;
			const Multi2Core src = { ReadBe32(p), ReadBe32(p + 4) };
			Multi2Core d = DecryptBlock(src);
			d.l ^= cbc.l;
			d.r ^= cbc.r;
			WriteBe32(p, d.l);
			WriteBe32(p + 4, d.r);
			cbc = src;
		}
		if (const std::size_t rest = length % 8) {
			const Multi2Core e = EncryptBlock(cbc);
			std::uint8_t ks[8];
			WriteBe32(ks, e.l);
			WriteBe32(ks + 4, e.r);
			std::uint8_t *tail = data + 8 * blocks;
			for (std::size_t i = 0; i < rest; i++)
				tail[i] ^= ks[i];
		}
	}

private:
	Multi2Core EncryptBlock(Multi2Core s) const
	{
		for (int i = 0; i < 4; i++) {
			s = Pi1(s);
			s = Pi2(s, work_[0]);
			s = Pi3(s, work_[1], work_[2]);
			s = Pi4(s, work_[3]);
			s = Pi1(s);
			s = Pi2(s, work_[4]);
			s = Pi3(s, work_[5], work_[6]);
			s = Pi4(s, work_[7]);
		}
		return s;
	}

	Multi2Core DecryptBlock(Multi2Core s) const
	{
		for (int i = 0; i < 4; i++) {
			s = Pi4(s, work_[7]);
			s = Pi3(s, work_[5], work_[6]);
			s = Pi2(s, work_[4]);
			s = Pi1(s);
			s = Pi4(s, work_[3]);
			s = Pi3(s, work_[1], work_[2]);
			s = Pi2(s, work_[0]);
			s = Pi1(s);
		}
		return s;
	}

	std::array<std::uint32_t, 8> sys_ = {};
	Multi2Core cbc_ = {};
	std::array<std::uint32_t, 8> work_ = {};
};

/* ---------- TS のセクション組み立て (recpixy の internal/bcas の移し) ---------- */

std::uint32_t Crc32Mpeg(const std::uint8_t *data, std::size_t length)
{
	std::uint32_t crc = 0xffffffffU;
	for (std::size_t i = 0; i < length; i++) {
		crc ^= static_cast<std::uint32_t>(data[i]) << 24;
		for (int bit = 0; bit < 8; bit++)
			crc = (crc & 0x80000000U) ? (crc << 1) ^ 0x04c11db7U : crc << 1;
	}
	return crc;
}

bool SectionOk(const std::vector<std::uint8_t> &section)
{
	return section.size() >= 4 && Crc32Mpeg(section.data(), section.size()) == 0;
}

/* 1 つの PID のセクション組み立て。組み上がったセクションを返す */
class SectionAssembler final {
public:
	std::vector<std::vector<std::uint8_t>> Feed(bool pusi, const std::uint8_t *payload,
						    std::size_t payload_len)
	{
		std::vector<std::vector<std::uint8_t>> out;
		if (pusi) {
			if (payload_len < 1)
				return out;
			const std::size_t ptr = payload[0];
			if (ptr + 1 > payload_len)
				return out;
			/*
			 * pointer_field の範囲は、直前のセクションの末尾。ここを読み捨てると、
			 * 前のパケットから続いたセクションが完結せず、ECM などが 1 つ欠ける。
			 * 続きを足して取り出してから、新しいセクションを先頭から組み直す。
			 */
			if (ptr > 0 && !buf_.empty() &&
			    buf_.size() + ptr <= kMaxBuffered) {
				buf_.insert(buf_.end(), payload + 1, payload + 1 + ptr);
				Drain(out);
			}
			payload += 1 + ptr;
			payload_len -= 1 + ptr;
			buf_.clear();
			want_ = 0;
		}
		if (!payload_len)
			return out;
		buf_.insert(buf_.end(), payload, payload + payload_len);
		if (buf_.size() > kMaxBuffered) {
			/* セクションにならないものを溜め込まないよう捨てる */
			buf_.clear();
			want_ = 0;
			return out;
		}
		Drain(out);
		return out;
	}

private:
	static constexpr std::size_t kMaxBuffered = 8192;

	/* buf_ の先頭から、完結したセクションを順に取り出す */
	void Drain(std::vector<std::vector<std::uint8_t>> &out)
	{
		for (;;) {
			if (!want_) {
				if (buf_.size() < 3)
					break;
				want_ = 3 + ((buf_[1] & 0x0f) << 8) + buf_[2];
			}
			if (buf_.size() < want_)
				break;
			std::vector<std::uint8_t> section(buf_.begin(), buf_.begin() + want_);
			buf_.erase(buf_.begin(), buf_.begin() + want_);
			want_ = 0;
			if (SectionOk(section))
				out.push_back(std::move(section));
		}
	}

	std::vector<std::uint8_t> buf_;
	std::size_t want_ = 0;	/* 集めたい長さ。0 なら見出し待ち */
};

/*
 * TS パケットの PID・PUSI・ペイロードを返す。ペイロードが無ければ
 * payload は nullptr で長さ 0。
 */
void PacketParts(const std::uint8_t *pkt, int &pid, bool &pusi,
		 const std::uint8_t *&payload, std::size_t &payload_len)
{
	pid = 0;
	pusi = false;
	payload = nullptr;
	payload_len = 0;
	if (!px4_ts_has_plain_sync(pkt[0]))
		return;
	pusi = (pkt[1] & 0x40) != 0;
	pid = ((pkt[1] & 0x1f) << 8) | pkt[2];
	const int afc = (pkt[3] >> 4) & 0x03;
	if (afc == 0 || afc == 2)
		return;
	std::size_t off = 4;
	if (afc == 3)
		off += 1 + pkt[4];
	if (off > kPacketSize)
		return;
	payload = pkt + off;
	payload_len = kPacketSize - off;
}

/* 記述子の並びから CA 記述子 (タグ 0x09) の ECM PID を全部返す */
std::vector<int> FindCaEcmPids(const std::uint8_t *descs, std::size_t length)
{
	std::vector<int> out;
	for (std::size_t off = 0; off + 2 <= length;) {
		const std::uint8_t tag = descs[off];
		const std::size_t desc_len = descs[off + 1];
		if (off + 2 + desc_len > length)
			break;
		if (tag == 0x09 && desc_len >= 4)
			out.push_back(((descs[off + 4] & 0x1f) << 8) | descs[off + 5]);
		off += 2 + desc_len;
	}
	return out;
}

/* PAT セクションから PMT の PID の一覧を返す */
std::vector<int> ParsePat(const std::vector<std::uint8_t> &section)
{
	std::vector<int> pids;
	if (section.size() < 12 || section[0] != 0x00)
		return pids;
	const std::size_t end = section.size() - 4;	/* CRC を除く */
	for (std::size_t off = 8; off + 4 <= end; off += 4) {
		const int program = (section[off] << 8) | section[off + 1];
		if (!program)
			continue;	/* NIT */
		pids.push_back(((section[off + 2] & 0x1f) << 8) | section[off + 3]);
	}
	return pids;
}

struct EsInfo {
	int pid = 0;
	int stream_type = 0;
};

/* PMT セクションから ECM の PID と ES の一覧を返す */
void ParsePmtFull(const std::vector<std::uint8_t> &section,
		  std::vector<int> &ecm_pids, std::vector<EsInfo> &es)
{
	if (section.size() < 12 || section[0] != 0x02)
		return;
	const std::size_t end = section.size() - 4;	/* CRC を除く */
	const std::size_t program_info_len = ((section[10] & 0x0f) << 8) | section[11];
	std::size_t off = 12;
	if (off + program_info_len > end)
		return;
	ecm_pids = FindCaEcmPids(section.data() + off, program_info_len);
	off += program_info_len;
	while (off + 5 <= end) {
		const int stream_type = section[off];
		const int pid = ((section[off + 1] & 0x1f) << 8) | section[off + 2];
		const std::size_t es_info_len = ((section[off + 3] & 0x0f) << 8) | section[off + 4];
		if (off + 5 + es_info_len > end)
			break;
		const std::vector<int> extra =
			FindCaEcmPids(section.data() + off + 5, es_info_len);
		ecm_pids.insert(ecm_pids.end(), extra.begin(), extra.end());
		es.push_back({ pid, stream_type });
		off += 5 + es_info_len;
	}
}

/* PMT 1 つぶんの情報 (その番組の ECM の PID と ES の一覧) */
struct Program {
	std::vector<int> ecm_pids;
	std::map<int, int> es;	/* ES の PID → stream_type */
};

/*
 * TS を継続的に追い、PMT から ECM の PID と ES の一覧を学び、ECM セクションが
 * 組み上がるたび (内容が変わったときだけ) 知らせる (recpixy の ECMTracker)。
 */
class EcmTracker final {
public:
	/* 新しい ECM セクションが組み上がったときに呼ばれる。第 1 引数はその ECM の PID */
	std::function<void(int ecm_pid, const std::vector<std::uint8_t> &section)> on_ecm;

	const std::map<int, Program> &Programs() const { return programs_; }
	/* PMT を取り込むたびに増える。ES の増減を下流へ伝えるために使う */
	std::uint64_t PmtGeneration() const { return pmt_generation_; }

	void FeedPacket(const std::uint8_t *pkt)
	{
		int pid = 0;
		bool pusi = false;
		const std::uint8_t *payload = nullptr;
		std::size_t payload_len = 0;
		PacketParts(pkt, pid, pusi, payload, payload_len);
		if (!payload)
			return;
		if (pid == 0) {
			for (const auto &section : pat_.Feed(pusi, payload, payload_len))
				for (const int pmt_pid : ParsePat(section))
					pmts_.try_emplace(pmt_pid);
			return;
		}
		const auto pmt = pmts_.find(pid);
		if (pmt != pmts_.end()) {
			for (const auto &section : pmt->second.Feed(pusi, payload, payload_len)) {
				std::vector<int> ecm_pids;
				std::vector<EsInfo> es_list;
				ParsePmtFull(section, ecm_pids, es_list);
				Program &prog = programs_[pid];
				prog.ecm_pids = ecm_pids;
				for (const int ecm_pid : ecm_pids)
					ecms_.try_emplace(ecm_pid);
				for (const auto &e : es_list)
					prog.es[e.pid] = e.stream_type;
				pmt_generation_++;
			}
			return;
		}
		const auto ecm = ecms_.find(pid);
		if (ecm == ecms_.end())
			return;
		for (const auto &section : ecm->second.Feed(pusi, payload, payload_len)) {
			if (section[0] != 0x82 && section[0] != 0x83)
				continue;
			const auto prev = last_ecm_.find(pid);
			if (prev != last_ecm_.end() && prev->second == section)
				continue;	/* 同じ ECM の繰り返し */
			last_ecm_[pid] = section;
			if (on_ecm)
				on_ecm(pid, section);
		}
	}

private:
	SectionAssembler pat_;
	std::map<int, SectionAssembler> pmts_;
	std::map<int, SectionAssembler> ecms_;
	std::map<int, std::vector<std::uint8_t>> last_ecm_;
	std::map<int, Program> programs_;
	std::uint64_t pmt_generation_ = 0;
};

/* ---------- ECM の APDU と応答 (recpixy の internal/bcas の移し) ---------- */

/*
 * ECM セクションの中身。先頭 8 バイトの後ろから、末尾の CRC32 の手前まで。
 * 中身が取れないときは false。
 */
bool EcmContent(const std::vector<std::uint8_t> &section,
		const std::uint8_t *&content, std::size_t &content_len)
{
	if (section.size() < 12)
		return false;
	content = section.data() + 8;
	content_len = section.size() - 12;
	return true;
}

/* ECM セクションからカードへ送る APDU を組む: 90 34 00 00 Lc <中身> 00 */
bool BuildEcmApdu(const std::vector<std::uint8_t> &section, std::vector<std::uint8_t> &apdu)
{
	if (section.empty() || (section[0] != 0x82 && section[0] != 0x83))
		return false;
	const std::uint8_t *content = nullptr;
	std::size_t content_len = 0;
	if (!EcmContent(section, content, content_len) || !content_len || content_len > 255)
		return false;
	apdu = { 0x90, 0x34, 0x00, 0x00, static_cast<std::uint8_t>(content_len) };
	apdu.insert(apdu.end(), content, content + content_len);
	apdu.push_back(0x00);
	return true;
}

struct EcmAnswer {
	std::uint16_t code = 0;	/* 返り値 (応答 [4:6]、BE) */
	std::array<std::uint8_t, 8> odd = {};
	std::array<std::uint8_t, 8> even = {};
	bool has_keys = false;	/* 鍵 16 バイト (odd 8 + even 8) が返ってきたか */
};

/*
 * ECM の応答を読む。返り値だけ読めれば鍵が無くてもエラーにはしない
 * (has_keys で区別する)。recpixy の ParseECMResponse と同じく、返り値の
 * 値そのものはここでは判定しない。
 */
bool ParseEcmResponse(const std::uint8_t *resp, std::size_t resp_len, EcmAnswer &ans)
{
	if (resp_len < 6)
		return false;
	ans.code = static_cast<std::uint16_t>((resp[4] << 8) | resp[5]);
	if (resp_len >= 22) {
		std::memcpy(ans.odd.data(), resp + 6, 8);
		std::memcpy(ans.even.data(), resp + 14, 8);
		ans.has_keys = true;
	}
	return true;
}

/* stream_type が映像・音声かどうか (recpixy の isAV と同じ集合) */
bool IsAv(int stream_type)
{
	switch (stream_type) {
	case 0x01: case 0x02: case 0x10: case 0x1b: case 0x24: case 0x42:
	case 0x03: case 0x04: case 0x0f: case 0x11: case 0x1c:
		return true;
	}
	return false;
}

} // namespace

/* ---------- 補正器本体 ---------- */

struct Dt181ParityFixer::Impl final {
	struct KeyPair {
		Multi2 odd;
		Multi2 even;
		std::array<std::uint8_t, 8> odd_raw = {};
		std::array<std::uint8_t, 8> even_raw = {};
	};

	Dt181CardInit init;
	RelayFunction relay;
	WriteFunction write;
	EcmTracker tracker;
	std::map<int, std::vector<KeyPair>> pairs;	/* ECM の PID → 鍵ペア (古い順) */
	std::vector<std::vector<std::uint8_t>> pending;	/* 確定待ちのパケット (188 バイトずつ) */
	std::vector<std::uint8_t> leftover;		/* パケットに満たない端数 */
	int active_ecm_pid = -1;	/* 対象番組の ECM の PID。-1 は未定 */
	std::map<int, bool> scrambled;
	std::uint64_t seen_pmt_generation_ = 0;	/* 反映済みの PMT の世代 */
	bool anchored = false;
	int cur_pair = -1;	/* pairs[active_ecm_pid] の添字 */
	int cur_parity = 0;	/* 2=even、3=odd */
	Stats stats;
	/*
	 * parity 未確定のまま溜めるパケットの上限。これを超えたら、溜めた分を未確定のまま
	 * 1 回で書き出す (メモリと遅延の歯止め)。既定は recpixy の maxPending と同じ 16384。
	 */
	std::size_t max_pending;

	Impl(const Dt181CardInit &card_init, RelayFunction relay_fn, WriteFunction write_fn,
	     std::size_t max_pending_packets)
		: init(card_init), relay(std::move(relay_fn)), write(std::move(write_fn)),
		  max_pending(max_pending_packets ? max_pending_packets : kDefaultMaxPending)
	{
		tracker.on_ecm = [this](int ecm_pid, const std::vector<std::uint8_t> &section) {
			OnEcm(ecm_pid, section);
		};
	}

	/* 新しい ECM をカードへリレーし、鍵ペアを覚える */
	void OnEcm(int ecm_pid, const std::vector<std::uint8_t> &section)
	{
		std::vector<std::uint8_t> apdu;
		if (!BuildEcmApdu(section, apdu)) {
			stats.relay_ng++;
			return;
		}
		std::vector<std::uint8_t> response(kRelayBufferSize);
		std::size_t response_len = 0;
		const int ret = relay ? relay(apdu.data(), apdu.size(), response.data(),
					      response.size(), response_len) : -ENOSYS;
		if (ret) {
			stats.relay_ng++;
			return;
		}
		EcmAnswer ans;
		if (!ParseEcmResponse(response.data(), response_len, ans) || !ans.has_keys) {
			stats.relay_ng++;
			return;
		}
		stats.relay_ok++;
		std::vector<KeyPair> &list = pairs[ecm_pid];
		if (!list.empty() && list.back().odd_raw == ans.odd &&
		    list.back().even_raw == ans.even)
			return;	/* 直前と同じ鍵ペア (ECM が変わっても鍵が同じことがある) */
		KeyPair pair;
		pair.odd = Multi2(init.system_key, init.cbc_init);
		pair.odd.SetScrambleKey(ans.odd);
		pair.even = Multi2(init.system_key, init.cbc_init);
		pair.even.SetScrambleKey(ans.even);
		pair.odd_raw = ans.odd;
		pair.even_raw = ans.even;
		list.push_back(std::move(pair));
		if (list.size() > kKeepPairs) {
			list.erase(list.begin(), list.begin() + (list.size() - kKeepPairs));
			if (active_ecm_pid == ecm_pid && cur_pair > 0)
				cur_pair--;
		}
	}

	/*
	 * PMT の更新で対象番組の ES が増減したら、出力対象の集合へ反映する。
	 * scrambled は anchor と parity の切り替わりでしか作り直しておらず、
	 * 放送中の PMT 変更 (ES の追加など) が出力へ届かなかった。
	 */
	void RefreshScrambled()
	{
		if (!anchored || active_ecm_pid < 0)
			return;
		for (const auto &entry : tracker.Programs()) {
			const Program &prog = entry.second;
			if (!prog.ecm_pids.empty() && prog.ecm_pids[0] == active_ecm_pid) {
				scrambled = EsSet(prog);
				return;
			}
		}
	}

	int FeedPacket(const std::uint8_t *pkt)
	{
		/* 追跡 (PAT/PMT/ECM) と試し復号のためにコピーを取る */
		std::vector<std::uint8_t> cp(pkt, pkt + kPacketSize);
		tracker.FeedPacket(cp.data());
		if (tracker.PmtGeneration() != seen_pmt_generation_) {
			seen_pmt_generation_ = tracker.PmtGeneration();
			RefreshScrambled();
		}
		int pid = 0;
		bool pusi = false;
		const std::uint8_t *payload = nullptr;
		std::size_t payload_len = 0;
		PacketParts(cp.data(), pid, pusi, payload, payload_len);
		if (payload && pusi) {
			const int ret = TrySegment(cp, pid, payload, payload_len);
			if (ret)
				return ret;
		} else {
			pending.push_back(std::move(cp));
		}
		return MaybeCapFlush();
	}

	/*
	 * AV の unit start で parity を確定し、必要なら手前に溜めたパケットを
	 * 前の区間の parity で書き出す。cp は pending に積まず、確定処理の後に
	 * 新しい区間の先頭として積む。
	 */
	int TrySegment(std::vector<std::uint8_t> &cp, int pid,
		       const std::uint8_t *payload, std::size_t payload_len)
	{
		const Program *prog = ProgramOf(pid);
		if (!prog) {
			pending.push_back(std::move(cp));
			return 0;
		}
		const auto es = prog->es.find(pid);
		if (es == prog->es.end() || !IsAv(es->second) || prog->ecm_pids.empty()) {
			pending.push_back(std::move(cp));
			return 0;
		}
		const int ecm_pid = prog->ecm_pids[0];
		if (anchored && ecm_pid != active_ecm_pid) {
			/* 対象番組が決まった後は他の番組で判定しない */
			pending.push_back(std::move(cp));
			return 0;
		}
		int pair_idx = 0;
		int parity = 0;
		if (!Trial(ecm_pid, payload, payload_len, pair_idx, parity)) {
			pending.push_back(std::move(cp));
			return 0;
		}
		int ret = 0;
		if (!anchored) {
			/*
			 * 最初の確定。ここまでの分も同じ区間とみなして同じ parity で出す。
			 * scrambled を先に設定しないと、flush で誰にもフラグが付かない。
			 */
			active_ecm_pid = ecm_pid;
			scrambled = EsSet(*prog);
			anchored = true;
			cur_pair = pair_idx;
			cur_parity = parity;
			ret = Flush(parity);
		} else if (parity != cur_parity || pair_idx != cur_pair ||
			   ecm_pid != active_ecm_pid) {
			if (parity != cur_parity)
				stats.flips++;
			ret = Flush(cur_parity);
			if (!ret) {
				active_ecm_pid = ecm_pid;
				scrambled = EsSet(*prog);
				cur_pair = pair_idx;
				cur_parity = parity;
			}
		} else {
			ret = Flush(cur_parity);
		}
		if (ret)
			return ret;
		pending.push_back(std::move(cp));
		return 0;
	}

	/*
	 * payload のコピーを候補鍵で試し復号し、PES 先頭が復元できる
	 * (鍵ペアの添字, parity) を返す。parity は 2=even、3=odd。
	 */
	bool Trial(int ecm_pid, const std::uint8_t *payload, std::size_t payload_len,
		   int &pair_idx, int &parity)
	{
		const auto found = pairs.find(ecm_pid);
		if (found == pairs.end() || found->second.empty())
			return false;
		const std::vector<KeyPair> &list = found->second;
		/* 候補の順: 現在の区間の鍵・parity → 新しい鍵ペアから順に両 parity */
		std::vector<std::pair<int, int>> cands;
		const auto add = [&cands](int pair, int par) {
			const std::pair<int, int> cand(pair, par);
			if (std::find(cands.begin(), cands.end(), cand) == cands.end())
				cands.push_back(cand);
		};
		if (anchored && active_ecm_pid == ecm_pid && cur_pair >= 0 &&
		    cur_pair < static_cast<int>(list.size()))
			add(cur_pair, cur_parity);
		for (int i = static_cast<int>(list.size()) - 1; i >= 0; i--) {
			add(i, 3);
			add(i, 2);
		}
		std::vector<std::uint8_t> buf;
		for (const auto &cand : cands) {
			const KeyPair &kp = list[cand.first];
			buf.assign(payload, payload + payload_len);
			/* Decrypt は CBC の状態を呼び出しごとに初期値から始めるため、保持した鍵をそのまま使える */
			const Multi2 &m = (cand.second == 3) ? kp.odd : kp.even;
			m.Decrypt(buf.data(), buf.size());
			if (buf.size() >= 3 && buf[0] == 0 && buf[1] == 0 && buf[2] == 1) {
				pair_idx = cand.first;
				parity = cand.second;
				return true;
			}
		}
		return false;
	}

	/* pending を parity (2/3、0 なら付けない) で書き出す */
	int Flush(int parity)
	{
		if (pending.empty())
			return 0;
		std::vector<std::uint8_t> out;
		out.reserve(pending.size() * kPacketSize);
		for (auto &pkt : pending) {
			int pid = 0;
			bool pusi = false;
			const std::uint8_t *payload = nullptr;
			std::size_t payload_len = 0;
			PacketParts(pkt.data(), pid, pusi, payload, payload_len);
			if (parity != 0 && payload && scrambled.count(pid)) {
				pkt[3] = static_cast<std::uint8_t>((pkt[3] & 0x3f) | (parity << 6));
				stats.relabeled++;
			} else {
				stats.passed++;
				if (parity == 0 && payload && ProgramOf(pid))
					/* ES のパケットなのに parity 未確定のまま出した */
					stats.uncertain++;
			}
			out.insert(out.end(), pkt.begin(), pkt.end());
		}
		pending.clear();
		return write ? write(out.data(), out.size()) : -ENOSYS;
	}

	int MaybeCapFlush()
	{
		if (pending.size() > stats.max_pending)
			stats.max_pending = pending.size();
		if (pending.size() <= max_pending)
			return 0;
		/*
		 * 上限での書き出しは、ECM のリレーが失敗するなどで区間の終わりを
		 * 確認できないまま溜まった分に当たる。この間に parity が切り替わって
		 * いても検出できないため、確定済みの cur_parity を推測で付けず、
		 * フラグ 0 のまま出す (uncertain に数える)。
		 */
		return Flush(0);
	}

	/* ES の PID から、それを含む番組を返す */
	const Program *ProgramOf(int es_pid) const
	{
		for (const auto &entry : tracker.Programs())
			if (entry.second.es.count(es_pid))
				return &entry.second;
		return nullptr;
	}

	static std::map<int, bool> EsSet(const Program &prog)
	{
		std::map<int, bool> out;
		for (const auto &e : prog.es)
			out[e.first] = true;
		return out;
	}
};

Dt181ParityFixer::Dt181ParityFixer(const Dt181CardInit &init, RelayFunction relay,
				   WriteFunction write, std::size_t max_pending)
	: impl_(new Impl(init, std::move(relay), std::move(write), max_pending))
{
}

Dt181ParityFixer::~Dt181ParityFixer()
{
	delete impl_;
}

int Dt181ParityFixer::Feed(const std::uint8_t *data, std::size_t length)
{
	if (length && !data)
		return -EINVAL;
	impl_->leftover.insert(impl_->leftover.end(), data, data + length);
	std::size_t off = 0;
	while (impl_->leftover.size() - off >= kPacketSize) {
		const int ret = impl_->FeedPacket(impl_->leftover.data() + off);
		if (ret) {
			impl_->leftover.erase(impl_->leftover.begin(),
					      impl_->leftover.begin() + off);
			return ret;
		}
		off += kPacketSize;
	}
	impl_->leftover.erase(impl_->leftover.begin(), impl_->leftover.begin() + off);
	return 0;
}

int Dt181ParityFixer::Close()
{
	return impl_->Flush(impl_->anchored ? impl_->cur_parity : 0);
}

Dt181ParityFixer::Stats Dt181ParityFixer::GetStats() const
{
	Stats stats = impl_->stats;
	stats.anchored = impl_->anchored;
	return stats;
}

int Dt181ParseCardInit(const std::uint8_t *response, std::size_t response_len,
		       Dt181CardInit &init)
{
	if (!response || response_len < 57)
		return -EPROTO;
	const std::uint16_t code =
		static_cast<std::uint16_t>((response[4] << 8) | response[5]);
	if (code != 0x2100)
		return -EPROTO;
	init.ca_system_id =
		static_cast<std::uint16_t>((response[6] << 8) | response[7]);
	std::memcpy(init.system_key.data(), response + 16, 32);
	std::memcpy(init.cbc_init.data(), response + 48, 8);
	return 0;
}

} // namespace px4
