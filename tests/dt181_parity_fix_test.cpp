// SPDX-License-Identifier: GPL-2.0-only
/*
 * DT181 の raw_fix 用 parity 補正器 (Dt181ParityFixer) の合成素材試験。
 * recpixy の internal/parity/fixer_test.go の合成 TS (PAT/PMT/ECM + 鍵で
 * 暗号化した映像・音声) を移し、parity の確定・切り替わり・フラグの書き戻し、
 * ECM が届く前の区間と保持上限の扱い、リレー失敗時の扱いを確かめる。
 * 合成素材の暗号化にはリポジトリ既存の b25 の multi2.c を使い、補正器へ
 * 移した MULTI2 の復号と相互に照合する (どちらか一方の誤りは、試し復号で
 * PES 先頭が復元できない形で現れる)。
 */
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "dt181_parity_fix.hpp"

extern "C" {
#include "multi2.h"
}

namespace {

int failures = 0;

#define CHECK(cond) do { \
		if (!(cond)) { \
			std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
			failures++; \
		} \
	} while (0)

constexpr int kPmtPid = 0x0101;
constexpr int kEcmPid = 0x0901;
constexpr int kVideoPid = 0x0100;
constexpr int kAudioPid = 0x0110;

/* recpixy の fixer_test.go と同じ鍵素材 */
const std::array<std::uint8_t, 32> kSysKey = {
	0x36, 0x31, 0x04, 0x66, 0x4b, 0x17, 0xea, 0x5c, 0x32, 0xdf, 0x9c, 0xf5,
	0xc4, 0xc3, 0x6c, 0x1b, 0xec, 0x99, 0x39, 0x21, 0x68, 0x9d, 0x4b, 0xb7,
	0xb7, 0x4e, 0x40, 0x84, 0x0d, 0x2e, 0x7d, 0x98,
};
const std::array<std::uint8_t, 8> kCbcInit = {
	0xfe, 0x27, 0x19, 0x99, 0x19, 0x69, 0x09, 0x11,
};
const std::array<std::uint8_t, 8> kOddA = {
	0x6b, 0xf6, 0xfa, 0x63, 0x39, 0xcc, 0xa3, 0xea,
};
const std::array<std::uint8_t, 8> kEvenA = {
	0x46, 0xb8, 0x1e, 0xe5, 0xe5, 0x75, 0x90, 0xe1,
};
const std::array<std::uint8_t, 8> kOddB = {
	0x0b, 0x82, 0xf6, 0xb3, 0xcb, 0xd4, 0x6b, 0xfb,
};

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

std::vector<std::uint8_t> Section(std::uint8_t table_id,
				  const std::vector<std::uint8_t> &body)
{
	const std::size_t sec_len = body.size() + 4;	/* CRC ぶん */
	std::vector<std::uint8_t> out = {
		table_id,
		static_cast<std::uint8_t>(0xb0 | ((sec_len >> 8) & 0x0f)),
		static_cast<std::uint8_t>(sec_len),
	};
	out.insert(out.end(), body.begin(), body.end());
	const std::uint32_t crc = Crc32Mpeg(out.data(), out.size());
	out.push_back(static_cast<std::uint8_t>(crc >> 24));
	out.push_back(static_cast<std::uint8_t>(crc >> 16));
	out.push_back(static_cast<std::uint8_t>(crc >> 8));
	out.push_back(static_cast<std::uint8_t>(crc));
	return out;
}

std::vector<std::uint8_t> PatSection()
{
	std::vector<std::uint8_t> body = { 0x00, 0x01, 0xc1, 0x00, 0x00 };
	body.push_back(0x00);
	body.push_back(0x01);
	body.push_back(static_cast<std::uint8_t>(0xe0 | ((kPmtPid >> 8) & 0x1f)));
	body.push_back(static_cast<std::uint8_t>(kPmtPid & 0xff));
	return Section(0x00, body);
}

std::vector<std::uint8_t> PmtSection()
{
	std::vector<std::uint8_t> body = { 0x00, 0x01, 0xc1, 0x00, 0x00 };
	body.push_back(static_cast<std::uint8_t>(0xe0 | ((kVideoPid >> 8) & 0x1f)));
	body.push_back(static_cast<std::uint8_t>(kVideoPid & 0xff));	/* PCR PID */
	const std::vector<std::uint8_t> ca_desc = {
		0x09, 0x04, 0x00, 0x05,
		static_cast<std::uint8_t>(0xe0 | ((kEcmPid >> 8) & 0x1f)),
		static_cast<std::uint8_t>(kEcmPid & 0xff),
	};
	body.push_back(static_cast<std::uint8_t>(ca_desc.size() >> 8));
	body.push_back(static_cast<std::uint8_t>(ca_desc.size()));
	body.insert(body.end(), ca_desc.begin(), ca_desc.end());
	/* 映像 ES */
	body.push_back(0x1b);
	body.push_back(static_cast<std::uint8_t>(0xe0 | ((kVideoPid >> 8) & 0x1f)));
	body.push_back(static_cast<std::uint8_t>(kVideoPid & 0xff));
	body.push_back(0x00);
	body.push_back(0x00);
	/* 音声 ES */
	body.push_back(0x0f);
	body.push_back(static_cast<std::uint8_t>(0xe0 | ((kAudioPid >> 8) & 0x1f)));
	body.push_back(static_cast<std::uint8_t>(kAudioPid & 0xff));
	body.push_back(0x00);
	body.push_back(0x00);
	return Section(0x02, body);
}

/* 中身 ([8:len-4] の部分) が content になる ECM セクション */
std::vector<std::uint8_t> EcmSection(const std::vector<std::uint8_t> &content)
{
	std::vector<std::uint8_t> body = { 0x00, 0x05, 0x00, 0x00, 0x00 };
	body.insert(body.end(), content.begin(), content.end());
	return Section(0x82, body);
}

std::map<int, int> cc_counter;

std::vector<std::uint8_t> Packet(int pid, bool pusi,
				 const std::vector<std::uint8_t> &payload)
{
	std::vector<std::uint8_t> pkt(188, 0xff);
	pkt[0] = 0x47;
	pkt[1] = static_cast<std::uint8_t>((pusi ? 0x40 : 0) | ((pid >> 8) & 0x1f));
	pkt[2] = static_cast<std::uint8_t>(pid & 0xff);
	const int cc = cc_counter[pid]++;
	pkt[3] = static_cast<std::uint8_t>(0x10 | (cc & 0x0f));
	if (!payload.empty())
		std::memcpy(pkt.data() + 4, payload.data(),
			    (std::min)(payload.size(), static_cast<std::size_t>(184)));
	return pkt;
}

/* セクションを 1 パケット (PUSI、ポインタ 0) に載せる */
std::vector<std::uint8_t> SectionPacket(int pid, const std::vector<std::uint8_t> &sec)
{
	std::vector<std::uint8_t> payload = { 0x00 };
	payload.insert(payload.end(), sec.begin(), sec.end());
	return Packet(pid, true, payload);
}

/* b25 の multi2 で暗号化する。type は tsc の値 (2=even、3=odd) をそのまま使う */
void Multi2Crypt(bool encrypt, int tsc, std::uint8_t *buf, std::size_t length,
		 const std::array<std::uint8_t, 8> &odd,
		 const std::array<std::uint8_t, 8> &even)
{
	MULTI2 *m2 = create_multi2();
	CHECK(m2 != nullptr);
	if (!m2)
		return;
	std::array<std::uint8_t, 32> sys = kSysKey;
	std::array<std::uint8_t, 8> cbc = kCbcInit;
	m2->set_system_key(m2, sys.data());
	m2->set_init_cbc(m2, cbc.data());
	std::uint8_t pair[16];
	std::memcpy(pair, odd.data(), 8);
	std::memcpy(pair + 8, even.data(), 8);
	m2->set_scramble_key(m2, pair);
	if (encrypt)
		CHECK(m2->encrypt(m2, tsc, buf, static_cast<std::int32_t>(length)) == 0);
	else
		CHECK(m2->decrypt(m2, tsc, buf, static_cast<std::int32_t>(length)) == 0);
	m2->release(m2);
}

/* payload を鍵 (tsc で偶奇を選ぶ) で暗号化した ES パケットを作る */
std::vector<std::uint8_t> ScrambledPacket(int pid, bool pusi,
					  const std::vector<std::uint8_t> &plain,
					  int tsc,
					  const std::array<std::uint8_t, 8> &odd,
					  const std::array<std::uint8_t, 8> &even)
{
	std::vector<std::uint8_t> buf = plain;
	Multi2Crypt(true, tsc, buf.data(), buf.size(), odd, even);
	return Packet(pid, pusi, buf);
}

std::vector<std::uint8_t> PesPayload(std::uint8_t sid, int seed)
{
	std::vector<std::uint8_t> p(184);
	p[0] = 0x00;
	p[1] = 0x00;
	p[2] = 0x01;
	p[3] = sid;
	for (std::size_t i = 4; i < p.size(); i++)
		p[i] = static_cast<std::uint8_t>(seed + i * 7);
	return p;
}

/* ECM の中身 → 鍵ペアで応える模擬リレー (recpixy の試験のリレーと同じ形) */
struct FakeRelay {
	std::map<std::string, std::pair<std::array<std::uint8_t, 8>,
					std::array<std::uint8_t, 8>>> keys;
	int error = 0;
	int calls = 0;

	int Relay(const std::uint8_t *apdu, std::size_t apdu_len,
		  std::uint8_t *response, std::size_t response_capacity,
		  std::size_t &response_len)
	{
		calls++;
		if (error)
			return error;
		if (apdu_len < 6 || apdu[0] != 0x90 || apdu[1] != 0x34)
			return -EPROTO;
		const std::string content(reinterpret_cast<const char *>(apdu + 5),
					  apdu_len - 6);
		const auto found = keys.find(content);
		if (found == keys.end())
			return -EIO;
		if (response_capacity < 25)
			return -ENOSPC;
		std::memset(response, 0, 25);
		response[4] = 0x08;
		response[5] = 0x00;
		std::memcpy(response + 6, found->second.first.data(), 8);
		std::memcpy(response + 14, found->second.second.data(), 8);
		response[23] = 0x90;
		response[24] = 0x00;
		response_len = 25;
		return 0;
	}
};

px4::Dt181ParityFixer MakeFixer(FakeRelay &fake, std::vector<std::uint8_t> &out)
{
	px4::Dt181CardInit init;
	init.system_key = kSysKey;
	init.cbc_init = kCbcInit;
	return px4::Dt181ParityFixer(init,
		[&fake](const std::uint8_t *apdu, std::size_t apdu_len,
			std::uint8_t *response, std::size_t capacity,
			std::size_t &response_len) {
			return fake.Relay(apdu, apdu_len, response, capacity, response_len);
		},
		[&out](const std::uint8_t *data, std::size_t length) {
			out.insert(out.end(), data, data + length);
			return 0;
		});
}

int TscOf(const std::vector<std::uint8_t> &out, std::size_t index)
{
	return out[index * 188 + 3] >> 6;
}

/*
 * recpixy の TestFixerRestoresParity の移し。鍵のチェーンは実放送と同じ形
 * (ECM1 は odd だけ差し替える)。確定、2 回の切り替わり、書き戻しを通しで確かめる。
 */
void TestFixerRestoresParity()
{
	cc_counter.clear();
	const std::vector<std::uint8_t> ecm0_content = {
		'E', 'C', 'M', '-', 'C', 'O', 'N', 'T', 'E', 'N', 'T', '-',
		'0', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0', 'A',
	};
	const std::vector<std::uint8_t> ecm1_content = {
		'E', 'C', 'M', '-', 'C', 'O', 'N', 'T', 'E', 'N', 'T', '-',
		'0', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0', 'B',
	};
	const std::vector<std::uint8_t> ecm0 = EcmSection(ecm0_content);
	const std::vector<std::uint8_t> ecm1 = EcmSection(ecm1_content);

	FakeRelay fake;
	fake.keys[std::string(ecm0_content.begin(), ecm0_content.end())] = { kOddA, kEvenA };
	fake.keys[std::string(ecm1_content.begin(), ecm1_content.end())] = { kOddB, kEvenA };

	std::vector<std::uint8_t> out;
	auto fixer = MakeFixer(fake, out);

	std::vector<std::vector<std::uint8_t>> in;
	std::map<int, int> want;	/* ES パケットの期待 tsc。それ以外は 0 */
	std::map<int, std::vector<std::uint8_t>> plains;
	const auto add = [&](const std::vector<std::uint8_t> &pkt, int tsc) {
		if (tsc >= 0)
			want[static_cast<int>(in.size())] = tsc;
		in.push_back(pkt);
	};
	const auto unit = [&](int pid, std::uint8_t sid, int tsc,
			      const std::array<std::uint8_t, 8> &odd,
			      const std::array<std::uint8_t, 8> &even, int seed) {
		const std::vector<std::uint8_t> p1 = PesPayload(sid, seed);
		plains[static_cast<int>(in.size())] = p1;
		add(ScrambledPacket(pid, true, p1, tsc, odd, even), tsc);
		const std::vector<std::uint8_t> p2 = PesPayload(0x00, seed + 1);
		plains[static_cast<int>(in.size())] = p2;
		add(ScrambledPacket(pid, false, p2, tsc, odd, even), tsc);
	};

	add(SectionPacket(0, PatSection()), -1);
	add(SectionPacket(kPmtPid, PmtSection()), -1);
	/*
	 * ECM が届く前に来た unit も、アンカー確定後に同じ parity で
	 * 出なければならない (実機で踏んだ初期バッファの取りこぼし対策)。
	 */
	unit(kVideoPid, 0xe0, 3, kOddA, kEvenA, 90);
	unit(kVideoPid, 0xe0, 3, kOddA, kEvenA, 91);
	add(SectionPacket(kEcmPid, ecm0), -1);
	/* 期間 1: pair0 の odd */
	for (int i = 0; i < 3; i++)
		unit(kVideoPid, 0xe0, 3, kOddA, kEvenA, i);
	unit(kAudioPid, 0xc0, 3, kOddA, kEvenA, 40);
	add(Packet(0x1fff, false, {}), -1);
	add(SectionPacket(kEcmPid, ecm1), -1);
	/* 期間 2: pair0 の even */
	for (int i = 0; i < 3; i++)
		unit(kVideoPid, 0xe0, 2, kOddA, kEvenA, 10 + i);
	/* 期間 3: pair1 の odd */
	for (int i = 0; i < 3; i++)
		unit(kVideoPid, 0xe0, 3, kOddB, kEvenA, 20 + i);

	for (const auto &pkt : in)
		CHECK(fixer.Feed(pkt.data(), pkt.size()) == 0);
	CHECK(fixer.Close() == 0);

	CHECK(out.size() == in.size() * 188);
	if (out.size() != in.size() * 188)
		return;
	for (std::size_t i = 0; i < in.size(); i++) {
		CHECK(out[i * 188] == 0x47);
		const auto w = want.find(static_cast<int>(i));
		const int want_tsc = (w == want.end()) ? 0 : w->second;
		CHECK(TscOf(out, i) == want_tsc);
	}
	const px4::Dt181ParityFixer::Stats st = fixer.GetStats();
	CHECK(st.anchored);
	CHECK(st.flips == 2);
	CHECK(st.relay_ok == 2);
	CHECK(st.relay_ng == 0);
	CHECK(st.uncertain == 0);
	CHECK(st.relabeled == want.size());

	/*
	 * 仕上げ: フラグが指す parity の鍵で復号すると、平文に戻ること。
	 * odd は期間で A→B に変わるので、tsc=3 では両方を試し、
	 * 平文と一致する方があることを見る (=フラグの parity が正しい)。
	 */
	for (const auto &[index, plain] : plains) {
		const std::uint8_t *p = out.data() + index * 188;
		const int tsc = p[3] >> 6;
		std::vector<std::array<std::uint8_t, 8>> cands;
		if (tsc == 3) {
			cands = { kOddA, kOddB };
		} else {
			cands = { kEvenA };
		}
		bool matched = false;
		for (const auto &key : cands) {
			std::vector<std::uint8_t> buf(p + 4, p + 188);
			/* 候補の鍵を odd 側に置いて type=3 で復号する (鍵そのものの照合) */
			Multi2Crypt(false, 3, buf.data(), buf.size(), key, key);
			if (buf == plain) {
				matched = true;
				break;
			}
		}
		CHECK(matched);
	}
}

/* ECM が一度も届かない区間は、推測で付けず tsc 0 のまま出て未確定に数える */
void TestUnitsBeforeFirstEcmStayUncertain()
{
	cc_counter.clear();
	FakeRelay fake;
	std::vector<std::uint8_t> out;
	auto fixer = MakeFixer(fake, out);

	std::vector<std::vector<std::uint8_t>> in;
	in.push_back(SectionPacket(0, PatSection()));
	in.push_back(SectionPacket(kPmtPid, PmtSection()));
	for (int i = 0; i < 2; i++) {
		in.push_back(ScrambledPacket(kVideoPid, true, PesPayload(0xe0, i),
					     3, kOddA, kEvenA));
		in.push_back(ScrambledPacket(kVideoPid, false, PesPayload(0x00, i + 50),
					     3, kOddA, kEvenA));
	}
	for (const auto &pkt : in)
		CHECK(fixer.Feed(pkt.data(), pkt.size()) == 0);
	CHECK(fixer.Close() == 0);
	CHECK(out.size() == in.size() * 188);
	for (std::size_t i = 0; i < in.size(); i++)
		CHECK(TscOf(out, i) == 0);
	const px4::Dt181ParityFixer::Stats st = fixer.GetStats();
	CHECK(!st.anchored);
	CHECK(st.relay_ok == 0 && st.relay_ng == 0);
	CHECK(st.relabeled == 0);
	CHECK(st.uncertain == 4);	/* ES パケット 4 つが未確定のまま出た */
}

/* 保持上限 (unit 間隔の歯止め) を超えたら、未確定のまま書き出す */
void TestHoldCapFlush()
{
	cc_counter.clear();
	FakeRelay fake;
	std::vector<std::uint8_t> out;
	auto fixer = MakeFixer(fake, out);

	CHECK(fixer.Feed(SectionPacket(0, PatSection()).data(), 188) == 0);
	const std::vector<std::uint8_t> pmt = SectionPacket(kPmtPid, PmtSection());
	CHECK(fixer.Feed(pmt.data(), pmt.size()) == 0);
	const std::vector<std::uint8_t> video =
		Packet(kVideoPid, false, PesPayload(0x00, 7));
	constexpr int kVideoPackets = 16384;
	for (int i = 0; i < kVideoPackets; i++)
		CHECK(fixer.Feed(video.data(), video.size()) == 0);
	/* Close の前に、上限を超えた分が既に出ている */
	CHECK(out.size() > 0);
	CHECK(fixer.Close() == 0);
	CHECK(out.size() == static_cast<std::size_t>(2 + kVideoPackets) * 188);
	for (std::size_t i = 0; i < out.size() / 188; i++)
		CHECK(TscOf(out, i) == 0);
	const px4::Dt181ParityFixer::Stats st = fixer.GetStats();
	CHECK(!st.anchored);
	CHECK(st.uncertain == static_cast<std::uint64_t>(kVideoPackets));
	CHECK(st.relabeled == 0);
}

/* リレーの失敗は失敗として数え、parity は確定しない (成功扱いにしない) */
void TestRelayError()
{
	cc_counter.clear();
	FakeRelay fake;
	fake.error = -EIO;
	std::vector<std::uint8_t> out;
	auto fixer = MakeFixer(fake, out);

	std::vector<std::vector<std::uint8_t>> in;
	in.push_back(SectionPacket(0, PatSection()));
	in.push_back(SectionPacket(kPmtPid, PmtSection()));
	in.push_back(SectionPacket(kEcmPid, EcmSection(std::vector<std::uint8_t>(
		{ 'E', 'C', 'M', '-', 'X' }))));
	in.push_back(ScrambledPacket(kVideoPid, true, PesPayload(0xe0, 3),
				      3, kOddA, kEvenA));
	in.push_back(ScrambledPacket(kVideoPid, false, PesPayload(0x00, 4),
				      3, kOddA, kEvenA));
	for (const auto &pkt : in)
		CHECK(fixer.Feed(pkt.data(), pkt.size()) == 0);
	CHECK(fixer.Close() == 0);
	CHECK(out.size() == in.size() * 188);
	for (std::size_t i = 0; i < in.size(); i++)
		CHECK(TscOf(out, i) == 0);
	const px4::Dt181ParityFixer::Stats st = fixer.GetStats();
	CHECK(!st.anchored);
	CHECK(fake.calls == 1);
	CHECK(st.relay_ng == 1);
	CHECK(st.relay_ok == 0);
	CHECK(st.uncertain == 2);
}

/*
 * 2 パケットにまたがる ECM の末尾が、次のパケットの pointer_field の範囲に入る場合。
 * その範囲を読み捨てると前の ECM が完結せず、鍵の問い合わせが 1 件欠ける。
 * 同じパケットの pointer_field の後ろに続く別の ECM も、あわせて受け取れること。
 */
void TestSectionTailInPointerField()
{
	cc_counter.clear();
	std::vector<std::uint8_t> long_content(190);
	for (std::size_t i = 0; i < long_content.size(); i++)
		long_content[i] = static_cast<std::uint8_t>('a' + (i % 26));
	const std::vector<std::uint8_t> short_content = { 'E', 'C', 'M', '-', 'N', 'E', 'X', 'T' };
	const std::vector<std::uint8_t> ecm_long = EcmSection(long_content);
	const std::vector<std::uint8_t> ecm_next = EcmSection(short_content);
	CHECK(ecm_long.size() > 183 && ecm_long.size() < 183 + 184);

	FakeRelay fake;
	fake.keys[std::string(long_content.begin(), long_content.end())] = { kOddA, kEvenA };
	fake.keys[std::string(short_content.begin(), short_content.end())] = { kOddB, kEvenA };
	std::vector<std::uint8_t> out;
	auto fixer = MakeFixer(fake, out);

	/* 1 パケット目: ポインタ 0 で、ECM の先頭 183 バイト */
	std::vector<std::uint8_t> p1 = { 0x00 };
	p1.insert(p1.end(), ecm_long.begin(), ecm_long.begin() + 183);
	/* 2 パケット目: ポインタ = ECM の残り。続けて次の ECM が先頭から始まる */
	const std::size_t rest = ecm_long.size() - 183;
	std::vector<std::uint8_t> p2 = { static_cast<std::uint8_t>(rest) };
	p2.insert(p2.end(), ecm_long.begin() + 183, ecm_long.end());
	p2.insert(p2.end(), ecm_next.begin(), ecm_next.end());

	std::vector<std::vector<std::uint8_t>> in;
	in.push_back(SectionPacket(0, PatSection()));
	in.push_back(SectionPacket(kPmtPid, PmtSection()));
	in.push_back(Packet(kEcmPid, true, p1));
	in.push_back(Packet(kEcmPid, true, p2));
	in.push_back(ScrambledPacket(kVideoPid, true, PesPayload(0xe0, 3), 3, kOddA, kEvenA));
	in.push_back(ScrambledPacket(kVideoPid, false, PesPayload(0x00, 4), 3, kOddA, kEvenA));
	for (const auto &pkt : in)
		CHECK(fixer.Feed(pkt.data(), pkt.size()) == 0);
	CHECK(fixer.Close() == 0);
	CHECK(out.size() == in.size() * 188);
	const px4::Dt181ParityFixer::Stats st = fixer.GetStats();
	CHECK(fake.calls == 2);
	CHECK(st.relay_ok == 2);
	CHECK(st.relay_ng == 0);
}

constexpr int kAudio2Pid = 0x0111;

/* PMT の第 2 版: 音声 ES を 1 つ追加したもの */
std::vector<std::uint8_t> PmtSectionV2()
{
	std::vector<std::uint8_t> body = { 0x00, 0x01, 0xc1, 0x00, 0x00 };
	body.push_back(static_cast<std::uint8_t>(0xe0 | ((kVideoPid >> 8) & 0x1f)));
	body.push_back(static_cast<std::uint8_t>(kVideoPid & 0xff));	/* PCR PID */
	const std::vector<std::uint8_t> ca_desc = {
		0x09, 0x04, 0x00, 0x05,
		static_cast<std::uint8_t>(0xe0 | ((kEcmPid >> 8) & 0x1f)),
		static_cast<std::uint8_t>(kEcmPid & 0xff),
	};
	body.push_back(static_cast<std::uint8_t>(ca_desc.size() >> 8));
	body.push_back(static_cast<std::uint8_t>(ca_desc.size()));
	body.insert(body.end(), ca_desc.begin(), ca_desc.end());
	body.push_back(0x1b);
	body.push_back(static_cast<std::uint8_t>(0xe0 | ((kVideoPid >> 8) & 0x1f)));
	body.push_back(static_cast<std::uint8_t>(kVideoPid & 0xff));
	body.push_back(0x00);
	body.push_back(0x00);
	body.push_back(0x0f);
	body.push_back(static_cast<std::uint8_t>(0xe0 | ((kAudioPid >> 8) & 0x1f)));
	body.push_back(static_cast<std::uint8_t>(kAudioPid & 0xff));
	body.push_back(0x00);
	body.push_back(0x00);
	/* 追加される音声 ES */
	body.push_back(0x0f);
	body.push_back(static_cast<std::uint8_t>(0xe0 | ((kAudio2Pid >> 8) & 0x1f)));
	body.push_back(static_cast<std::uint8_t>(kAudio2Pid & 0xff));
	body.push_back(0x00);
	body.push_back(0x00);
	return Section(0x02, body);
}

/*
 * PMT の更新で追加された ES も、出力対象の集合へ反映される。
 * anchor 時の集合の写しだけでは、追加された ES のパケットに
 * parity が付かない。
 */
void TestPmtEsAdditionReflected()
{
	cc_counter.clear();
	const std::vector<std::uint8_t> ecm0_content = {
		'E', 'C', 'M', '-', 'C', 'O', 'N', 'T', 'E', 'N', 'T', '-',
		'0', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0', 'A',
	};
	const std::vector<std::uint8_t> ecm1_content = {
		'E', 'C', 'M', '-', 'C', 'O', 'N', 'T', 'E', 'N', 'T', '-',
		'0', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0', 'B',
	};
	FakeRelay fake;
	fake.keys[std::string(ecm0_content.begin(), ecm0_content.end())] = { kOddA, kEvenA };
	fake.keys[std::string(ecm1_content.begin(), ecm1_content.end())] = { kOddB, kEvenA };
	std::vector<std::uint8_t> out;
	auto fixer = MakeFixer(fake, out);

	std::vector<std::vector<std::uint8_t>> in;
	std::map<int, int> want;
	const auto add = [&](const std::vector<std::uint8_t> &pkt, int tsc) {
		if (tsc >= 0)
			want[static_cast<int>(in.size())] = tsc;
		in.push_back(pkt);
	};
	const auto unit = [&](int pid, std::uint8_t sid, int tsc,
			      const std::array<std::uint8_t, 8> &odd,
			      const std::array<std::uint8_t, 8> &even, int seed) {
		add(ScrambledPacket(pid, true, PesPayload(sid, seed), tsc, odd, even), tsc);
		add(ScrambledPacket(pid, false, PesPayload(0x00, seed + 1), tsc, odd, even), tsc);
	};

	add(SectionPacket(0, PatSection()), -1);
	add(SectionPacket(kPmtPid, PmtSection()), -1);
	add(SectionPacket(kEcmPid, EcmSection(ecm0_content)), -1);
	/* 期間 1 (odd) で anchor する */
	unit(kVideoPid, 0xe0, 3, kOddA, kEvenA, 0);
	unit(kVideoPid, 0xe0, 3, kOddA, kEvenA, 1);
	/* PMT が音声 ES を追加する。その ES のパケットも同じ期間の parity が付く */
	add(SectionPacket(kPmtPid, PmtSectionV2()), -1);
	unit(kAudio2Pid, 0xc0, 3, kOddA, kEvenA, 40);
	unit(kVideoPid, 0xe0, 3, kOddA, kEvenA, 2);
	/* 期間 2 (even) の開始で期間 1 が書き出される */
	add(SectionPacket(kEcmPid, EcmSection(ecm1_content)), -1);
	unit(kVideoPid, 0xe0, 2, kOddA, kEvenA, 10);

	for (const auto &pkt : in)
		CHECK(fixer.Feed(pkt.data(), pkt.size()) == 0);
	CHECK(fixer.Close() == 0);
	CHECK(out.size() == in.size() * 188);
	if (out.size() != in.size() * 188)
		return;
	for (std::size_t i = 0; i < in.size(); i++) {
		const auto w = want.find(static_cast<int>(i));
		const int want_tsc = (w == want.end()) ? 0 : w->second;
		CHECK(TscOf(out, i) == want_tsc);
	}
	const px4::Dt181ParityFixer::Stats st = fixer.GetStats();
	CHECK(st.anchored);
	CHECK(st.relay_ok == 2);
	CHECK(st.relay_ng == 0);
}

/*
 * 受信機のバッファへ収まらない大きさの書き出しは失敗する (-ENOBUFS)。ECM のリレーが
 * 失敗し続けて parity が確定しない間も、上限での書き出しがバッファへ収まり、
 * 受信が続くこと。上限が書き出し先のバッファと同じ大きさだと、1 回の書き出しが
 * バッファを超えて失敗し、受信全体が止まる (カードの抜去で実機確認)。
 */
void TestCapFlushFitsReceiverBuffer()
{
	constexpr std::size_t kBufferPackets = 64;
	const auto run = [&](std::size_t max_pending, int &fail_ret, std::size_t &max_write,
			     std::uint64_t &peak) {
		cc_counter.clear();
		FakeRelay fake;
		fake.error = -EIO;	/* リレーが失敗し続ける (カードの抜去など) */
		std::size_t total = 0;
		max_write = 0;
		px4::Dt181CardInit init;
		init.system_key = kSysKey;
		init.cbc_init = kCbcInit;
		px4::Dt181ParityFixer fixer(init,
			[&fake](const std::uint8_t *apdu, std::size_t apdu_len,
				std::uint8_t *response, std::size_t capacity,
				std::size_t &response_len) {
				return fake.Relay(apdu, apdu_len, response, capacity, response_len);
			},
			[&](const std::uint8_t *, std::size_t length) {
				const std::size_t packets = length / 188;
				max_write = (std::max)(max_write, packets);
				if (packets > kBufferPackets)
					return -ENOBUFS;
				total += packets;
				return 0;
			},
			max_pending);
		fail_ret = 0;
		const std::vector<std::uint8_t> pat = SectionPacket(0, PatSection());
		const std::vector<std::uint8_t> pmt = SectionPacket(kPmtPid, PmtSection());
		fixer.Feed(pat.data(), pat.size());
		fixer.Feed(pmt.data(), pmt.size());
		const std::vector<std::uint8_t> video = Packet(kVideoPid, false, PesPayload(0x00, 7));
		for (int i = 0; i < 1000 && !fail_ret; i++)
			fail_ret = fixer.Feed(video.data(), video.size());
		if (!fail_ret)
			fail_ret = fixer.Close();
		peak = fixer.GetStats().max_pending;
		return total;
	};
	int ret = 0;
	std::size_t max_write = 0;
	std::uint64_t peak = 0;
	/* 上限がバッファの 1/4: 何度書き出しても収まり、全パケットが出る */
	std::size_t total = run(kBufferPackets / 4, ret, max_write, peak);
	CHECK(ret == 0);
	CHECK(max_write <= kBufferPackets / 4 + 1);
	CHECK(total == 1002);
	CHECK(peak == kBufferPackets / 4 + 1);
	/* 上限がバッファと同じ: 1 回の書き出しがバッファを超えて失敗する (修正前の再現) */
	run(kBufferPackets, ret, max_write, peak);
	CHECK(ret == -ENOBUFS);
	CHECK(max_write == kBufferPackets + 1);
}

/*
 * 一度 parity を確定した後にリレーが失敗し続けても、上限での書き出しは
 * 確定済みの parity を推測で付けず、フラグ 0 で出す
 */
void TestCapFlushAfterAnchorKeepsFlagZero()
{
	cc_counter.clear();
	const std::vector<std::uint8_t> ecm0_content = {
		'E', 'C', 'M', '-', 'C', 'O', 'N', 'T', 'E', 'N', 'T', '-',
		'0', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0', 'A',
	};
	FakeRelay fake;
	fake.keys[std::string(ecm0_content.begin(), ecm0_content.end())] = { kOddA, kEvenA };
	std::vector<std::uint8_t> out;
	auto fixer = MakeFixer(fake, out);

	std::vector<std::vector<std::uint8_t>> in;
	in.push_back(SectionPacket(0, PatSection()));
	in.push_back(SectionPacket(kPmtPid, PmtSection()));
	in.push_back(SectionPacket(kEcmPid, EcmSection(ecm0_content)));
	in.push_back(ScrambledPacket(kVideoPid, true, PesPayload(0xe0, 3), 3, kOddA, kEvenA));
	in.push_back(ScrambledPacket(kVideoPid, false, PesPayload(0x00, 4), 3, kOddA, kEvenA));
	for (const auto &pkt : in)
		CHECK(fixer.Feed(pkt.data(), pkt.size()) == 0);
	CHECK(fixer.GetStats().anchored);

	/* カードが使えなくなる。以降の ECM の変化は中継できない */
	fake.error = -EIO;
	const std::size_t before = out.size() / 188;
	const std::vector<std::uint8_t> video = Packet(kVideoPid, false, PesPayload(0x00, 7));
	constexpr int kVideoPackets = 20000;
	for (int i = 0; i < kVideoPackets; i++)
		CHECK(fixer.Feed(video.data(), video.size()) == 0);
	const std::size_t after = out.size() / 188;
	/* 上限を超えた分が既に出ていて、その tsc は 0 のまま */
	CHECK(after > before);
	for (std::size_t i = before; i < after; i++)
		CHECK(TscOf(out, i) == 0);
	CHECK(fixer.GetStats().uncertain >= after - before);
}

/* INT の応答の読み取り (recpixy の ParseINT と同じ切り方と却下条件) */
void TestParseCardInit()
{
	std::vector<std::uint8_t> resp(64, 0);
	resp[4] = 0x21;
	resp[5] = 0x00;
	resp[6] = 0x00;
	resp[7] = 0x05;
	std::memcpy(resp.data() + 16, kSysKey.data(), 32);
	std::memcpy(resp.data() + 48, kCbcInit.data(), 8);

	px4::Dt181CardInit init;
	CHECK(px4::Dt181ParseCardInit(resp.data(), resp.size(), init) == 0);
	CHECK(init.ca_system_id == 0x0005);
	CHECK(init.system_key == kSysKey);
	CHECK(init.cbc_init == kCbcInit);

	/* 返り値が 0x2100 でない応答は B-CAS ではないとして失敗にする */
	resp[4] = 0x08;
	CHECK(px4::Dt181ParseCardInit(resp.data(), resp.size(), init) == -EPROTO);
	/* 短い応答も失敗にする */
	resp[4] = 0x21;
	CHECK(px4::Dt181ParseCardInit(resp.data(), 56, init) == -EPROTO);
	CHECK(px4::Dt181ParseCardInit(nullptr, 64, init) == -EPROTO);
}

} // namespace

int main()
{
	TestFixerRestoresParity();
	TestUnitsBeforeFirstEcmStayUncertain();
	TestHoldCapFlush();
	TestRelayError();
	TestSectionTailInPointerField();
	TestCapFlushFitsReceiverBuffer();
	TestCapFlushAfterAnchorKeepsFlagZero();
	TestPmtEsAdditionReflected();
	TestParseCardInit();
	if (failures) {
		std::printf("dt181_parity_fix_test: %d failure(s)\n", failures);
		return 1;
	}
	std::printf("dt181_parity_fix_test: all tests passed\n");
	return 0;
}
