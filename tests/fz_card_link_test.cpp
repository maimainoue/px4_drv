// SPDX-License-Identifier: GPL-2.0-only
/*
 * GV-MVP/FZ 系の T=1 終端エミュレーション (FzCardLink) の模擬リレー試験。
 * リレーを模擬関数に差し替えて、ATR、RESYNCH、IFS、I ブロックの連結と再組み立て、
 * 応答の複数ブロック分割、FZ の中継の上限 (APDU 540 バイト) を超えた場合の却下、
 * LRC 不一致の却下を確かめる。あわせて、実物の SmartCard (T=1 状態機械) を
 * この終端へ接続し、初期化と APDU の往復がそのまま通ることを確かめる。
 * 作りは dt181_card_link_test と同じで、応答の大きさは FZ の中継バッファ
 * (512 バイト) に収まる範囲で確かめる。
 */
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "fz_card_link.hpp"
#include "fz_core.h"
#include "smart_card.hpp"

namespace {

int failures = 0;

#define CHECK(cond) do { \
		if (!(cond)) { \
			std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
			failures++; \
		} \
	} while (0)

struct FakeRelay {
	std::vector<std::vector<std::uint8_t>> apdus;
	std::vector<std::uint8_t> response;
	int error = 0;

	int Relay(const std::uint8_t *apdu, std::size_t apdu_len,
		  std::uint8_t *out, std::size_t out_capacity, std::size_t &out_len)
	{
		apdus.emplace_back(apdu, apdu + apdu_len);
		if (error)
			return error;
		if (response.size() > out_capacity)
			return -ENOSPC;
		std::memcpy(out, response.data(), response.size());
		out_len = response.size();
		return 0;
	}
};

px4::FzCardLink MakeLink(FakeRelay &fake)
{
	return px4::FzCardLink(
		[&fake](const std::uint8_t *apdu, std::size_t apdu_len,
			std::uint8_t *out, std::size_t cap, std::size_t &out_len) {
			return fake.Relay(apdu, apdu_len, out, cap, out_len);
		});
}

std::uint8_t Lrc(const std::vector<std::uint8_t> &frame)
{
	std::uint8_t lrc = 0;
	for (std::uint8_t value : frame)
		lrc ^= value;
	return lrc;
}

std::vector<std::uint8_t> MakeFrame(std::uint8_t pcb, const std::vector<std::uint8_t> &inf)
{
	std::vector<std::uint8_t> frame = {
		0x00, pcb, static_cast<std::uint8_t>(inf.size()),
	};
	frame.insert(frame.end(), inf.begin(), inf.end());
	frame.push_back(Lrc(frame));
	return frame;
}

int WriteFrame(px4::FzCardLink &link, const std::vector<std::uint8_t> &frame)
{
	return link.WriteCardData(frame.data(), static_cast<std::uint8_t>(frame.size()));
}

/* 送り出し待ちの先頭フレームを 1 つ読み切る。フレームが無ければ空を返す */
std::vector<std::uint8_t> ReadFrame(px4::FzCardLink &link)
{
	std::vector<std::uint8_t> frame;
	for (;;) {
		bool ready = false;
		if (link.IsCardDataReady(ready) || !ready)
			return frame;
		std::uint8_t chunk[255];
		std::uint8_t length = static_cast<std::uint8_t>(sizeof(chunk));
		if (link.ReadCardData(chunk, length))
			return frame;
		if (!length)
			return frame;
		frame.insert(frame.end(), chunk, chunk + length);
		if (frame.size() >= 3 && frame.size() >= static_cast<std::size_t>(3 + frame[2] + 1))
			return frame;
	}
}

void CheckFrameEdc(const std::vector<std::uint8_t> &frame)
{
	CHECK(frame.size() >= 4);
	CHECK(Lrc(frame) == 0);
}

void DrainAtr(px4::FzCardLink &link)
{
	std::uint8_t drain[33];
	std::uint8_t drain_len = static_cast<std::uint8_t>(sizeof(drain));
	CHECK(link.ReadCardData(drain, drain_len) == 0);
}

void TestAtrAndSBlocks()
{
	FakeRelay fake;
	auto link = MakeLink(fake);
	CHECK(link.OpenCard() == 0);
	CHECK(link.ResetCard() == 0);

	/* ATR は合成値 {3B 80 01 81} がそのまま返る */
	bool ready = false;
	CHECK(link.IsCardDataReady(ready) == 0 && ready);
	std::uint8_t atr[33];
	std::uint8_t atr_len = static_cast<std::uint8_t>(sizeof(atr));
	CHECK(link.ReadCardData(atr, atr_len) == 0);
	CHECK(atr_len == 4);
	CHECK(atr[0] == 0x3b && atr[1] == 0x80 && atr[2] == 0x01 && atr[3] == 0x81);
	CHECK(link.IsCardDataReady(ready) == 0 && !ready);

	/* RESYNCH 要求 → RESYNCH 応答 (INF なし) */
	CHECK(WriteFrame(link, MakeFrame(0xc0, {})) == 0);
	std::vector<std::uint8_t> response = ReadFrame(link);
	CheckFrameEdc(response);
	CHECK(response.size() == 4 && response[1] == 0xe0 && response[2] == 0);

	/* IFS 要求 → 要求値 (IFSD) をそのまま返し、以降の応答分割へ使う */
	CHECK(WriteFrame(link, MakeFrame(0xc1, { 251 })) == 0);
	response = ReadFrame(link);
	CheckFrameEdc(response);
	CHECK(response.size() == 5 && response[1] == 0xe1 && response[2] == 1 &&
	      response[3] == 251);

	/* LRC の壊れたフレームは推測で直さず失敗にする */
	std::vector<std::uint8_t> broken = MakeFrame(0xc0, {});
	broken.back() ^= 0xff;
	CHECK(link.WriteCardData(broken.data(),
		static_cast<std::uint8_t>(broken.size())) == -EPROTO);

	/* 応答を保持していない状態での R ブロックは失敗にする */
	CHECK(WriteFrame(link, MakeFrame(0x80, {})) == -EPROTO);
	CHECK(fake.apdus.empty());
}

void TestSingleBlockRoundTrip()
{
	FakeRelay fake;
	fake.response = { 0x01, 0x02, 0x03, 0x90, 0x00 };
	auto link = MakeLink(fake);
	CHECK(link.OpenCard() == 0);
	CHECK(link.ResetCard() == 0);
	DrainAtr(link);

	const std::vector<std::uint8_t> apdu = { 0x90, 0x32, 0x00, 0x00, 0x00 };
	CHECK(WriteFrame(link, MakeFrame(0x00, apdu)) == 0);
	CHECK(fake.apdus.size() == 1 && fake.apdus[0] == apdu);

	std::vector<std::uint8_t> response = ReadFrame(link);
	CheckFrameEdc(response);
	CHECK(response.size() == 3 + fake.response.size() + 1);
	CHECK(response[1] == 0x00);	/* 応答の先頭 I ブロックは N(S)=0、連結なし */
	CHECK(std::vector<std::uint8_t>(response.begin() + 3, response.end() - 1) ==
	      fake.response);
	bool ready = true;
	CHECK(link.IsCardDataReady(ready) == 0 && !ready);
}

void TestChainedApduReassembly()
{
	FakeRelay fake;
	fake.response = { 0x90, 0x00 };
	auto link = MakeLink(fake);
	CHECK(link.OpenCard() == 0);
	CHECK(link.ResetCard() == 0);
	DrainAtr(link);

	/* 100 バイトの APDU を IFSC 32 の連結 I ブロック 4 つ (32,32,32,4) で送る */
	std::vector<std::uint8_t> apdu(100);
	for (std::size_t i = 0; i < apdu.size(); i++)
		apdu[i] = static_cast<std::uint8_t>(i);
	std::size_t offset = 0;
	std::uint8_t sequence = 0;
	while (offset < apdu.size()) {
		const std::size_t chunk = apdu.size() - offset > 32 ? 32 : apdu.size() - offset;
		const bool more = offset + chunk < apdu.size();
		const std::uint8_t pcb = static_cast<std::uint8_t>(
			(sequence ? 0x40 : 0) | (more ? 0x20 : 0));
		const std::vector<std::uint8_t> inf(apdu.begin() + offset,
						    apdu.begin() + offset + chunk);
		CHECK(WriteFrame(link, MakeFrame(pcb, inf)) == 0);
		std::vector<std::uint8_t> ack = ReadFrame(link);
		CheckFrameEdc(ack);
		if (more) {
			/* 連結の途中は R ブロックで次の連番を示す */
			CHECK(ack.size() == 4 && ack[1] ==
			      static_cast<std::uint8_t>(0x80 | ((sequence ^ 1) << 4)));
			CHECK(fake.apdus.empty());
		} else {
			CHECK(ack[1] == 0x00);
			CHECK(std::vector<std::uint8_t>(ack.begin() + 3, ack.end() - 1) ==
			      fake.response);
		}
		sequence ^= 1;
		offset += chunk;
	}
	CHECK(fake.apdus.size() == 1 && fake.apdus[0] == apdu);
}

void TestOversizeApduRejected()
{
	FakeRelay fake;
	fake.response = { 0x90, 0x00 };
	auto link = MakeLink(fake);
	CHECK(link.OpenCard() == 0);
	CHECK(link.ResetCard() == 0);
	DrainAtr(link);

	/*
	 * FZ の中継の上限 (FZ_BCAS_APDU_MAX = 540) を超える APDU は、組み立ての
	 * 途中で -EMSGSIZE になり、中継へは渡らない。失敗したブロックの連番は
	 * 進まないため、同じ連番の単独ブロックで組み立て直せる。
	 */
	std::uint8_t sequence = 0;
	int blocks = 0;
	int result = 0;
	for (;;) {
		const std::uint8_t pcb = static_cast<std::uint8_t>(
			(sequence ? 0x40 : 0) | 0x20);	/* 連結ビットを立て続ける */
		const std::vector<std::uint8_t> inf(32, 0x5a);
		result = WriteFrame(link, MakeFrame(pcb, inf));
		if (result)
			break;
		blocks++;
		ReadFrame(link);	/* R ブロックの受領を読み捨てる */
		sequence ^= 1;
	}
	CHECK(result == -EMSGSIZE);
	CHECK(blocks == 16);	/* 32 バイト × 16 = 512 までは組み立てられる */
	CHECK(fake.apdus.empty());

	/* 組み立ては破棄され、同じ連番から通常の APDU を送れる */
	const std::vector<std::uint8_t> apdu = { 0x90, 0x30, 0x00, 0x00, 0x00 };
	const std::uint8_t pcb = static_cast<std::uint8_t>(sequence ? 0x40 : 0);
	CHECK(WriteFrame(link, MakeFrame(pcb, apdu)) == 0);
	CHECK(fake.apdus.size() == 1 && fake.apdus[0] == apdu);
	std::vector<std::uint8_t> response = ReadFrame(link);
	CheckFrameEdc(response);
	CHECK(std::vector<std::uint8_t>(response.begin() + 3, response.end() - 1) ==
	      fake.response);
}

void TestMultiBlockResponseFraming()
{
	FakeRelay fake;
	fake.response.assign(298, 0xa5);
	fake.response.push_back(0x90);
	fake.response.push_back(0x00);
	auto link = MakeLink(fake);
	CHECK(link.OpenCard() == 0);
	CHECK(link.ResetCard() == 0);
	DrainAtr(link);
	CHECK(WriteFrame(link, MakeFrame(0xc1, { 251 })) == 0);
	ReadFrame(link);	/* IFS 応答を読み捨てる */

	const std::vector<std::uint8_t> apdu = { 0x90, 0x34, 0x00, 0x00, 0x00 };
	CHECK(WriteFrame(link, MakeFrame(0x00, apdu)) == 0);

	/* 300 バイトの応答は INF 上限 250 で (250,50) へ割り、連番と連結ビットが交互になる */
	std::vector<std::uint8_t> assembled;
	const std::size_t expected_inf[] = { 250, 50 };
	for (int index = 0; index < 2; index++) {
		std::vector<std::uint8_t> block = ReadFrame(link);
		CheckFrameEdc(block);
		CHECK(block.size() == 3 + expected_inf[index] + 1);
		CHECK(block[2] == expected_inf[index]);
		const std::uint8_t expected_pcb = static_cast<std::uint8_t>(
			(index & 1 ? 0x40 : 0) | (index < 1 ? 0x20 : 0));
		CHECK(block[1] == expected_pcb);
		assembled.insert(assembled.end(), block.begin() + 3, block.end() - 1);
		/* 連結の続きは R ブロックで要求する。既に送り出し待ちのため新たなフレームは増えない */
		if (index < 1)
			CHECK(WriteFrame(link, MakeFrame(
				static_cast<std::uint8_t>(0x80 | ((index + 1) & 1 ? 0x10 : 0)),
				{})) == 0);
	}
	CHECK(assembled == fake.response);
	bool ready = true;
	CHECK(link.IsCardDataReady(ready) == 0 && !ready);
}

void TestRelayErrorPropagation()
{
	FakeRelay fake;
	fake.error = -EIO;
	auto link = MakeLink(fake);
	CHECK(link.OpenCard() == 0);
	CHECK(link.ResetCard() == 0);
	DrainAtr(link);

	const std::vector<std::uint8_t> apdu = { 0x90, 0x32, 0x00, 0x00, 0x00 };
	CHECK(WriteFrame(link, MakeFrame(0x00, apdu)) == -EIO);
	bool ready = true;
	CHECK(link.IsCardDataReady(ready) == 0 && !ready);
}

/* FzCardLink を CardDevice として SmartCard へ渡すための薄い適合層 */
class LinkCardDevice final : public px4::CardDevice {
public:
	explicit LinkCardDevice(FakeRelay &fake) : link_(MakeLink(fake)) {}

	int OpenCard() override { return link_.OpenCard(); }
	void CloseCard() override { link_.CloseCard(); }
	int DetectCard(bool &detected) override
	{
		detected = true;
		return 0;
	}
	int ResetCard() override { return link_.ResetCard(); }
	int SetCardBaudrate(std::uint32_t baudrate) override
	{
		return link_.SetCardBaudrate(baudrate);
	}
	int IsCardDataReady(bool &ready) override { return link_.IsCardDataReady(ready); }
	int ReadCardData(std::uint8_t *buf, std::uint8_t &len) override
	{
		return link_.ReadCardData(buf, len);
	}
	int WriteCardData(const std::uint8_t *buf, std::uint8_t len) override
	{
		return link_.WriteCardData(buf, len);
	}

private:
	px4::FzCardLink link_;
};

void TestSmartCardIntegration()
{
	FakeRelay fake;
	fake.response = { 0xde, 0xad, 0x90, 0x00 };
	auto device = std::make_shared<LinkCardDevice>(fake);
	px4::SmartCard card(device);

	/* Open() は ATR の読み取り、RESYNCH、IFS までを通す */
	CHECK(card.Open() == 0);
	bool present = false;
	bool initialized = false;
	std::vector<std::uint8_t> atr;
	CHECK(card.GetStatus(present, initialized, atr) == 0);
	CHECK(present && initialized);
	CHECK(atr == std::vector<std::uint8_t>({ 0x3b, 0x80, 0x01, 0x81 }));

	/* 短い APDU の往復 */
	const std::vector<std::uint8_t> apdu = { 0x90, 0x32, 0x00, 0x00, 0x00 };
	std::uint8_t recv[512];
	std::size_t recv_len = sizeof(recv);
	CHECK(card.Transmit(apdu.data(), apdu.size(), recv, recv_len) == 0);
	CHECK(recv_len == fake.response.size());
	CHECK(std::vector<std::uint8_t>(recv, recv + recv_len) == fake.response);
	CHECK(fake.apdus.size() == 1 && fake.apdus[0] == apdu);

	/* IFSC 32 を超える APDU は連結 I ブロックで届き、組み立て直されてリレーされる */
	std::vector<std::uint8_t> long_apdu(100);
	for (std::size_t i = 0; i < long_apdu.size(); i++)
		long_apdu[i] = static_cast<std::uint8_t>(0x80 + i);
	fake.response.assign(298, 0x5a);
	fake.response.push_back(0x90);
	fake.response.push_back(0x00);
	std::uint8_t small_recv[256];
	std::size_t small_len = sizeof(small_recv);
	CHECK(card.Transmit(long_apdu.data(), long_apdu.size(), small_recv, small_len) ==
	      -ENOBUFS);	/* 応答 300 バイトは受信バッファ 256 に収まらない */
	CHECK(fake.apdus.size() == 2 && fake.apdus[1] == long_apdu);

	recv_len = sizeof(recv);
	CHECK(card.Transmit(long_apdu.data(), long_apdu.size(), recv, recv_len) == 0);
	CHECK(recv_len == fake.response.size());
	CHECK(std::vector<std::uint8_t>(recv, recv + recv_len) == fake.response);
	CHECK(fake.apdus.size() == 3 && fake.apdus[2] == long_apdu);

	/* リレーの失敗は Transmit の失敗として返る */
	fake.error = -EIO;
	recv_len = sizeof(recv);
	CHECK(card.Transmit(apdu.data(), apdu.size(), recv, recv_len) == -EIO);
	card.Close();
}

} // namespace

int main()
{
	TestAtrAndSBlocks();
	TestSingleBlockRoundTrip();
	TestChainedApduReassembly();
	TestOversizeApduRejected();
	TestMultiBlockResponseFraming();
	TestRelayErrorPropagation();
	TestSmartCardIntegration();
	if (failures) {
		std::printf("fz_card_link_test: %d failure(s)\n", failures);
		return 1;
	}
	std::printf("fz_card_link_test: all tests passed\n");
	return 0;
}
