// SPDX-License-Identifier: GPL-2.0-only

#include "dt181_card_link.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>

#include "dt181_core.h"

namespace px4 {

namespace {

/* T=1 ブロックの PCB の内訳 (ISO 7816-3)。SmartCard 側の定数と同じ値 */
constexpr std::uint8_t kPcbISequence = 0x40;
constexpr std::uint8_t kPcbIChain = 0x20;
constexpr std::uint8_t kPcbRBlock = 0x80;
constexpr std::uint8_t kPcbRSequence = 0x10;
constexpr std::uint8_t kPcbSBlock = 0xc0;
constexpr std::uint8_t kPcbSResponse = 0x20;
constexpr std::uint8_t kSResynch = 0x00;
constexpr std::uint8_t kSIfs = 0x01;

/*
 * この仮想リーダーが ResetCard() で返す ATR。T0=0x80 (TD1 あり、履歴バイトなし)、
 * TD1=0x01 (T=1、TA2 以降なし) で、IFSC は既定の 32、EDC は LRC になる。
 * これは物理 B-CAS カードの ATR ではない。リレー経由では物理カードの ATR を
 * 取得できないため (確認済み)、エミュレーションする T=1 のパラメータだけを
 * 記述する、このリーダー自身の ATR である。
 */
constexpr std::uint8_t kAtr[] = { 0x3b, 0x80, 0x01, 0x81 };

/* IFS を受けていない状態での相手 IFSD の既定値 (ISO 7816-3) */
constexpr std::uint8_t kDefaultIfsd = 32;
/*
 * 応答 I ブロックの INF の上限。相手の IFSD (最大 251) より小さい値を使うことは
 * T=1 として正しい。フレーム全体が 255 バイトちょうどになると、SmartCard の
 * ReceiveBlock() が「読み出しバッファを埋め切った = 後続が残っている」とみなして
 * 後続フレームを読み捨てる経路へ入るため、合計が 255 に届かない 250 を上限にする。
 */
constexpr std::size_t kMaxResponseInf = 250;
/* リレーの 1 回の応答が入り切る大きさ (共通層のパケット上限) */
constexpr std::size_t kRelayBufferSize = DT181_CMD_PACKET_MAX;

std::uint8_t Lrc(const std::uint8_t *data, std::size_t length)
{
	std::uint8_t lrc = 0;
	for (std::size_t i = 0; i < length; i++)
		lrc ^= data[i];
	return lrc;
}

} // namespace

Dt181CardLink::Dt181CardLink(RelayFunction relay)
	: relay_(std::move(relay))
{
}

int Dt181CardLink::OpenCard()
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (open_)
		return -EALREADY;
	open_ = true;
	return 0;
}

void Dt181CardLink::CloseCard() noexcept
{
	std::lock_guard<std::mutex> lock(mutex_);
	open_ = false;
	/* セッションはデバイス側が持ち続けるため、閉じるのはエミュレーションの状態だけ */
	ClearSessionLocked();
	atr_pending_.clear();
	io_deadline_set_ = false;
}

int Dt181CardLink::SetIoTimeout(std::uint32_t timeout_ms)
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (!open_)
		return -ENODEV;
	io_deadline_ = std::chrono::steady_clock::now() +
		std::chrono::milliseconds(timeout_ms);
	io_deadline_set_ = true;
	return 0;
}

int Dt181CardLink::ResetCard()
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (!open_)
		return -ENODEV;
	ClearSessionLocked();
	atr_pending_.assign(kAtr, kAtr + sizeof(kAtr));
	return 0;
}

int Dt181CardLink::SetCardBaudrate(std::uint32_t)
{
	/*
	 * 物理リンクの速度は FPGA が管理し、ホストから設定する手段は無い。
	 * ATR に TA1 を置いていない (既定速度の宣言) ため、切り替え自体が不要で成功にする。
	 */
	return 0;
}

int Dt181CardLink::IsCardDataReady(bool &ready)
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (!open_)
		return -ENODEV;
	ready = !atr_pending_.empty() || !outbox_.empty();
	return 0;
}

int Dt181CardLink::ReadCardData(std::uint8_t *buf, std::uint8_t &len)
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (!open_)
		return -ENODEV;
	if (!buf && len)
		return -EINVAL;
	const std::size_t capacity = len;
	len = 0;
	/* ATR は T=1 フレーム列より先に返す (SmartCard はリセット直後にだけ ATR を読む) */
	if (!atr_pending_.empty()) {
		const std::size_t count = (std::min)(capacity, atr_pending_.size());
		if (count)
			std::memcpy(buf, atr_pending_.data(), count);
		atr_pending_.erase(atr_pending_.begin(), atr_pending_.begin() + count);
		len = static_cast<std::uint8_t>(count);
		return 0;
	}
	if (outbox_.empty())
		return 0;
	QueuedBlock &block = outbox_.front();
	const std::size_t remaining = block.frame.size() - block.offset;
	const std::size_t count = (std::min)(capacity, remaining);
	if (count)
		std::memcpy(buf, block.frame.data() + block.offset, count);
	block.offset += count;
	len = static_cast<std::uint8_t>(count);
	if (block.offset >= block.frame.size()) {
		if (block.response_index > last_read_response_index_)
			last_read_response_index_ = block.response_index;
		outbox_.pop_front();
	}
	return 0;
}

int Dt181CardLink::WriteCardData(const std::uint8_t *buf, std::uint8_t len)
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (!open_)
		return -ENODEV;
	/* フレームは NAD、PCB、LEN、INF、LRC の最小 4 バイト。形式の合わない入力は推測で直さず失敗にする */
	if (!buf || len < 4)
		return -EPROTO;
	const std::uint8_t inf_len = buf[2];
	if (static_cast<std::size_t>(inf_len) + 4 != len)
		return -EPROTO;
	if (Lrc(buf, len) != 0)
		return -EPROTO;
	if (buf[0] != 0x00)
		return -EPROTO;
	const std::uint8_t pcb = buf[1];
	const std::uint8_t *inf = buf + 3;
	if ((pcb & 0x80) == 0)
		return HandleIBlockLocked(pcb, inf, inf_len);
	if ((pcb & 0xc0) == kPcbRBlock)
		return HandleRBlockLocked(pcb, inf_len);
	return HandleSBlockLocked(pcb, inf, inf_len);
}

void Dt181CardLink::ResetEmulation() noexcept
{
	std::lock_guard<std::mutex> lock(mutex_);
	open_ = false;
	ClearSessionLocked();
	atr_pending_.clear();
}

void Dt181CardLink::ClearSessionLocked() noexcept
{
	outbox_.clear();
	assembly_.clear();
	receive_sequence_ = 0;
	send_sequence_ = 0;
	peer_ifsd_ = kDefaultIfsd;
	last_response_.clear();
	last_response_first_sequence_ = 0;
	last_read_response_index_ = -1;
}

void Dt181CardLink::QueueFrameLocked(std::uint8_t pcb, const std::uint8_t *inf,
				     std::size_t inf_len, int response_index)
{
	QueuedBlock block;
	block.frame.reserve(3 + inf_len + 1);
	block.frame.push_back(0x00);
	block.frame.push_back(pcb);
	block.frame.push_back(static_cast<std::uint8_t>(inf_len));
	if (inf_len)
		block.frame.insert(block.frame.end(), inf, inf + inf_len);
	block.frame.push_back(Lrc(block.frame.data(), block.frame.size()));
	block.response_index = response_index;
	outbox_.push_back(std::move(block));
}

bool Dt181CardLink::OutboxHasResponseLocked(int response_index) const noexcept
{
	for (const auto &block : outbox_)
		if (block.response_index == response_index)
			return true;
	return false;
}

int Dt181CardLink::HandleSBlockLocked(std::uint8_t pcb, const std::uint8_t *inf,
				      std::size_t inf_len)
{
	/* S ブロックの応答形は、こちらから要求していないため受け付けない */
	if (pcb & kPcbSResponse)
		return -EPROTO;
	switch (pcb & 0x1f) {
	case kSResynch: {
		if (inf_len)
			return -EPROTO;
		/* RESYNCH は連番と組み立て状態を初期値へ戻す。再送用の応答保持もここで捨てる */
		ClearSessionLocked();
		QueueFrameLocked(kPcbSBlock | kPcbSResponse | kSResynch, nullptr, 0, -1);
		return 0;
	}
	case kSIfs: {
		if (inf_len != 1 || !inf[0])
			return -EPROTO;
		/*
		 * 応答の INF は要求値をそのまま返す。SmartCard の InitializeT1() は、
		 * IFS 応答の INF が自ら送った IFSD と一致することを完成条件にしている
		 * (実カード向けの模擬 I/O でも同じ作り)。相手の IFSD は、こちらの応答
		 * I ブロックの分割上限として保持する。
		 */
		peer_ifsd_ = inf[0];
		QueueFrameLocked(kPcbSBlock | kPcbSResponse | kSIfs, inf, 1, -1);
		return 0;
	}
	default:
		/* ABORT、WTX など、この終端が扱わない S ブロックは明示的に失敗にする */
		return -EPROTO;
	}
}

int Dt181CardLink::HandleRBlockLocked(std::uint8_t pcb, std::size_t inf_len)
{
	if (inf_len)
		return -EPROTO;
	/* エラー表示付きの R ブロックは SmartCard が送らないため、来たら形式不一致として扱う */
	if (pcb & 0x0f)
		return -EPROTO;
	/*
	 * R ブロックは「次の応答 I ブロックの要求」。応答はフレーム列として既に用意して
	 * あるため、要求された連番のブロックが送り出し待ちにあれば何もしない。
	 * 読み捨てなどで失われていた場合は、保持している応答からそのブロックだけを
	 * 再び送り出し待ちへ戻す。要求が保持中の応答と対応しない場合は失敗にする。
	 */
	if (last_response_.empty())
		return -EPROTO;
	const std::uint8_t requested = (pcb & kPcbRSequence) ? 1 : 0;
	for (std::size_t i = 0; i < last_response_.size(); i++) {
		const std::uint8_t sequence =
			static_cast<std::uint8_t>((last_response_first_sequence_ + i) & 1);
		if (sequence != requested)
			continue;
		if (OutboxHasResponseLocked(static_cast<int>(i)))
			return 0;
		if (static_cast<int>(i) > last_read_response_index_) {
			QueuedBlock block;
			block.frame = last_response_[i];
			block.response_index = static_cast<int>(i);
			outbox_.push_back(std::move(block));
			return 0;
		}
	}
	return -EPROTO;
}

int Dt181CardLink::HandleIBlockLocked(std::uint8_t pcb, const std::uint8_t *inf,
				      std::size_t inf_len)
{
	/* I ブロックの PCB の下位 5 ビットは 0 でなければならない */
	if (pcb & 0x1f)
		return -EPROTO;
	const std::uint8_t sequence = (pcb & kPcbISequence) ? 1 : 0;
	const bool chained = (pcb & kPcbIChain) != 0;
	if (sequence != receive_sequence_) {
		/*
		 * 連番の合わない I ブロックは直前のブロックの再送として扱う。
		 * 連結ブロックなら受領 (R ブロック) を送り直し、最終ブロックなら
		 * 保持している応答 I ブロック列を送り直す。どちらも残っていない
		 * 状態での再送は、組み立て済み APDU の二重リレーになるため失敗にする。
		 */
		if (chained) {
			const std::uint8_t ack = kPcbRBlock |
				static_cast<std::uint8_t>(receive_sequence_ << 4);
			for (const auto &block : outbox_)
				if (block.frame.size() == 4 && block.frame[1] == ack)
					return 0;
			QueueFrameLocked(ack, nullptr, 0, -1);
			return 0;
		}
		if (!assembly_.empty() || last_response_.empty())
			return -EPROTO;
		for (const auto &block : outbox_)
			if (block.response_index >= 0)
				return 0;	/* 応答はまだ送り出し中。再送は不要 */
		for (std::size_t i = 0; i < last_response_.size(); i++) {
			QueuedBlock block;
			block.frame = last_response_[i];
			block.response_index = static_cast<int>(i);
			outbox_.push_back(std::move(block));
		}
		last_read_response_index_ = -1;
		return 0;
	}
	if (assembly_.size() + inf_len > DT181_CMD_PAYLOAD_MAX) {
		assembly_.clear();
		return -EMSGSIZE;
	}
	assembly_.insert(assembly_.end(), inf, inf + inf_len);
	receive_sequence_ ^= 1;
	if (chained) {
		/* 連結の途中は、次の連番を示す R ブロックで受領を返す */
		QueueFrameLocked(kPcbRBlock |
			static_cast<std::uint8_t>(receive_sequence_ << 4), nullptr, 0, -1);
		return 0;
	}
	return RelayApduLocked();
}

int Dt181CardLink::RelayApduLocked()
{
	/* 期限を過ぎていたら、リレーへ送らずに失敗させる (組み立て済み APDU の消費は下と同じ) */
	if (io_deadline_set_ && std::chrono::steady_clock::now() > io_deadline_) {
		assembly_.clear();
		return -ETIMEDOUT;
	}
	std::vector<std::uint8_t> response(kRelayBufferSize);
	std::size_t response_len = 0;
	const int ret = relay_ ? relay_(assembly_.data(), assembly_.size(),
					response.data(), response.size(), response_len) : -ENOSYS;
	/* 組み立て済み APDU は、成否にかかわらずここで消費する (失敗時は SmartCard がセッションを作り直す) */
	assembly_.clear();
	if (ret)
		return ret;
	/* 応答はデータ + SW1SW2 のため、2 バイト未満はリレー側の形式不一致として扱う */
	if (response_len < 2 || response_len > response.size())
		return -EPROTO;

	/*
	 * 応答 APDU を I ブロック列へ割る。連番は現在の送信連番から始め、
	 * 最終ブロック以外へ連結ビットを立てる。再送要求へ応えるため、
	 * 割ったフレーム列はそのまま保持する。
	 */
	last_response_.clear();
	last_response_first_sequence_ = send_sequence_;
	last_read_response_index_ = -1;
	const std::size_t chunk_max = (std::min<std::size_t>)(peer_ifsd_, kMaxResponseInf);
	std::size_t offset = 0;
	int index = 0;
	for (;;) {
		const std::size_t chunk = (std::min)(chunk_max, response_len - offset);
		const bool more = offset + chunk < response_len;
		const std::uint8_t block_pcb =
			static_cast<std::uint8_t>((send_sequence_ ? kPcbISequence : 0) |
						  (more ? kPcbIChain : 0));
		QueuedBlock block;
		block.frame.reserve(3 + chunk + 1);
		block.frame.push_back(0x00);
		block.frame.push_back(block_pcb);
		block.frame.push_back(static_cast<std::uint8_t>(chunk));
		block.frame.insert(block.frame.end(),
				   response.begin() + offset, response.begin() + offset + chunk);
		block.frame.push_back(Lrc(block.frame.data(), block.frame.size()));
		block.response_index = index;
		last_response_.push_back(block.frame);
		outbox_.push_back(std::move(block));
		send_sequence_ ^= 1;
		offset += chunk;
		index++;
		if (!more)
			break;
	}
	return 0;
}

} // namespace px4
