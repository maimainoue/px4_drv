// SPDX-License-Identifier: GPL-2.0-only
/*
 * torne: 郵便受け方式の操作。順序と値は recmb86 の torneRunOp が正:
 * 引数 (+0x04〜+0x0C) → 結果の初期化 (+0x20 = 0xFFFFFFFF) → 操作番号 (+0x00) →
 * 起動の書き込み → 結果 (+0x20 から 12 バイト) の読み。
 * 結果が初期値のままなら、本体を通っていない。
 */
#include "torne_mailbox.h"
#include "torne_target.h"

static u32 get_be32(const u8 *p)
{
	return (u32)p[0] << 24 | (u32)p[1] << 16 | (u32)p[2] << 8 | p[3];
}

int mb86_torne_run_op(struct mb86_bridge *b, u32 op, u32 arg0, u32 arg1, u32 arg2,
		   u32 *result, u32 *resp1, u32 *resp2, u32 *words, unsigned int word_count)
{
	const u32 mailbox = MB86_TORNE_MAILBOX_ADDRESS;
	u8 trigger[4] = { 0, 0, 0, 0 }, reply[12], wbuf[MB86_TORNE_READ_MAX_WORDS * 4];
	int ret;

	if (!b->program_installed || !b->target || b->target != &mb86_torne_target)
		return -EINVAL;
	if (word_count > MB86_TORNE_READ_MAX_WORDS)
		return -EINVAL;
	ret = mb86_write32(b, mailbox + 0x04, arg0);
	if (!ret)
		ret = mb86_write32(b, mailbox + 0x08, arg1);
	if (!ret)
		ret = mb86_write32(b, mailbox + 0x0c, arg2);
	if (!ret)
		ret = mb86_write32(b, mailbox + 0x20, 0xffffffffu);
	if (!ret)
		ret = mb86_write32(b, mailbox + 0x00, op);
	if (ret)
		return ret;
	/* 起動の書き込み (データは使われない)。本体は処理を終えてからこの要求へ応答する。
	 * 待ちの上限が大きい PUMP では処理が長くなるので、期限は XZ 系と同じ 5000 ミリ秒。 */
	ret = b->ops->control(b->priv, 0x40, MB86_TORNE_TRIGGER_VALUE, (u16)MB86_TORNE_TRIGGER_ADDRESS,
			      trigger, sizeof(trigger), 5000);
	if (ret < 0)
		return ret;
	if (ret != (int)sizeof(trigger))
		return -EIO;
	ret = mb86_read(b, mailbox + 0x20, reply, sizeof(reply));
	if (ret)
		return ret;
	if (result)
		*result = get_be32(reply);
	if (resp1)
		*resp1 = get_be32(reply + 4);
	if (resp2)
		*resp2 = get_be32(reply + 8);
	if (result && *result == 0xffffffffu) {
		b->ops->log(b->priv, MB86_LOG_ERR, "mb86 torne: body did not answer (op=%u)", op);
		return -EIO;
	}
	if (word_count) {
		unsigned int i;

		ret = mb86_read(b, mailbox + 0x40, wbuf, word_count * 4);
		if (ret)
			return ret;
		for (i = 0; i < word_count; i++)
			words[i] = get_be32(wbuf + i * 4);
	}
	return 0;
}

int mb86_torne_read_words(struct mb86_bridge *b, u32 cpu_address, u32 *words, unsigned int count)
{
	u32 result = 0;
	int ret;

	if (!count || count > MB86_TORNE_READ_MAX_WORDS)
		return -EINVAL;
	ret = mb86_torne_run_op(b, MB86_TORNE_OP_READ, cpu_address, count, 0, &result, NULL, NULL, words, count);
	if (ret)
		return ret;
	return result == 0 ? 0 : -EIO;
}

int mb86_torne_read_word(struct mb86_bridge *b, u32 cpu_address, u32 *value)
{
	return mb86_torne_read_words(b, cpu_address, value, 1);
}

int mb86_torne_ping(struct mb86_bridge *b)
{
	u32 value = 0;
	int ret;

	/* チップ窓の先頭の語 ('MB8A') を READ で読む。窓アドレスは CPU アドレスへ変換して渡す */
	ret = mb86_torne_read_word(b, mb86_cpu_addr_for_window(mb86_torne_target.chip_address), &value);
	if (ret)
		return ret;
	if (value != 0x4d423841u) {	/* 'MB8A' */
		b->ops->log(b->priv, MB86_LOG_ERR, "mb86 torne: PING substitute differs (%08x)", value);
		return -EIO;
	}
	return 0;
}

int mb86_torne_write_word(struct mb86_bridge *b, u32 cpu_address, u32 value)
{
	u32 result = 0, back = 0;
	int ret;

	ret = mb86_torne_run_op(b, MB86_TORNE_OP_WRITE, cpu_address, value, 0, &result, &back, NULL, NULL, 0);
	if (ret)
		return ret;
	if (result != 0)
		return -EIO;
	return back == value ? 0 : -EIO;
}

int mb86_torne_pump(struct mb86_bridge *b, u32 units, u32 wait_limit, u32 ring_pos_cpu, u32 *sent, u32 *next_pos)
{
	u32 result = 0, s = 0, n = 0;
	int ret;

	if (!units)
		return -EINVAL;
	ret = mb86_torne_run_op(b, MB86_TORNE_OP_PUMP, units, wait_limit, ring_pos_cpu, &result, &s, &n, NULL, 0);
	if (ret)
		return ret;
	if (sent)
		*sent = s;
	if (next_pos)
		*next_pos = n;
	if (result != 0 || s != units) {
		b->ops->log(b->priv, MB86_LOG_ERR, "mb86 torne: PUMP failed (result=%u sent=%u of %u)", result, s, units);
		return result == 1 ? -ETIMEDOUT : -EIO;
	}
	return 0;
}
