// SPDX-License-Identifier: GPL-2.0-only
/*
 * MB86 系: 機材内プログラム (boot0 の hook から動く) の導入、復元、パケット交換。
 *
 * 導入と復元の順序は recmb86 の flow (gateway 設計解析 §4.5) と同じ:
 * 原状保存 → body 書き込みと読み戻し → hook 導入。復元は hook を先に戻してから body を戻す
 * (hook を残したまま body を消すと、次の転送で壊れた命令を実行するため)。
 * FZ の hook 導入は、設置途中の IN 転送が半端な hook に当たらないように、末尾側から 4 バイト単位で書く。
 */
#include "mb86_core.h"

static void put_be32(u8 *p, u32 v)
{
	p[0] = (u8)(v >> 24);
	p[1] = (u8)(v >> 16);
	p[2] = (u8)(v >> 8);
	p[3] = (u8)v;
}

static int target_valid(const struct mb86_target *t)
{
	/* 署名は任意 (DT295 系は照合しないので、signature と signature_len は両方 0 でよい) */
	return t && t->chip_expect && t->chip_expect_len && (!t->signature_len || t->signature) &&
		t->hook_original && t->hook_patch && t->hook_len && t->hook_len <= MB86_HOOK_SAVE_MAX &&
		!(t->hook_len % 4) && t->body && t->body_len && !(t->body_len % 4) &&
		t->body_save_len >= t->body_len && t->body_save_len <= MB86_BODY_SAVE_MAX;
}

int mb86_check_fresh(struct mb86_bridge *b, const struct mb86_target *target)
{
	u8 chip[16], signature[16], hook[MB86_HOOK_SAVE_MAX];
	u16 state = 0;
	int ret;

	if (!target_valid(target) || target->chip_expect_len > sizeof(chip) || target->signature_len > sizeof(signature))
		return -EINVAL;
	/* 識別: 版の違う boot0 へ hook を書くと機材が止まるおそれがあるので、全て確かめてから何かを書く。 */
	ret = mb86_read(b, target->chip_address, chip, target->chip_expect_len);
	if (ret)
		return ret;
	if (memcmp(chip, target->chip_expect, target->chip_expect_len)) {
		b->ops->log(b->priv, MB86_LOG_ERR, "mb86 %s: chip window differs; nothing written", target->name);
		return -ENODEV;
	}
	if (target->signature_len) {
		ret = mb86_read(b, target->signature_address, signature, target->signature_len);
		if (ret)
			return ret;
		if (memcmp(signature, target->signature, target->signature_len)) {
			b->ops->log(b->priv, MB86_LOG_ERR, "mb86 %s: boot0 signature differs (another revision?); nothing written", target->name);
			return -ENODEV;
		}
	}
	/* 起動直後の確認: STATE が 0、hook が元の値。違えば、他の使い手が触った後なので、挿し直しを促す。 */
	ret = mb86_read16(b, target->state_address, &state);
	if (!ret)
		ret = mb86_read(b, target->hook_address, hook, target->hook_len);
	if (ret)
		return ret;
	if (state || memcmp(hook, target->hook_original, target->hook_len)) {
		b->ops->log(b->priv, MB86_LOG_ERR, "mb86 %s: not in the fresh boot0 state; replug the device", target->name);
		return -EBUSY;
	}
	return 0;
}

/* hook へバイト列を書く。順序は記述子の hook_write に従う (導入用)。 */
static int hook_write_patch(struct mb86_bridge *b, const struct mb86_target *target, const u8 *bytes)
{
	int ret = 0, off;

	switch (target->hook_write) {
	case MB86_HOOK_SINGLE:
		/* hook が短い系統 (DT295 は 8 バイト) は、1 回の転送で書くことが実証されている */
		return mb86_write_once(b, target->hook_address, bytes, target->hook_len);
	case MB86_HOOK_FRONT_FIRST:
		/* 先頭側から 4 バイト単位 (XZ 系。hook が次の書き込み要求自身の経路にあるための順序) */
		for (off = 0; !ret && off < (int)target->hook_len; off += 4)
			ret = mb86_write(b, target->hook_address + (u32)off, bytes + off, 4);
		return ret;
	default: /* MB86_HOOK_TAIL_FIRST */
		/* 末尾側から 4 バイト単位 (設置途中の IN 転送が半端な hook に当たらないための順序) */
		for (off = (int)target->hook_len - 4; !ret && off >= 0; off -= 4)
			ret = mb86_write(b, target->hook_address + (u32)off, bytes + off, 4);
		return ret;
	}
}

/* hook を元の値へ戻す。導入と逆の順序で書く (FZ は先頭側から一括。recmb86 の RestoreHook と同じ)。 */
static int hook_restore(struct mb86_bridge *b, const struct mb86_target *target, const u8 *original)
{
	int ret = 0, off;

	switch (target->hook_write) {
	case MB86_HOOK_SINGLE:
		return mb86_write_once(b, target->hook_address, original, target->hook_len);
	case MB86_HOOK_FRONT_FIRST:
		/* 導入 (先頭側から) の逆: 末尾側から 4 バイト単位 */
		for (off = (int)target->hook_len - 4; !ret && off >= 0; off -= 4)
			ret = mb86_write(b, target->hook_address + (u32)off, original + off, 4);
		return ret;
	default: /* MB86_HOOK_TAIL_FIRST */
		return mb86_write(b, target->hook_address, original, target->hook_len);
	}
}

int mb86_prog_install(struct mb86_bridge *b, const struct mb86_target *target)
{
	u8 back[MB86_BODY_SAVE_MAX], hook[MB86_HOOK_SAVE_MAX];
	int ret;

	if (b->program_installed)
		return -EALREADY;
	if (!target_valid(target))
		return -EINVAL;
	ret = mb86_read(b, target->hook_address, b->saved_hook, target->hook_len);
	if (!ret)
		ret = mb86_read(b, target->body_address, b->saved_body, target->body_save_len);
	if (ret)
		return ret;
	if (memcmp(b->saved_hook, target->hook_original, target->hook_len))
		return -EBUSY;
	ret = mb86_write(b, target->body_address, target->body, target->body_len);
	if (!ret)
		ret = mb86_read(b, target->body_address, back, target->body_len);
	if (!ret && memcmp(back, target->body, target->body_len))
		ret = -EIO;
	if (ret)
		goto restore_body;
	if (target->mailbox_address) {
		/* 郵便受け方式 (XZ 系): hook を書く前に、郵便受けの初期値を置く */
		ret = mb86_write32(b, target->mailbox_address, 0);
		if (!ret)
			ret = mb86_write32(b, target->mailbox_address + 0x10, target->mailbox_ring_base);
		if (!ret)
			ret = mb86_write32(b, target->mailbox_address + 0x14,
					   target->mailbox_ring_base + target->mailbox_ring_size);
	}
	if (!ret)
		ret = hook_write_patch(b, target, target->hook_patch);
	if (!ret)
		ret = mb86_read(b, target->hook_address, hook, target->hook_len);
	if (!ret && memcmp(hook, target->hook_patch, target->hook_len))
		ret = -EIO;
	if (ret) {
		/* hook を書いた可能性があるので、先に元へ戻す */
		int restore_ret = hook_restore(b, target, b->saved_hook);

		if (restore_ret) {
			/* hook が残ったまま本体を書き戻すと、hook の飛び先が消える。
			 * 本体はそのまま残し、失敗を返す (機材の挿し直しが必要)。 */
			b->ops->log(b->priv, MB86_LOG_ERR,
				    "mb86 %s: could not restore the boot0 hook (%d); replug the device",
				    target->name, restore_ret);
			return restore_ret;
		}
		goto restore_body;
	}
	b->target = target;
	b->program_installed = true;
	b->seq = 0;
	return 0;

restore_body:
	mb86_write(b, target->body_address, b->saved_body, target->body_save_len);
	return ret;
}

int mb86_prog_remove(struct mb86_bridge *b)
{
	const struct mb86_target *target = b->target;
	u8 hook[MB86_HOOK_SAVE_MAX], body[MB86_BODY_SAVE_MAX];
	int ret;

	/* 導入していないとき、saved_body は空なので、本体の領域へ書き戻すと 0 で潰してしまう */
	if (!b->program_installed || !target)
		return 0;
	ret = hook_restore(b, target, b->saved_hook);
	if (!ret)
		ret = mb86_read(b, target->hook_address, hook, target->hook_len);
	if (!ret && memcmp(hook, target->hook_original, target->hook_len))
		ret = -EIO;
	if (ret) {
		/* 機材が取り外されたとき (-ENODEV) は、元へ戻せないのが当然なので、記録しない */
		if (ret != -ENODEV)
			b->ops->log(b->priv, MB86_LOG_ERR, "mb86 %s: could not restore the boot0 hook (%d); replug the device", target->name, ret);
		return ret;
	}
	ret = mb86_write(b, target->body_address, b->saved_body, target->body_save_len);
	if (!ret)
		ret = mb86_read(b, target->body_address, body, target->body_save_len);
	if (!ret && memcmp(body, b->saved_body, target->body_save_len))
		ret = -EIO;
	if (!ret) {
		/* 本体の書き戻しまで終えた時点で導入を解く。途中で失敗したら、
		 * program_installed を残し、次の remove で書き戻しをやり直せるようにする */
		b->program_installed = false;
		b->target = NULL;
	}
	return ret;
}

void mb86_build_packet(const struct mb86_target *target, u32 seq, u32 op, u32 arg0, u32 arg1, u8 packet[MB86_PACKET_SIZE])
{
	memset(packet, 0, MB86_PACKET_SIZE);
	put_be32(packet + 0, target->packet_magic);
	put_be32(packet + 4, seq);
	put_be32(packet + 8, op);
	put_be32(packet + 12, arg0);
	put_be32(packet + 16, arg1);
}

u32 mb86_packet_word(const u8 packet[MB86_PACKET_SIZE], unsigned int offset)
{
	return (u32)packet[offset] << 24 | (u32)packet[offset + 1] << 16 | (u32)packet[offset + 2] << 8 | packet[offset + 3];
}

int mb86_exchange(struct mb86_bridge *b, const u8 packet[MB86_PACKET_SIZE], u8 reply[MB86_PACKET_SIZE])
{
	const struct mb86_target *target = b->target;
	int ret = 0, off;

	if (!b->program_installed || !target)
		return -EINVAL;
	/* ops の lock があれば、組の間は他の制御転送を挟まない */
	if (b->ops->lock) {
		ret = b->ops->lock(b->priv);
		if (ret)
			return ret;
	}
	if (target->exchange_marker) {
		/* マーカ付き OUT で 64 バイトを 1 回で書く (その転送がディスパッチの合図)。組の間に他の制御転送を挟まない。 */
		u8 tmp[MB86_PACKET_SIZE];

		memcpy(tmp, packet, sizeof(tmp));
		ret = b->ops->control(b->priv, 0x40, target->exchange_marker, (u16)target->staging_address, tmp, MB86_PACKET_SIZE, 2000);
		if (ret >= 0 && ret != (int)MB86_PACKET_SIZE)
			ret = -EIO;
		if (ret >= 0)
			ret = mb86_read(b, target->staging_address, reply, MB86_PACKET_SIZE);
	} else {
		/* 語順を逆に書く (magic が最後に届く)。対象アドレス = staging の IN 読みがディスパッチの合図。 */
		for (off = (int)MB86_PACKET_SIZE - 4; !ret && off >= 0; off -= 4)
			ret = mb86_write(b, target->staging_address + (u32)off, packet + off, 4);
		if (!ret)
			ret = mb86_read(b, target->staging_address, reply, MB86_PACKET_SIZE);
	}
	if (b->ops->lock)
		b->ops->unlock(b->priv);
	return ret < 0 ? ret : 0;
}

int mb86_ping(struct mb86_bridge *b)
{
	u8 packet[MB86_PACKET_SIZE], reply[MB86_PACKET_SIZE];
	int ret;

	if (!b->program_installed || !b->target)
		return -EINVAL;
	mb86_build_packet(b->target, ++b->seq, MB86_OP_PING, 0, 0, packet);
	ret = mb86_exchange(b, packet, reply);
	if (ret)
		return ret;
	if (mb86_packet_word(reply, 8) != MB86_STATUS_OK || mb86_packet_word(reply, 12) != 1 || mb86_packet_word(reply, 20) != 1) {
		b->ops->log(b->priv, MB86_LOG_ERR, "mb86 %s: PING reply differs (status=%u)", b->target->name, mb86_packet_word(reply, 8));
		return -EIO;
	}
	return 0;
}

int mb86_pump(struct mb86_bridge *b, u32 units, u32 wait_limit, u32 ring_pos_cpu, u32 *sent, u32 *next_pos)
{
	u8 packet[MB86_PACKET_SIZE], reply[MB86_PACKET_SIZE];
	u32 status;
	int ret;

	if (!b->program_installed || !b->target || !units)
		return -EINVAL;
	mb86_build_packet(b->target, ++b->seq, MB86_OP_PUMP, units, wait_limit, packet);
	/* PUMP の引数は +20 が読み出し位置 (mb86_build_packet の arg には無い位置なので、ここで入れる) */
	put_be32(packet + 20, ring_pos_cpu);
	ret = mb86_exchange(b, packet, reply);
	if (ret)
		return ret;
	status = mb86_packet_word(reply, 8);
	if (sent)
		*sent = mb86_packet_word(reply, 12);
	if (next_pos)
		*next_pos = mb86_packet_word(reply, 16);
	if (status != MB86_STATUS_OK || (sent && *sent != units)) {
		b->ops->log(b->priv, MB86_LOG_ERR, "mb86 %s: PUMP failed (status=%u sent=%u of %u)", b->target->name, status,
			    sent ? *sent : 0, units);
		return status == 1 ? -ETIMEDOUT : -EIO;
	}
	return 0;
}

int mb86_peek(struct mb86_bridge *b, u32 cpu_address, u32 *value)
{
	u8 packet[MB86_PACKET_SIZE], reply[MB86_PACKET_SIZE];
	int ret;

	if (!b->program_installed || !b->target)
		return -EINVAL;
	mb86_build_packet(b->target, ++b->seq, MB86_OP_PEEK, cpu_address, 0, packet);
	ret = mb86_exchange(b, packet, reply);
	if (ret)
		return ret;
	if (mb86_packet_word(reply, 8) != MB86_STATUS_OK)
		return -EIO;
	*value = mb86_packet_word(reply, 24);
	return 0;
}
