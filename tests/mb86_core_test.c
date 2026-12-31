/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MB86 共通層 (driver/common/mb86) の自動試験。対象記述子は FZ。
 *
 * 機材を模擬する: ベンダー要求 0xBC のメモリ (16 MiB)、SoC の I2C コントローラ (復調器 0x18 だけが ACK を返す)、
 * hook から動く機材内プログラムのパケット処理 (PING / PEEK / 未知の操作。PUMP の bulk 送出は模擬しない)。
 * 確認するのは、起動直後の識別 (別の版や使用済みの機材には何も書かない)、書き込みが 1 回 4 バイト・読み出しが
 * 64 バイトを超えないこと (マスク付き書き込みの 8 バイトは除く)、hook の導入 (末尾側から) と復元の順序、
 * パケットの語順を逆にした書き込みと応答、I2C の通信と失敗、カードの検出と電源列、失敗の注入。
 * 実機の代用ではない (値の出どころは recmb86 の FZ 実機確認)。
 *
 * build: gcc -Wall -Wextra -fsanitize=address,undefined -I driver/common/mb86 tests/mb86_core_test.c \
 *            driver/common/mb86/mb86_{link,program,card,i2c}.c driver/common/mb86/fz_{target,board,frontend}.c driver/common/mb86/dt295_{target,board,frontend}.c -o mb86_core_test
 */
#include "mb86_core.h"
#include "mb86_card.h"
#include "dt295_board.h"
#include "dt295_frontend.h"
#include "dt295_target.h"
#include "dt295_program_gen.h"
#include "xz_target.h"
#include "xz_program_gen.h"
#include "xz_fe_tables_gen.h"
#include "xz_mailbox.h"
#include "xz_board.h"
#include "xz_frontend.h"
#include "torne_target.h"
#include "torne_program_gen.h"
#include "torne_mailbox.h"
#include "torne_board.h"
#include "torne_frontend.h"
#include "fz_board.h"
#include "fz_target.h"
#include "fz_board.h"
#include "fz_frontend.h"
#include "fz_program_gen.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HOOK 0xe9a74u
#define BODY 0xeb000u
#define STAGING 0xc4614u
#define SIGNATURE 0xe9ce8u
#define I2C_STATUS 0xfd8fe0u
#define I2C_CONTROL 0xfd8fe4u
#define I2C_DATA 0xfd8ff0u
#define CARD_IRQ 0xfea01cu
#define CARD_LINES 0xfea004u

static int checks, fails;

#define CHECK(c)                                                                  \
	do {                                                                      \
		checks++;                                                         \
		if (!(c)) {                                                       \
			fails++;                                                  \
			printf("FAIL %s:%d: %s\n", __func__, __LINE__, #c);       \
		}                                                                 \
	} while (0)

/* ---- 模擬機材 ---- */

struct write_rec {
	u32 address;
	u32 value;
	u16 len;
};

struct xfer {
	u8 address;
	u8 w[48];
	unsigned int wlen, rlen;
};

#define MAX_WRITES 8192
#define MAX_XFERS 128

static struct {
	u8 mem[0x1000000];
	struct write_rec writes[MAX_WRITES];
	unsigned int nwrites;
	unsigned int calls, fail_at;
	int fail_ret;
	int dead;
	unsigned int violations;	/* 読み 64 バイト超、書き 4 バイト超 (マスク付き 8 バイトは除く) */
	int drop_hook, drop_body, drop_block;
	int fail_hook;	/* hook への書き込みが転送エラーになる */
	int scribble;
	u64 now;
	unsigned int slept;
	unsigned int error_logs;
	int phase, nack_all, no_done;
	u8 cur_addr;
	struct xfer cur, xfers[MAX_XFERS];
	unsigned int nxfers;
	u8 status_reg, data_reg;
	u8 demod[256];
	u8 ptr;
	u32 pump_status;	/* PUMP の応答の状態 (0 = 成功) */
	u32 pump_lost;		/* PUMP の応答の送出数を、要求より減らす数 */
} M;

static u32 be32(const u8 *p)
{
	return (u32)p[0] << 24 | (u32)p[1] << 16 | (u32)p[2] << 8 | p[3];
}

static void put32(u8 *p, u32 v)
{
	p[0] = (u8)(v >> 24);
	p[1] = (u8)(v >> 16);
	p[2] = (u8)(v >> 8);
	p[3] = (u8)v;
}

static u32 rd32(u32 a) { return be32(M.mem + a); }
static void wr32(u32 a, u32 v) { put32(M.mem + a, v); }

static void i2c_finish(void)
{
	if (M.phase && M.nxfers < MAX_XFERS)
		M.xfers[M.nxfers++] = M.cur;
	M.phase = 0;
}

static void i2c_control(u8 c)
{
	M.status_reg = 0;
	if (c == 0x42) {
		i2c_finish();
		return;
	}
	if (M.phase == 0 || (M.phase == 1 && c == 0x72)) {
		u8 byte = M.data_reg;

		if (M.phase == 0) {
			memset(&M.cur, 0, sizeof(M.cur));
			M.cur.address = byte >> 1;
		}
		if (M.nack_all || M.cur.address != 0x18) {
			M.status_reg = 0x10;
			M.phase = 1;
			return;
		}
		M.phase = (byte & 1) ? 2 : 1;
		return;
	}
	if (M.phase == 1) {
		if (M.cur.wlen < sizeof(M.cur.w))
			M.cur.w[M.cur.wlen] = M.data_reg;
		M.cur.wlen++;
		if (M.cur.wlen == 1)
			M.ptr = M.data_reg;
		return;
	}
	M.data_reg = M.demod[M.ptr++];
	M.cur.rlen++;
}

/* 機材内プログラムの代行: staging の IN 読みで、hook が入っているときだけパケットを処理する */
static void dispatch(void)
{
	u32 op;

	if (memcmp(M.mem + HOOK, mb86_fz_target.hook_patch, mb86_fz_target.hook_len))
		return;
	if (rd32(STAGING) != 0x465a3836u)
		return;
	op = rd32(STAGING + 8);
	if (op == MB86_OP_PING) {
		wr32(STAGING + 8, 0);
		wr32(STAGING + 12, 1);
		wr32(STAGING + 20, 1);
	} else if (op == MB86_OP_PEEK) {
		u32 addr = rd32(STAGING + 12);

		wr32(STAGING + 24, addr < 0x1000000u - 3 ? rd32(addr) : 0);
		wr32(STAGING + 8, 0);
	} else if (op == MB86_OP_PUMP) {
		wr32(STAGING + 16, rd32(STAGING + 20));	/* 次の読み出し位置はそのまま */
		wr32(STAGING + 12, rd32(STAGING + 12) - M.pump_lost);
		wr32(STAGING + 8, M.pump_status);
	} else {
		wr32(STAGING + 8, MB86_STATUS_INVALID);
	}
}

static int mock_control(void *priv, u8 request_type, u16 value, u16 index, void *buf, u16 len, unsigned int timeout_ms)
{
	u32 address = ((u32)(value & 0xff00u) << 8) | index;
	u8 *p = buf;
	unsigned int i;

	(void)priv;
	(void)timeout_ms;
	M.calls++;
	if (M.dead)
		return -ENODEV;
	if (M.fail_at && M.calls == M.fail_at) {
		M.fail_at = 0;
		return M.fail_ret;
	}
	if (M.fail_hook && request_type == 0x40 && address >= HOOK && address < HOOK + mb86_fz_target.hook_len)
		return -EIO;
	if (request_type == 0xc0) {
		if (len > 64)
			M.violations++;
		if (address == STAGING && len == 64)
			dispatch();
		for (i = 0; i < len; ++i) {
			u32 a = address + i;

			if (a >= 0xfd8fe0u && a < 0xfd9000u) {
				u32 word = 0;

				if ((a & ~3u) == I2C_CONTROL)
					word = M.no_done ? 0 : 1;
				else if ((a & ~3u) == I2C_STATUS)
					word = M.status_reg;
				else if ((a & ~3u) == I2C_DATA)
					word = M.data_reg;
				p[i] = (u8)(word >> (8 * (3 - (a & 3u))));
			} else {
				p[i] = M.mem[a];
			}
		}
		return len;
	}
	/* マスク付き書き込み (wValue の最下位ビット 1、8 バイト) */
	if ((value & 1) && len == 8) {
		u32 val = be32(p), mask = be32(p + 4);

		if (M.nwrites < MAX_WRITES) {
			M.writes[M.nwrites].address = address;
			M.writes[M.nwrites].value = val;
			M.writes[M.nwrites].len = len;
			M.nwrites++;
		}
		wr32(address, (rd32(address) & ~mask) | (val & mask));
		return len;
	}
	if (len > 4)
		M.violations++;
	if (M.nwrites < MAX_WRITES) {
		M.writes[M.nwrites].address = address;
		M.writes[M.nwrites].value = len >= 4 ? be32(p) : 0;
		M.writes[M.nwrites].len = len;
		M.nwrites++;
	}
	if (len == 4 && address == I2C_CONTROL) {
		i2c_control(p[3]);
		return len;
	}
	if (len == 4 && address == I2C_DATA) {
		M.data_reg = p[3];
		return len;
	}
	for (i = 0; i < len; ++i) {
		u32 a = address + i;

		if ((M.drop_hook && a >= HOOK && a < HOOK + mb86_fz_target.hook_len) ||
		    (M.drop_body && a >= BODY && a < BODY + MB86_FZ_PROGRAM_BYTES) ||
		    (M.drop_block && a >= 0xd00000u && a < 0xd03000u))
			continue;
		M.mem[a] = p[i];
	}
	if (M.scribble)
		memset(p, 0xaa, len);
	return len;
}

static void mock_msleep(void *priv, unsigned int ms)
{
	(void)priv;
	M.now += ms;
	M.slept += ms;
}

static u64 mock_now(void *priv)
{
	(void)priv;
	return M.now++;
}

static void mock_log(void *priv, int level, const char *fmt, ...)
{
	(void)priv;
	(void)fmt;
	if (level == MB86_LOG_ERR)
		M.error_logs++;
}

static const struct mb86_ops ops = { mock_control, mock_msleep, mock_now, mock_log, NULL, NULL };

static struct mb86_bridge bridge;

/* 起動直後の機材。 */
static void fresh(void)
{
	memset(&M, 0, sizeof(M));
	memcpy(M.mem + 0x80000, "MB8AC018", 8);
	memcpy(M.mem + SIGNATURE, mb86_fz_target.signature, mb86_fz_target.signature_len);
	memcpy(M.mem + HOOK, mb86_fz_target.hook_original, mb86_fz_target.hook_len);
	mb86_bridge_init(&bridge, &ops, NULL);
}

static int first_write(u32 address)
{
	unsigned int i;

	for (i = 0; i < M.nwrites; ++i)
		if (M.writes[i].address == address)
			return (int)i;
	return -1;
}

/* ---- 試験 ---- */

static void test_link(void)
{
	u8 buf[200], expect[200];
	unsigned int i;
	u32 v;

	fresh();
	for (i = 0; i < sizeof(expect); ++i)
		M.mem[0x10000 + i] = expect[i] = (u8)(i * 7 + 1);
	CHECK(mb86_read(&bridge, 0x10000, buf, 200) == 0 && !memcmp(buf, expect, 200));
	CHECK(M.calls == 4 && M.violations == 0);	/* 64 + 64 + 64 + 8 */
	M.calls = 0;
	CHECK(mb86_write(&bridge, 0x20000, expect, 10) == 0 && !memcmp(M.mem + 0x20000, expect, 10));
	CHECK(M.calls == 3 && M.violations == 0);
	CHECK(M.writes[0].len == 4 && M.writes[2].len == 2 && M.writes[2].address == 0x20008);
	CHECK(mb86_read32(&bridge, 0x80000, &v) == 0 && v == 0x4d423841u);	/* "MB8A" */
	{
		static const u8 readonly[10] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 };
		u8 copy[10];

		memcpy(copy, readonly, sizeof(copy));
		M.scribble = 1;
		CHECK(mb86_write(&bridge, 0x30000, copy, 10) == 0);
		M.scribble = 0;
		CHECK(!memcmp(copy, readonly, sizeof(copy)));
		CHECK(!memcmp(M.mem + 0x30000, readonly, sizeof(readonly)));
	}
	/* マスク付き書き込み: 立てたビットだけが変わる */
	wr32(0xfd8010, 0xffff0000u);
	CHECK(mb86_write_masked32(&bridge, 0xfd8010, 0x10, 0x10) == 0 && rd32(0xfd8010) == 0xffff0010u);
	CHECK(mb86_write_masked32(&bridge, 0xfd8010, 0, 0x10) == 0 && rd32(0xfd8010) == 0xffff0000u);
	CHECK(M.violations == 0);
	/* 窓 -> CPU の変換 */
	CHECK(mb86_cpu_addr_for_window(0x82008) == 0xf02008u);
	CHECK(mb86_cpu_addr_for_window(0x80000) == 0xf00000u);
	CHECK(mb86_cpu_addr_for_window(0xa0000) == 0xa0000u);
	CHECK(mb86_cpu_addr_for_window(0xc4614) == 0xc4614u);
	/* 範囲外と空 */
	CHECK(mb86_read(&bridge, 0x1000000, buf, 4) == -EINVAL);
	CHECK(mb86_read(&bridge, 0xfffffe, buf, 4) == -EINVAL);
	CHECK(mb86_write(&bridge, 0x10000, expect, 0) == -EINVAL);
	CHECK(mb86_write_masked32(&bridge, 0xfffffe, 0, 0) == -EINVAL);
	/* 失敗の注入と取り外し */
	M.calls = 0;
	M.fail_at = 2;
	M.fail_ret = -ETIMEDOUT;
	CHECK(mb86_read(&bridge, 0x10000, buf, 200) == -ETIMEDOUT);
	M.dead = 1;
	CHECK(mb86_read32(&bridge, 0x80000, &v) == -ENODEV);
}

static void test_check_fresh(void)
{
	fresh();
	CHECK(mb86_check_fresh(&bridge, &mb86_fz_target) == 0 && M.nwrites == 0);
	/* チップ窓の違い: 何も書かない */
	fresh();
	M.mem[0x80000] ^= 1;
	CHECK(mb86_check_fresh(&bridge, &mb86_fz_target) == -ENODEV && M.nwrites == 0 && M.error_logs == 1);
	/* 署名の違い (別の版) */
	fresh();
	M.mem[SIGNATURE] ^= 1;
	CHECK(mb86_check_fresh(&bridge, &mb86_fz_target) == -ENODEV && M.nwrites == 0);
	/* 起動直後でない: STATE と hook */
	fresh();
	M.mem[0x82008] = 0;
	M.mem[0x82009] = 1;	/* STATE (上位 16 ビット) が 0 でない */
	CHECK(mb86_check_fresh(&bridge, &mb86_fz_target) == -EBUSY && M.nwrites == 0);
	fresh();
	M.mem[HOOK] ^= 0xff;
	CHECK(mb86_check_fresh(&bridge, &mb86_fz_target) == -EBUSY && M.nwrites == 0);
	fresh();
	M.dead = 1;
	CHECK(mb86_check_fresh(&bridge, &mb86_fz_target) == -ENODEV);
}

static void test_program(void)
{
	u8 body_before[MB86_FZ_PROGRAM_BYTES];
	unsigned int i;

	/* 記述子の整合: body は生成ヘッダのバイト列、hook パッチはスタブ + NOP 埋め */
	CHECK(mb86_fz_target.body_len == MB86_FZ_PROGRAM_BYTES && MB86_FZ_PROGRAM_BYTES == 464);
	CHECK(mb86_fz_target.hook_len == 44 && mb86_fz_target.hook_patch[0] == mb86_fz_stub[0] &&
	      mb86_fz_target.hook_patch[6] == 0x9f && mb86_fz_target.hook_patch[7] == 0xa0);

	/* 導入: 本体 -> hook (末尾側から) */
	fresh();
	for (i = 0; i < sizeof(body_before); ++i)
		M.mem[BODY + i] = body_before[i] = (u8)(0x55 + i);
	CHECK(mb86_prog_install(&bridge, &mb86_fz_target) == 0 && bridge.program_installed);
	CHECK(!memcmp(M.mem + BODY, mb86_fz_program, MB86_FZ_PROGRAM_BYTES));
	CHECK(!memcmp(M.mem + HOOK, mb86_fz_target.hook_patch, 44));
	CHECK(first_write(BODY) >= 0 && first_write(BODY) < first_write(HOOK + 40));
	CHECK(first_write(HOOK + 40) >= 0 && first_write(HOOK + 40) < first_write(HOOK));	/* 末尾側から */
	CHECK(M.violations == 0);
	CHECK(mb86_prog_install(&bridge, &mb86_fz_target) == -EALREADY);

	/* 復元: hook (先頭側から) -> 本体 */
	M.nwrites = 0;
	CHECK(mb86_prog_remove(&bridge) == 0 && !bridge.program_installed);
	CHECK(!memcmp(M.mem + HOOK, mb86_fz_target.hook_original, 44));
	CHECK(first_write(HOOK) >= 0 && first_write(HOOK) < first_write(BODY));
	CHECK(!memcmp(M.mem + BODY, body_before, sizeof(body_before)));
	M.nwrites = 0;
	CHECK(mb86_prog_remove(&bridge) == 0 && M.nwrites == 0);

	/* hook が元の値でない: 何も書かない */
	fresh();
	M.mem[HOOK + 2] ^= 1;
	CHECK(mb86_prog_install(&bridge, &mb86_fz_target) == -EBUSY && M.nwrites == 0 && !bridge.program_installed);

	/* 本体が保持されない: -EIO で hook に触れない */
	fresh();
	M.drop_body = 1;
	CHECK(mb86_prog_install(&bridge, &mb86_fz_target) == -EIO && first_write(HOOK) < 0 && !bridge.program_installed);

	/* hook が保持されない: -EIO で元へ戻る */
	fresh();
	M.drop_hook = 1;
	for (i = 0; i < sizeof(body_before); ++i)
		M.mem[BODY + i] = body_before[i] = (u8)(i * 3);
	CHECK(mb86_prog_install(&bridge, &mb86_fz_target) == -EIO && !bridge.program_installed);
	CHECK(!memcmp(M.mem + HOOK, mb86_fz_target.hook_original, 44) && !memcmp(M.mem + BODY, body_before, sizeof(body_before)));

	/* hook の書き込みが転送エラーになる: 導入は失敗し、復元もできないので本体は書き戻されない
	 * (本体を書き戻すと、残った hook の飛び先が消える) */
	fresh();
	M.fail_hook = 1;
	for (i = 0; i < sizeof(body_before); ++i)
		M.mem[BODY + i] = body_before[i] = (u8)(i * 7);
	CHECK(mb86_prog_install(&bridge, &mb86_fz_target) == -EIO && !bridge.program_installed);
	CHECK(!memcmp(M.mem + BODY, mb86_fz_program, MB86_FZ_PROGRAM_BYTES));
	CHECK(M.error_logs >= 1);

	/* 導入のどの制御転送が失敗しても、導入済みにならず元に戻る */
	{
		unsigned int total, at;

		fresh();
		CHECK(mb86_prog_install(&bridge, &mb86_fz_target) == 0);
		total = M.calls;
		for (at = 1; at <= total; ++at) {
			fresh();
			for (i = 0; i < sizeof(body_before); ++i)
				M.mem[BODY + i] = body_before[i] = (u8)(i + 9);
			M.fail_at = at;
			M.fail_ret = -EIO;
			CHECK(mb86_prog_install(&bridge, &mb86_fz_target) == -EIO);
			CHECK(!bridge.program_installed);
			CHECK(!memcmp(M.mem + HOOK, mb86_fz_target.hook_original, 44));
			CHECK(!memcmp(M.mem + BODY, body_before, sizeof(body_before)));
		}
	}

	/* 復元の失敗: 導入済みのまま (再試行できる) */
	fresh();
	CHECK(mb86_prog_install(&bridge, &mb86_fz_target) == 0);
	M.dead = 1;
	CHECK(mb86_prog_remove(&bridge) == -ENODEV && bridge.program_installed && M.error_logs == 0);
	M.dead = 0;
	M.drop_hook = 1;
	CHECK(mb86_prog_remove(&bridge) == -EIO && bridge.program_installed && M.error_logs == 1);
	M.drop_hook = 0;
	CHECK(mb86_prog_remove(&bridge) == 0 && !bridge.program_installed);
}

static void test_exchange(void)
{
	u8 packet[MB86_PACKET_SIZE], reply[MB86_PACKET_SIZE];
	u32 value = 0;

	/* 導入前は拒否 */
	fresh();
	mb86_build_packet(&mb86_fz_target, 1, MB86_OP_PING, 0, 0, packet);
	CHECK(mb86_exchange(&bridge, packet, reply) == -EINVAL);
	CHECK(mb86_ping(&bridge) == -EINVAL);

	CHECK(mb86_prog_install(&bridge, &mb86_fz_target) == 0);
	/* パケットの組み立て: magic、連番、操作が big-endian で並ぶ */
	mb86_build_packet(&mb86_fz_target, 7, MB86_OP_PING, 0, 0, packet);
	CHECK(packet[0] == 'F' && packet[1] == 'Z' && packet[2] == '8' && packet[3] == '6');
	CHECK(mb86_packet_word(packet, 4) == 7 && mb86_packet_word(packet, 8) == MB86_OP_PING);

	/* PING: staging への書き込みは語順が逆 (先頭の書き込みが末尾の語、magic が最後) */
	M.nwrites = 0;
	CHECK(mb86_ping(&bridge) == 0);
	CHECK(M.writes[0].address == STAGING + 60 && M.writes[M.nwrites - 1].address == STAGING);
	CHECK(M.violations == 0);

	/* PEEK: 窓の STATE (0x82008) は CPU 0xF02008 で読む */
	wr32(0xf02008, 0x00000000u);
	wr32(0xf00000, 0x4d423841u);
	CHECK(mb86_peek(&bridge, mb86_cpu_addr_for_window(0x80000), &value) == 0 && value == 0x4d423841u);
	CHECK(mb86_peek(&bridge, mb86_cpu_addr_for_window(0x82008), &value) == 0 && value == 0);

	/* 未知の操作は状態 5 で返る (exchange 自体は成功) */
	mb86_build_packet(&mb86_fz_target, 9, 99, 0, 0, packet);
	CHECK(mb86_exchange(&bridge, packet, reply) == 0 && mb86_packet_word(reply, 8) == MB86_STATUS_INVALID);

	/* hook が外れていると、本体を通らないので PING が成立しない */
	memcpy(M.mem + HOOK, mb86_fz_target.hook_original, 44);
	CHECK(mb86_ping(&bridge) == -EIO);
}

static void test_i2c(void)
{
	u8 w[3] = { 0x11, 0x22, 0x33 }, r[4], reg = 0x80;

	fresh();
	CHECK(mb86_i2c_transfer(&bridge, 0x18, w, 3, NULL, 0) == 0);
	CHECK(M.nxfers == 1 && M.xfers[0].address == 0x18 && M.xfers[0].wlen == 3 && !memcmp(M.xfers[0].w, w, 3));
	M.demod[0x80] = 0xaa;
	M.demod[0x81] = 0xbb;
	M.nxfers = 0;
	CHECK(mb86_i2c_transfer(&bridge, 0x18, &reg, 1, r, 2) == 0);
	CHECK(r[0] == 0xaa && r[1] == 0xbb);
	CHECK(M.nxfers == 1 && M.xfers[0].wlen == 1 && M.xfers[0].rlen == 2);
	M.nxfers = 0;
	M.ptr = 0x80;
	CHECK(mb86_i2c_transfer(&bridge, 0x18, NULL, 0, r, 1) == 0 && r[0] == 0xaa);
	/* ACK なし: -ENXIO で、停止条件 (0x42) を出す */
	M.nwrites = 0;
	CHECK(mb86_i2c_transfer(&bridge, 0x60, w, 3, NULL, 0) == -ENXIO);
	CHECK(M.writes[M.nwrites - 1].address == I2C_CONTROL && (M.writes[M.nwrites - 1].value & 0xff) == 0x42);
	/* 完了しない: -ETIMEDOUT */
	M.no_done = 1;
	M.nwrites = 0;
	CHECK(mb86_i2c_transfer(&bridge, 0x18, w, 3, NULL, 0) == -ETIMEDOUT);
	CHECK(M.writes[M.nwrites - 1].address == I2C_CONTROL && (M.writes[M.nwrites - 1].value & 0xff) == 0x42);
	M.no_done = 0;
	/* バスが空かない: 期限で -ETIMEDOUT。操作の開始前なので何も送らない */
	M.status_reg = 0x80;
	M.nwrites = 0;
	CHECK(mb86_i2c_transfer(&bridge, 0x18, w, 3, NULL, 0) == -ETIMEDOUT && M.nwrites == 0);
	M.status_reg = 0;
	CHECK(mb86_i2c_transfer(&bridge, 0x18, w, 3, NULL, 0) == 0);
	CHECK(mb86_i2c_transfer(&bridge, 0x18, NULL, 0, NULL, 0) == -EINVAL);
	CHECK(mb86_i2c_transfer(&bridge, 0x18, w, 3, NULL, 38) == -EINVAL);
	M.calls = 0;
	M.fail_at = 3;
	M.fail_ret = -EPIPE;
	CHECK(mb86_i2c_transfer(&bridge, 0x18, w, 3, NULL, 0) == -EPIPE);
	CHECK(M.violations == 0);
}

static void test_card(void)
{
	bool present = false;

	fresh();
	/* 検出は IRQ bit10 単独 (端子語は読まない) */
	wr32(CARD_IRQ, 1u << 10);
	CHECK(mb86_card_detect(&bridge, &mb86_fz_target, &present) == 0 && present);
	wr32(CARD_IRQ, 0);
	CHECK(mb86_card_detect(&bridge, &mb86_fz_target, &present) == 0 && !present);
	CHECK(mb86_card_detect(&bridge, NULL, &present) == -EINVAL);

	/* 電源投入 17 段: 先頭は IRQ のクリア、最後は LINES = third|6 = 6。待ちの合計は 16*20 + 50 */
	fresh();
	wr32(CARD_LINES, 0xffffffffu);
	M.nwrites = 0;
	CHECK(mb86_card_reset(&bridge, &mb86_fz_target) == 0);
	CHECK(M.nwrites == 17);
	CHECK(M.writes[0].address == CARD_IRQ && M.writes[0].value == 0x3ff);
	CHECK(M.writes[1].address == CARD_LINES && M.writes[1].value == (0xffffffffu & ~4u));
	CHECK(M.writes[5].address == CARD_LINES && M.writes[5].value == 0);	/* third = 0 */
	CHECK(M.writes[16].address == CARD_LINES && M.writes[16].value == 6);
	CHECK(rd32(0xfea008) == 0xba7f && rd32(0xfea034) == 1);
	CHECK(M.slept == 16 * 20 + 50);
	CHECK(M.violations == 0);

	/* 電源切断 5 段 */
	M.nwrites = 0;
	CHECK(mb86_card_power_down(&bridge) == 0 && M.nwrites == 5);
	CHECK(rd32(CARD_LINES) == 8);
	/* 失敗はそのエラーで止まる */
	fresh();
	M.dead = 1;
	CHECK(mb86_card_reset(&bridge, &mb86_fz_target) == -ENODEV);
}

static void test_board(void)
{
	u32 wptr;

	/* SoC 初期化表の再生: 26 記録が順に効き、待ち (10+10+1000+10 ms) が入る */
	fresh();
	CHECK(mb86_fz_soc_replay(&bridge) == 0);
	CHECK((rd32(0xf10118) >> 16) == 0xffffu);	/* クロックのゲート全開 (上位半語) */
	CHECK((rd32(0xf10114) >> 16) == 0x8008u);
	CHECK(rd32(0xfd8010) == 0x10u);			/* type 0: 値 0x10 を OR (他のビットは元の値) */
	CHECK(rd32(0xfd80c0) == 0);			/* type 3 が 1 の後に 0 */
	CHECK(rd32(0xfd8fe8) == 0x3cu);
	/* 0xFD8FE4 は I2C の制御レジスタなので、模擬機材ではメモリではなく制御として扱われる (最後の記録の値 0x40) */
	CHECK(M.slept >= 1030 && M.violations == 0);
	/* 0xFD8010 は RMW でだけ触る: 元のビットが保たれる */
	fresh();
	wr32(0xfd8010, 0x80000000u);
	CHECK(mb86_fz_soc_replay(&bridge) == 0 && rd32(0xfd8010) == 0x80000010u);
	/* 途中の失敗はそのエラーで止まる */
	fresh();
	M.dead = 1;
	CHECK(mb86_fz_soc_replay(&bridge) == -ENODEV);

	/* 取り込み: start の設定値と順序 */
	fresh();
	CHECK(mb86_fz_cap_start(&bridge) == 0);
	CHECK(M.writes[0].address == 0xd000c4 && M.writes[0].value == 0);
	CHECK(rd32(0xd01004) == 0x04000000 && rd32(0xd0108c) == 0xffffffffu);
	CHECK(rd32(0xd02020) == MB86_FZ_RING_BASE && rd32(0xd02024) == MB86_FZ_RING_SIZE && rd32(0xd02000) == 0x03020300);
	CHECK(rd32(0xd02010) == 0);	/* start ではライタを開始しない */
	CHECK(M.writes[M.nwrites - 1].address == 0xd00004 && M.writes[M.nwrites - 1].value == 0x00043305);
	/* ゲートが開いていない (書き込みが保持されない): -EIO で設定を書かない */
	fresh();
	M.drop_block = 1;
	CHECK(mb86_fz_cap_start(&bridge) == -EIO && first_write(0xd01004) < 0);
	/* run / stop */
	fresh();
	CHECK(mb86_fz_cap_run(&bridge) == 0);
	CHECK(M.writes[M.nwrites - 1].address == 0xd02010 && M.writes[M.nwrites - 1].value == 0x02000000);
	CHECK(rd32(0xd01040) == 0x03000000);
	CHECK(mb86_fz_cap_stop(&bridge) == 0 && rd32(0xd02010) == 0x04000000 && rd32(0xd01040) == 0);
	/* 書き込み位置は折り返し、読み出し位置は 192 の倍数 */
	wr32(0xd02028, MB86_FZ_RING_SIZE + 192);
	CHECK(mb86_fz_cap_wptr(&bridge, &wptr) == 0 && wptr == 192);
	CHECK(mb86_fz_cap_set_rptr(&bridge, 960) == 0 && rd32(0xd0202c) == 960);
	CHECK(mb86_fz_cap_set_rptr(&bridge, 100) == -EINVAL);
	CHECK(mb86_fz_cap_set_rptr(&bridge, MB86_FZ_RING_SIZE) == -EINVAL);
}

static void test_frontend(void)
{
	u8 reg03 = 0;
	bool locked = false;
	u32 raw = 0, freq, divider;

	/* PLL 分周: ch27 = 557143 kHz、35657 */
	mb86_fz_pll_divider(27, &freq, &divider);
	CHECK(freq == 557143 && divider == 35657);
	mb86_fz_pll_divider(13, &freq, &divider);
	CHECK(freq == 473143 && divider == 30281);

	/* 初期化: リセット 1 + 復調器 26 + チューナー 2 = 29 回、reg03 の読みが返る */
	fresh();
	M.demod[0x03] = 0x5a;
	CHECK(mb86_fz_fe_init(&bridge, &reg03) == 0 && reg03 == 0x5a);
	CHECK(M.nxfers == 30);	/* 書き 29 + reg03 の読み 1 */
	CHECK(M.xfers[0].wlen == 3 && M.xfers[0].w[0] == 0xfe && M.xfers[0].w[2] == 0xff);
	CHECK(M.slept >= 50 + 29 * 2);
	/* ACK なしはそのエラーで止まる */
	fresh();
	M.nack_all = 1;
	CHECK(mb86_fz_fe_init(&bridge, &reg03) == -ENXIO);

	/* 選局 ch27: 書き 13 回のうち PLL の 2 バイトだけが周波数で変わる */
	fresh();
	M.demod[0x80] = 0x00;	/* r80 の 0x28 が立たないので rb0 / r96 で判定する */
	M.demod[0xb0] = 0xa9;
	M.demod[0x96] = 0xe0;
	M.demod[0x8b] = 0x01;
	M.demod[0x8c] = 0x23;
	M.demod[0x8d] = 0x45;
	CHECK(mb86_fz_fe_tune(&bridge, 27, &locked, &raw) == 0 && locked && raw == 0x012345);
	CHECK(M.xfers[7].wlen == 6 && M.xfers[7].w[2] == 0x0d && M.xfers[7].w[3] == (35657 & 0xff) &&
	      M.xfers[7].w[4] == 0x0e && M.xfers[7].w[5] == (35657 >> 8));
	/* 範囲外は何も送らない */
	fresh();
	CHECK(mb86_fz_fe_tune(&bridge, 12, &locked, &raw) == -EINVAL && M.nxfers == 0);
	CHECK(mb86_fz_fe_tune(&bridge, 53, &locked, &raw) == -EINVAL && M.nxfers == 0);
	/* ロックしない: 20 回判定して locked = false、TS 有効化まで進む */
	fresh();
	M.demod[0x80] = 0x08;	/* 0x28 のビットが立ち、0x80 が立たない = 未ロック */
	CHECK(mb86_fz_fe_tune(&bridge, 27, &locked, &raw) == 0 && !locked);
	/* 周波数での選局は ch27 の中心 (557143 kHz) と同じ列になり、中心から外れた周波数は断る */
	fresh();
	M.demod[0xb0] = 0xa9;
	M.demod[0x96] = 0xe0;
	CHECK(mb86_fz_fe_tune_freq(&bridge, 557143, &locked, &raw) == 0 && locked);
	CHECK(M.xfers[7].w[3] == (35657 & 0xff));
	fresh();
	CHECK(mb86_fz_fe_tune_freq(&bridge, 100000, &locked, &raw) == -EINVAL && M.nxfers == 0);
	CHECK(mb86_fz_fe_tune_freq(&bridge, 557143 + 6000, &locked, &raw) != -EINVAL || M.nxfers == 0);	/* 隣のチャンネルの中心は ch28 として通る */
	/* ロックの単発判定と信号の生値 */
	fresh();
	M.demod[0xb0] = 0xa9;
	M.demod[0x96] = 0xe0;
	M.demod[0x8b] = 0x02;
	M.demod[0x8c] = 0x03;
	M.demod[0x8d] = 0x04;
	CHECK(mb86_fz_fe_locked(&bridge, &locked) == 0 && locked);
	CHECK(mb86_fz_fe_signal_raw(&bridge, &raw) == 0 && raw == 0x020304);
	fresh();
	M.demod[0x80] = 0x08;
	CHECK(mb86_fz_fe_locked(&bridge, &locked) == 0 && !locked);
}

static void test_pump(void)
{
	u32 sent = 0, next = 0;

	fresh();
	CHECK(mb86_pump(&bridge, 4, 0x200000, MB86_FZ_RING_BASE, &sent, &next) == -EINVAL);
	CHECK(mb86_prog_install(&bridge, &mb86_fz_target) == 0);
	CHECK(mb86_pump(&bridge, 0, 0x200000, MB86_FZ_RING_BASE, &sent, &next) == -EINVAL);
	CHECK(mb86_pump(&bridge, 4, 0x200000, MB86_FZ_RING_BASE, &sent, &next) == 0 && sent == 4 && next == MB86_FZ_RING_BASE);
	CHECK(mb86_pump(&bridge, 16, 0x200000, MB86_FZ_RING_BASE + 512, &sent, &next) == 0 && sent == 16 &&
	      next == MB86_FZ_RING_BASE + 512);
	/* 機材内の待ちの上限 (状態 1) は -ETIMEDOUT、その他の状態と送出数の食い違いは -EIO。後の PUMP は成立する */
	M.pump_status = 1;
	CHECK(mb86_pump(&bridge, 4, 0x200000, MB86_FZ_RING_BASE, &sent, &next) == -ETIMEDOUT && M.error_logs == 1);
	M.pump_status = 2;
	CHECK(mb86_pump(&bridge, 4, 0x200000, MB86_FZ_RING_BASE, &sent, &next) == -EIO);
	M.pump_status = 0;
	M.pump_lost = 1;
	CHECK(mb86_pump(&bridge, 4, 0x200000, MB86_FZ_RING_BASE, &sent, &next) == -EIO && sent == 3);
	M.pump_lost = 0;
	CHECK(mb86_pump(&bridge, 4, 0x200000, MB86_FZ_RING_BASE, &sent, &next) == 0 && sent == 4);
	/* hook が外れていると本体を通らない (応答の状態が操作番号のまま) */
	memcpy(M.mem + HOOK, mb86_fz_target.hook_original, 44);
	CHECK(mb86_pump(&bridge, 4, 0x200000, MB86_FZ_RING_BASE, &sent, &next) == -EIO);
}

/* ---- DT295 系の模擬機材 (FZ とは別に、マーカ OUT と 1 回書きの hook を確かめる) ---- */

static struct mock_d {
	u8 mem[16 * 1024 * 1024];
	struct {
		u32 address, value;
		unsigned int len;
	} outs[512];
	unsigned int nouts;
	/* I2C コントローラの模型 (復調器 0x10 と、その中継の先のチューナー) */
	u8 i2c_data, i2c_status, demod[256], tuner[256], wbuf[8];
	unsigned int phase, wlen, ptr;
	/* 失敗の注入: fail_at 番目の制御転送が fail_ret を返す。I2C の書き込みが nack_after 件に達すると、以後 ACK を返さない */
	unsigned int calls, fail_at, nack_after;
	int fail_ret;
	/* 復調器とチューナーへ届いた書き込みの順序 */
	struct {
		u8 tuner, reg, value;
	} ev[64];
	unsigned int nev;
} D;

static void record_d(u8 tuner, u8 reg, u8 value)
{
	if (D.nev < sizeof(D.ev) / sizeof(D.ev[0])) {
		D.ev[D.nev].tuner = tuner;
		D.ev[D.nev].reg = reg;
		D.ev[D.nev].value = value;
	}
	D.nev++;
}

static void i2c_d_finish(void)
{
	if (D.wlen == 2) {
		D.demod[D.wbuf[0]] = D.wbuf[1];
		record_d(0, D.wbuf[0], D.wbuf[1]);
	} else if (D.wlen == 4 && D.wbuf[0] == 0xfe && D.wbuf[1] == 0xc0) {
		D.tuner[D.wbuf[2]] = D.wbuf[3];
		record_d(1, D.wbuf[2], D.wbuf[3]);
	}
	D.phase = 0;
	D.wlen = 0;
}

static void i2c_d_control(u8 c)
{
	D.i2c_status = 0;
	if (c == 0x42) {
		i2c_d_finish();
		return;
	}
	if (D.phase == 0 || (D.phase == 1 && c == 0x72)) {
		u8 byte = D.i2c_data;

		if ((byte >> 1) != 0x10 || (D.nack_after && D.nev >= D.nack_after)) {
			D.i2c_status = 0x10;
			D.phase = 1;
			return;
		}
		D.phase = (byte & 1) ? 2 : 1;
		return;
	}
	if (D.phase == 1) {
		if (D.wlen < sizeof(D.wbuf))
			D.wbuf[D.wlen] = D.i2c_data;
		D.wlen++;
		if (D.wlen == 1)
			D.ptr = D.i2c_data;
		return;
	}
	D.i2c_data = D.demod[D.ptr++];
}

static u32 drd32(u32 a)
{
	return (u32)D.mem[a] << 24 | (u32)D.mem[a + 1] << 16 | (u32)D.mem[a + 2] << 8 | D.mem[a + 3];
}

static void dwr32(u32 a, u32 v)
{
	D.mem[a] = (u8)(v >> 24);
	D.mem[a + 1] = (u8)(v >> 16);
	D.mem[a + 2] = (u8)(v >> 8);
	D.mem[a + 3] = (u8)v;
}

/* 機材内プログラムの代行: hook が入っていて magic が合うときだけ、staging のパケットへ応答する */
static void dispatch_d(void)
{
	u32 op;

	if (memcmp(D.mem + mb86_dt295_target.hook_address, mb86_dt295_target.hook_patch, mb86_dt295_target.hook_len))
		return;
	if (drd32(mb86_dt295_target.staging_address) != mb86_dt295_target.packet_magic)
		return;
	op = drd32(mb86_dt295_target.staging_address + 8);
	switch (op) {
	case MB86_OP_PING:
		dwr32(mb86_dt295_target.staging_address + 8, 0);
		dwr32(mb86_dt295_target.staging_address + 12, 1);
		dwr32(mb86_dt295_target.staging_address + 20, 1);
		break;
	case MB86_OP_MEMTEST:
		/* 本物はリング先頭へ 0xDEADBEEF を書いて読み戻し、読み値を +24 へ置く */
		dwr32(mb86_dt295_target.staging_address + 24, 0xdeadbeef);
		dwr32(mb86_dt295_target.staging_address + 8, 0);
		break;
	case MB86_OP_PUMP:
		dwr32(mb86_dt295_target.staging_address + 16, drd32(mb86_dt295_target.staging_address + 20));
		dwr32(mb86_dt295_target.staging_address + 8, 0);
		break;
	default:
		dwr32(mb86_dt295_target.staging_address + 8, MB86_STATUS_INVALID);
		break;
	}
}

static int mock_d_control(void *priv, u8 request_type, u16 value, u16 index, void *buf, u16 len, unsigned int timeout_ms)
{
	u32 address = ((u32)(value & 0xff00) << 8) | index;

	(void)priv;
	(void)timeout_ms;
	if (address + len > sizeof(D.mem))
		return -EIO;
	if (++D.calls == D.fail_at)
		return D.fail_ret;
	if (request_type == 0xc0) {
		unsigned int i;

		if (address == mb86_dt295_target.staging_address && len == 64)
			dispatch_d();
		for (i = 0; i < len; ++i) {
			u32 a = address + i;

			if (a >= 0xfd8fe0u && a < 0xfd9000u) {
				u32 word = 0;

				if ((a & ~3u) == 0xfd8fe4u)
					word = 1;	/* 完了ビット */
				else if ((a & ~3u) == 0xfd8fe0u)
					word = D.i2c_status;
				else if ((a & ~3u) == 0xfd8ff0u)
					word = D.i2c_data;
				((u8 *)buf)[i] = (u8)(word >> (8 * (3 - (a & 3u))));
			} else {
				((u8 *)buf)[i] = D.mem[a];
			}
		}
		return len;
	}
	if (D.nouts < sizeof(D.outs) / sizeof(D.outs[0])) {
		D.outs[D.nouts].address = address;
		D.outs[D.nouts].len = len;
		D.outs[D.nouts].value = len >= 4 ? (u32)((u8 *)buf)[0] << 24 | (u32)((u8 *)buf)[1] << 16 | (u32)((u8 *)buf)[2] << 8 | ((u8 *)buf)[3] : 0;
		D.nouts++;
	}
	if ((value & 1) && len == 8) {
		/* マスク付き書き込み: 模型のメモリへも反映する (取り込みブロックの確認用) */
		u32 val = D.outs[D.nouts - 1].value;
		u32 mask = (u32)((u8 *)buf)[4] << 24 | (u32)((u8 *)buf)[5] << 16 | (u32)((u8 *)buf)[6] << 8 | ((u8 *)buf)[7];

		dwr32(address, (drd32(address) & ~mask) | (val & mask));
		return len;
	}
	memcpy(D.mem + address, buf, len);
	if (len == 4 && address == 0xfd8ff0u)
		D.i2c_data = (u8)D.outs[D.nouts - 1].value;
	else if (len == 4 && address == 0xfd8fe4u)
		i2c_d_control((u8)D.outs[D.nouts - 1].value);
	return len;
}

static void mock_d_msleep(void *priv, unsigned int ms)
{
	(void)priv;
	(void)ms;
}

static u64 mock_d_now(void *priv)
{
	(void)priv;
	return 0;
}

static void mock_d_log(void *priv, int level, const char *fmt, ...)
{
	(void)priv;
	(void)level;
	(void)fmt;
}

static unsigned int d_locks, d_unlocks;
static int d_lock_ret;

static int mock_d_lock(void *priv)
{
	(void)priv;
	if (d_lock_ret)
		return d_lock_ret;
	d_locks++;
	return 0;
}

static void mock_d_unlock(void *priv)
{
	(void)priv;
	d_unlocks++;
}

static const struct mb86_ops ops_d = { mock_d_control, mock_d_msleep, mock_d_now, mock_d_log, mock_d_lock, mock_d_unlock };
static struct mb86_bridge bridge_d;

static void fresh_d(void)
{
	memset(&D, 0, sizeof(D));
	memset(&bridge_d, 0, sizeof(bridge_d));
	mb86_bridge_init(&bridge_d, &ops_d, NULL);
	memcpy(D.mem + 0x80000, "MB8AC031", 8);
	memcpy(D.mem + mb86_dt295_target.hook_address, mb86_dt295_target.hook_original, mb86_dt295_target.hook_len);
}

/* address への OUT 転送の回数 (len が want_len のもの。want_len が 0 なら全部) */
static unsigned int count_outs(u32 address, unsigned int want_len)
{
	unsigned int i, n = 0;

	for (i = 0; i < D.nouts; ++i)
		if (D.outs[i].address == address && (!want_len || D.outs[i].len == want_len))
			n++;
	return n;
}

static void test_dt295_program(void)
{
	u32 sent = 0, next = 0;
	u8 packet[MB86_PACKET_SIZE], reply[MB86_PACKET_SIZE];

	/* 記述子の形: 署名なし、hook 8 バイト、body 368 バイト */
	CHECK(MB86_DT295_PROGRAM_BYTES == 368 && mb86_dt295_target.body_len == 368 && mb86_dt295_target.hook_len == 8);
	CHECK(mb86_dt295_target.signature_len == 0 && mb86_dt295_target.exchange_marker == 0x0c7d && mb86_dt295_target.hook_write == MB86_HOOK_SINGLE);

	fresh_d();
	CHECK(mb86_check_fresh(&bridge_d, &mb86_dt295_target) == 0);
	/* チップ窓が違うと -ENODEV、hook が違うと -EBUSY (署名が無くても判定できる) */
	D.mem[0x80000] ^= 1;
	CHECK(mb86_check_fresh(&bridge_d, &mb86_dt295_target) == -ENODEV);
	fresh_d();
	D.mem[mb86_dt295_target.hook_address] ^= 0xff;
	CHECK(mb86_check_fresh(&bridge_d, &mb86_dt295_target) == -EBUSY);

	/* 導入: hook は 8 バイトを 1 回の転送で書く */
	fresh_d();
	CHECK(mb86_prog_install(&bridge_d, &mb86_dt295_target) == 0);
	CHECK(count_outs(mb86_dt295_target.hook_address, 8) == 1 && count_outs(mb86_dt295_target.hook_address, 4) == 0);
	CHECK(!memcmp(D.mem + mb86_dt295_target.body_address, mb86_dt295_program, MB86_DT295_PROGRAM_BYTES));
	CHECK(!memcmp(D.mem + mb86_dt295_target.hook_address, mb86_dt295_target.hook_patch, 8));
	/* 交換はマーカ OUT (staging への 64 バイト一括書き) で起動し、組の間は ops の lock で囲む */
	d_locks = d_unlocks = 0;
	CHECK(mb86_ping(&bridge_d) == 0);
	CHECK(d_locks == 1 && d_unlocks == 1);
	CHECK(count_outs(mb86_dt295_target.staging_address, 64) >= 1);
	/* DT295 の body に PEEK は無い (未知の操作は状態 5) */
	mb86_build_packet(&mb86_dt295_target, 9, MB86_OP_PEEK, 0xf02008, 0, packet);
	CHECK(mb86_exchange(&bridge_d, packet, reply) == 0 && mb86_packet_word(reply, 8) == MB86_STATUS_INVALID);
	mb86_build_packet(&mb86_dt295_target, 10, MB86_OP_MEMTEST, 0, 0, packet);
	CHECK(mb86_exchange(&bridge_d, packet, reply) == 0 && mb86_packet_word(reply, 8) == MB86_STATUS_OK &&
	      mb86_packet_word(reply, 24) == 0xdeadbeef);
	CHECK(mb86_pump(&bridge_d, 4, 0x200000, 0x8138ec00, &sent, &next) == 0 && sent == 4 && next == 0x8138ec00);
	/* 交換の失敗: 要求の書きが失敗したら応答は読まず、どの失敗でも unlock する。転送長の不足は -EIO */
	d_locks = d_unlocks = 0;
	D.calls = 0;
	D.fail_at = 1;
	D.fail_ret = -EPIPE;
	CHECK(mb86_pump(&bridge_d, 4, 0x200000, 0x8138ec00, &sent, &next) == -EPIPE && D.calls == 1);
	D.calls = 0;
	D.fail_at = 2;
	CHECK(mb86_pump(&bridge_d, 4, 0x200000, 0x8138ec00, &sent, &next) == -EPIPE && D.calls == 2);
	D.fail_ret = 32;
	D.calls = 0;
	D.fail_at = 1;
	CHECK(mb86_pump(&bridge_d, 4, 0x200000, 0x8138ec00, &sent, &next) == -EIO && D.calls == 1);
	D.calls = 0;
	D.fail_at = 2;
	CHECK(mb86_pump(&bridge_d, 4, 0x200000, 0x8138ec00, &sent, &next) == -EIO && D.calls == 2);
	D.fail_at = 0;
	CHECK(d_locks == 4 && d_unlocks == 4);
	/* ロックが取れない (割り込み): 何も送らず、unlock もしない */
	d_lock_ret = -EINTR;
	D.calls = 0;
	CHECK(mb86_pump(&bridge_d, 4, 0x200000, 0x8138ec00, &sent, &next) == -EINTR && D.calls == 0 && d_unlocks == 4);
	d_lock_ret = 0;
	CHECK(mb86_pump(&bridge_d, 4, 0x200000, 0x8138ec00, &sent, &next) == 0 && sent == 4);
	/* 復元: hook は 1 回の転送で戻り、復元後の照合が通る */
	CHECK(mb86_prog_remove(&bridge_d) == 0);
	CHECK(count_outs(mb86_dt295_target.hook_address, 8) == 2);
	CHECK(mb86_check_fresh(&bridge_d, &mb86_dt295_target) == 0);
}

static void test_dt295_card(void)
{
	bool present = false;

	/* 検出は XOR: IRQ bit10 と挿入端子 (0xF00224 の上位バイト) が違うときに present */
	fresh_d();
	dwr32(0xfea01c, 0);
	dwr32(0xf00224, 0x01000000);
	CHECK(mb86_card_detect(&bridge_d, &mb86_dt295_target, &present) == 0 && present);
	dwr32(0xfea01c, 1u << 10);
	CHECK(mb86_card_detect(&bridge_d, &mb86_dt295_target, &present) == 0 && !present);
	dwr32(0xf00224, 0);
	CHECK(mb86_card_detect(&bridge_d, &mb86_dt295_target, &present) == 0 && present);
	/* third の導出: 極性 0 -> 8 (LINES へ 8、8|2、8|6 の順で書く) */
	fresh_d();
	dwr32(0xf00220, 0);
	dwr32(0xf00224, 0x01000000);
	dwr32(0xf0022c, 0x00000100);
	CHECK(mb86_card_reset(&bridge_d, &mb86_dt295_target) == 0);
	{
		unsigned int i, seen = 0;
		u32 vals[4] = { 0 };

		for (i = 0; i < D.nouts && seen < 4; ++i)
			if (D.outs[i].address == 0xfea004)
				vals[seen++] = D.outs[i].value;
		/* 最初の 1 回は steps[1] (lines & ~4 = 0)、続いて 8、10、14 */
		CHECK(seen == 4 && vals[1] == 8 && vals[2] == 10 && vals[3] == 14);
	}
	/* 極性 1 -> third 0 */
	fresh_d();
	dwr32(0xf00220, 1);
	dwr32(0xf00224, 0);
	dwr32(0xf0022c, 0x00000100);
	CHECK(mb86_card_reset(&bridge_d, &mb86_dt295_target) == 0);
	{
		unsigned int i, seen = 0;
		u32 vals[4] = { 0 };

		for (i = 0; i < D.nouts && seen < 4; ++i)
			if (D.outs[i].address == 0xfea004)
				vals[seen++] = D.outs[i].value;
		CHECK(seen == 4 && vals[1] == 0 && vals[2] == 2 && vals[3] == 6);
	}
	/* 範囲外の端子語と未対応の組み合わせはエラーで、列を始めない */
	fresh_d();
	dwr32(0xf00220, 2);
	CHECK(mb86_card_reset(&bridge_d, &mb86_dt295_target) == -EIO && count_outs(0xfea01c, 4) == 0);
	fresh_d();
	dwr32(0xf00220, 1);
	dwr32(0xf00224, 0x01000000);
	dwr32(0xf0022c, 0);
	CHECK(mb86_card_reset(&bridge_d, &mb86_dt295_target) == -EIO && count_outs(0xfea01c, 4) == 0);
}

static void test_dt295_board_frontend(void)
{
	bool locked = false;
	u32 raw = 0, wptr = 0;

	/* board_open: チップ側は上位 16 ビットだけ、I2C 準備は語の値で書く */
	fresh_d();
	CHECK(mb86_dt295_board_open(&bridge_d) == 0);
	CHECK(drd32(0xf10118) == 0xffff0000 && drd32(0xf10014) == 0xd0820000 && drd32(0xf10018) == 0x00020000);
	CHECK(drd32(0xf10114) == 0x80200000);
	CHECK(drd32(0xfd8fe8) == 0x3c && drd32(0xfd8ff4) == 0x10 && drd32(0xfd8010) == 0x10);
	/* fe_init の 6 書き (復調器 3、チューナー 3) */
	CHECK(mb86_dt295_fe_init(&bridge_d) == 0);
	CHECK(D.demod[0x0e] == 0x71 && D.demod[0x1d] == 0x02 && D.demod[0x1c] == 0x20);
	CHECK(D.tuner[0x03] == 0x01 && D.tuner[0x05] == 0x1b && D.tuner[0x08] == 0x05);
	/* 選局 ch27: 分周値 (557143*64+500)/1000 = 35657 = 0x8B49、バンドは UHF 側 */
	CHECK(mb86_dt295_fe_tune(&bridge_d, 27) == 0);
	CHECK(D.tuner[0x10] == 0x49 && D.tuner[0x11] == 0x8b && D.tuner[0x31] == 0x81 && D.tuner[0x7c] == 0x1f && D.tuner[0x12] == 0x01);
	CHECK(D.demod[0x01] == 0x40);
	CHECK(mb86_dt295_fe_tune(&bridge_d, 12) == -EINVAL && mb86_dt295_fe_tune(&bridge_d, 53) == -EINVAL);
	CHECK(mb86_dt295_fe_tune_freq(&bridge_d, 80000) == -EINVAL);
	/* ロック判定と C/N 生値 */
	D.demod[0x80] = 0x00;
	D.demod[0xb0] = 0x0a;
	CHECK(mb86_dt295_fe_locked(&bridge_d, &locked) == 0 && locked);
	D.demod[0x80] = 0x08;
	CHECK(mb86_dt295_fe_locked(&bridge_d, &locked) == 0 && !locked);
	D.demod[0x8b] = 0x01;
	D.demod[0x8c] = 0x02;
	D.demod[0x8d] = 0x03;
	CHECK(mb86_dt295_fe_signal_raw(&bridge_d, &raw) == 0 && raw == 0x010203);
	/* 取り込み: 窓即値の差し替え、設定列 (リング)、読み書き位置 */
	CHECK(mb86_dt295_cap_start(&bridge_d) == 0);
	CHECK(drd32(0xea3d8) == 0x01900000 && drd32(0xe9ebc) == 0x01900000);
	CHECK(drd32(0x80000 + 0x2020) == MB86_DT295_RING_BASE && drd32(0x80000 + 0x2024) == MB86_DT295_RING_SIZE);
	dwr32(0x80000 + 0x2028, 12345);
	CHECK(mb86_dt295_cap_wptr(&bridge_d, &wptr) == 0 && wptr == 12345);
	CHECK(mb86_dt295_cap_set_rptr(&bridge_d, 192 * 7) == 0 && drd32(0x80000 + 0x202c) == 192 * 7);
	CHECK(mb86_dt295_cap_run(&bridge_d) == 0 && drd32(0x80000 + 0x2010) == 0x02000000);
	CHECK(mb86_dt295_cap_stop(&bridge_d) == 0 && drd32(0x80000 + 0x2010) == 0x04000000);
	CHECK(mb86_dt295_window_restore_base(&bridge_d) == 0 && drd32(0xea3d8) == 0x00f00000);
}

/* 選局の書き込みの順序と値、周波数の境界、途中の失敗、ロック判定の境界 */
static void test_dt295_tune(void)
{
	static const struct {
		u8 tuner, reg, value;
	} expect[] = {
		{ 0, 0x01, 0x40 },	/* 最初に復調器の同期の補助 */
		{ 1, 0x12, 0x00 }, { 1, 0x0b, 0x01 },
		{ 1, 0x10, 0x49 }, { 1, 0x11, 0x88 },	/* 25ch: 545143 * 64 / 1000 = 34889 = 0x8849 */
		{ 1, 0x31, 0x81 }, { 1, 0x7c, 0x1f },
		{ 1, 0x12, 0x01 },	/* 最後に調整の開始 */
	};
	static const struct {
		u32 khz;
		u8 band_a, band_b;
	} bands[] = {
		{ 90000, 0x81, 0x1f }, { 699999, 0x81, 0x1f }, { 700000, 0x91, 0x9f }, { 770000, 0x91, 0x9f },
	};
	static const struct {
		u8 status, agc;
		bool locked;
	} locks[] = {
		{ 0x00, 0x08, true }, { 0x00, 0xf8, true }, { 0x00, 0x07, false },
		{ 0x08, 0x0f, false }, { 0x20, 0x0f, false }, { 0x47, 0x0f, true },
	};
	unsigned int i;

	fresh_d();
	CHECK(mb86_dt295_fe_tune_freq(&bridge_d, 545143) == 0);
	CHECK(D.nev == sizeof(expect) / sizeof(expect[0]));
	for (i = 0; i < sizeof(expect) / sizeof(expect[0]); ++i)
		CHECK(D.ev[i].tuner == expect[i].tuner && D.ev[i].reg == expect[i].reg && D.ev[i].value == expect[i].value);
	/* 700 MHz を境にバンドの設定が変わる。範囲の両端は通る */
	for (i = 0; i < sizeof(bands) / sizeof(bands[0]); ++i) {
		fresh_d();
		CHECK(mb86_dt295_fe_tune_freq(&bridge_d, bands[i].khz) == 0);
		CHECK(D.tuner[0x31] == bands[i].band_a && D.tuner[0x7c] == bands[i].band_b);
	}
	/* 範囲外は何も送らない */
	fresh_d();
	CHECK(mb86_dt295_fe_tune_freq(&bridge_d, 0) == -EINVAL && mb86_dt295_fe_tune_freq(&bridge_d, 89999) == -EINVAL &&
	      mb86_dt295_fe_tune_freq(&bridge_d, 770001) == -EINVAL && D.calls == 0);
	/* 途中の失敗は、残りを送らずに返す */
	for (i = 1; i < sizeof(expect) / sizeof(expect[0]); ++i) {
		fresh_d();
		D.nack_after = i;
		CHECK(mb86_dt295_fe_tune_freq(&bridge_d, 545143) == -ENXIO && D.nev == i);
	}
	/* ロック判定: 0x80 の bit5 と bit3 が 0、0xB0 の下位 4 ビットが 8 以上 */
	for (i = 0; i < sizeof(locks) / sizeof(locks[0]); ++i) {
		bool locked = !locks[i].locked;

		fresh_d();
		D.demod[0x80] = locks[i].status;
		D.demod[0xb0] = locks[i].agc;
		CHECK(mb86_dt295_fe_locked(&bridge_d, &locked) == 0 && locked == locks[i].locked);
	}
}

/* 取り込みの開始: 順序と、設定の途中で失敗したときの後始末 */
static void test_dt295_capture(void)
{
	const u32 writer = 0x80000 + 0x2010;
	unsigned int i, at, total, first_block = 0;

	fresh_d();
	CHECK(mb86_dt295_cap_start(&bridge_d) == 0);
	total = D.calls;
	while (first_block < D.nouts && (D.outs[first_block].address < 0x80000 || D.outs[first_block].address >= 0x83000))
		first_block++;
	/* 取り込みブロックへの最初の書き込みは、前回の残りを止めるもの。cap_start はライタを開始しない */
	CHECK(first_block < D.nouts && D.outs[first_block].address == writer && D.outs[first_block].value == 0x04000000);
	for (i = 0; i < D.nouts; ++i)
		CHECK(D.outs[i].address != writer || D.outs[i].value != 0x02000000);
	CHECK(D.outs[D.nouts - 1].address == 0x80000 + 0x488 && D.outs[D.nouts - 1].value == 0x206c0000);

	/* 窓の設定 (書き 2 回と読み戻し 2 回) の後の失敗: 書き込みを止め、窓を戻し、元のエラーを返す */
	for (at = 5; at <= total; ++at) {
		int last = -1;

		fresh_d();
		D.fail_at = at;
		D.fail_ret = -EPIPE;
		CHECK(mb86_dt295_cap_start(&bridge_d) == -EPIPE);
		CHECK(drd32(0xea3d8) == 0x00f00000 && drd32(0xe9ebc) == 0x00f00000);
		for (i = 0; i < D.nouts; ++i)
			if (D.outs[i].address == writer)
				last = (int)i;
		CHECK(last >= 0 && D.outs[last].value == 0x04000000);
	}
}

/* ---- XZ 系の模擬機材 (郵便受け方式。起動の書き込みで本体の代行が動く) ---- */

static struct mock_x {
	u8 mem[16 * 1024 * 1024];
	struct {
		u32 address;
		unsigned int len;
	} outs[1024];
	unsigned int nouts;
	/* I2C コントローラの模型 (復調器 0x18 / 0x19 と、その中継の先のチューナー) */
	u8 i2c_data, i2c_status, demod_t[256], demod_s[256], tuner[256], wbuf[40];
	unsigned int phase, wlen, ptr, dev;	/* dev: 0 = 地上波、1 = 衛星 */
	/* 失敗の注入: fail_at 番目の制御転送が fail_ret を返す。nack_all は ACK を返さない */
	unsigned int calls, fail_at;
	int fail_ret, nack_all;
	u32 pump_status, pump_lost;	/* PUMP の結果と、送出数を要求より減らす数 */
	struct xfer xfers[MAX_XFERS];	/* 届いた I2C の書き込み */
	unsigned int nxfers;
} X;

static u8 *x_regs(void)
{
	return X.dev ? X.demod_s : X.demod_t;
}

static void i2c_x_finish(void)
{
	if (X.wlen && X.nxfers < MAX_XFERS) {
		struct xfer *x = &X.xfers[X.nxfers++];

		x->address = (u8)(0x18 + X.dev);
		x->wlen = X.wlen;
		memcpy(x->w, X.wbuf, sizeof(X.wbuf));
	}
	if (X.wlen >= 2 && X.wbuf[0] == 0xfe && X.wbuf[1] == 0xc0) {
		/* 中継の先のチューナーへは (レジスタ、値) の組の列が届く */
		unsigned int i;

		for (i = 2; i + 1 < X.wlen; i += 2)
			X.tuner[X.wbuf[i]] = X.wbuf[i + 1];
	} else if (X.wlen >= 1) {
		unsigned int i;

		for (i = 1; i < X.wlen; ++i)
			x_regs()[(u8)(X.wbuf[0] + i - 1)] = X.wbuf[i];
	}
	X.phase = 0;
	X.wlen = 0;
}

static void i2c_x_control(u8 c)
{
	X.i2c_status = 0;
	if (c == 0x42) {
		i2c_x_finish();
		return;
	}
	if (X.phase == 0 || (X.phase == 1 && c == 0x72)) {
		u8 byte = X.i2c_data;

		if (X.nack_all || ((byte >> 1) != 0x18 && (byte >> 1) != 0x19)) {
			X.i2c_status = 0x10;
			X.phase = 1;
			return;
		}
		X.dev = (byte >> 1) & 1;
		X.phase = (byte & 1) ? 2 : 1;
		return;
	}
	if (X.phase == 1) {
		if (X.wlen < sizeof(X.wbuf))
			X.wbuf[X.wlen] = X.i2c_data;
		X.wlen++;
		if (X.wlen == 1)
			X.ptr = X.i2c_data;
		return;
	}
	X.i2c_data = x_regs()[X.ptr++];
}

static u32 xrd32(u32 a)
{
	return (u32)X.mem[a] << 24 | (u32)X.mem[a + 1] << 16 | (u32)X.mem[a + 2] << 8 | X.mem[a + 3];
}

static void xwr32(u32 a, u32 v)
{
	X.mem[a] = (u8)(v >> 24);
	X.mem[a + 1] = (u8)(v >> 16);
	X.mem[a + 2] = (u8)(v >> 8);
	X.mem[a + 3] = (u8)v;
}

/* 本体の代行: hook が入っているときだけ、郵便受けの操作を実行する */
static void dispatch_x(void)
{
	const u32 mb = MB86_XZ_MAILBOX_ADDRESS;
	u32 op = xrd32(mb), arg0 = xrd32(mb + 4), arg1 = xrd32(mb + 8), arg2 = xrd32(mb + 0xc);

	if (memcmp(X.mem + mb86_xz_target.hook_address, mb86_xz_target.hook_patch, mb86_xz_target.hook_len))
		return;	/* 結果は初期値 (0xFFFFFFFF) のまま */
	switch (op) {
	case MB86_XZ_OP_READ: {
		unsigned int i;

		for (i = 0; i < arg1 && i < MB86_XZ_READ_MAX_WORDS; i++)
			xwr32(mb + 0x40 + i * 4, xrd32(arg0 + i * 4));
		xwr32(mb + 0x20, 0);
		break;
	}
	case MB86_XZ_OP_WRITE:
		xwr32(arg0, arg1);
		xwr32(mb + 0x24, arg1);
		xwr32(mb + 0x20, 0);
		break;
	case MB86_XZ_OP_PUMP:
		xwr32(mb + 0x24, arg0 - X.pump_lost);
		xwr32(mb + 0x28, arg2 + arg0 * 512);
		xwr32(mb + 0x20, X.pump_status);
		break;
	default:
		xwr32(mb + 0x20, 5);
		break;
	}
}

static int mock_x_control(void *priv, u8 request_type, u16 value, u16 index, void *buf, u16 len, unsigned int timeout_ms)
{
	u32 address = ((u32)(value & 0xff00) << 8) | index;

	(void)priv;
	(void)timeout_ms;
	if (address + len > sizeof(X.mem))
		return -EIO;
	if (++X.calls == X.fail_at)
		return X.fail_ret;
	if (request_type == 0xc0) {
		unsigned int i;

		for (i = 0; i < len; ++i) {
			u32 a = address + i;

			if (a >= 0xfd8fe0u && a < 0xfd9000u) {
				u32 word = 0;

				if ((a & ~3u) == 0xfd8fe4u)
					word = 1;	/* 完了ビット */
				else if ((a & ~3u) == 0xfd8fe0u)
					word = X.i2c_status;
				else if ((a & ~3u) == 0xfd8ff0u)
					word = X.i2c_data;
				((u8 *)buf)[i] = (u8)(word >> (8 * (3 - (a & 3u))));
			} else {
				((u8 *)buf)[i] = X.mem[a];
			}
		}
		return len;
	}
	if (X.nouts < sizeof(X.outs) / sizeof(X.outs[0])) {
		X.outs[X.nouts].address = address;
		X.outs[X.nouts].len = len;
		X.nouts++;
	}
	if ((value & 1) && len == 8) {
		u32 val = (u32)((u8 *)buf)[0] << 24 | (u32)((u8 *)buf)[1] << 16 | (u32)((u8 *)buf)[2] << 8 | ((u8 *)buf)[3];
		u32 mask = (u32)((u8 *)buf)[4] << 24 | (u32)((u8 *)buf)[5] << 16 | (u32)((u8 *)buf)[6] << 8 | ((u8 *)buf)[7];

		xwr32(address, (xrd32(address) & ~mask) | (val & mask));
		return len;
	}
	memcpy(X.mem + address, buf, len);
	if (len == 4 && address == 0xfd8ff0u)
		X.i2c_data = (u8)((u32)((u8 *)buf)[0] << 24 | (u32)((u8 *)buf)[1] << 16 | (u32)((u8 *)buf)[2] << 8 | ((u8 *)buf)[3]);
	else if (len == 4 && address == 0xfd8fe4u)
		i2c_x_control((u8)((u32)((u8 *)buf)[0] << 24 | (u32)((u8 *)buf)[1] << 16 | (u32)((u8 *)buf)[2] << 8 | ((u8 *)buf)[3]));
	if (address == MB86_XZ_TRIGGER_ADDRESS && value == MB86_XZ_TRIGGER_VALUE)
		dispatch_x();
	return len;
}

static void mock_x_msleep(void *priv, unsigned int ms)
{
	(void)priv;
	(void)ms;
}

static u64 mock_x_now(void *priv)
{
	(void)priv;
	return 0;
}

static void mock_x_log(void *priv, int level, const char *fmt, ...)
{
	(void)priv;
	(void)level;
	(void)fmt;
}

static const struct mb86_ops ops_x = { mock_x_control, mock_x_msleep, mock_x_now, mock_x_log, NULL, NULL };
static struct mb86_bridge bridge_x;

static void fresh_x(void)
{
	memset(&X, 0, sizeof(X));
	memset(&bridge_x, 0, sizeof(bridge_x));
	mb86_bridge_init(&bridge_x, &ops_x, NULL);
	memcpy(X.mem + 0x80000, "MB8AC018", 8);
	memcpy(X.mem + 0xf00000, "MB8AC018", 8);	/* 窓の変換先 (READ 操作で読む) */
	memcpy(X.mem + mb86_xz_target.signature_address, mb86_xz_target.signature, mb86_xz_target.signature_len);
	memcpy(X.mem + mb86_xz_target.hook_address, mb86_xz_target.hook_original, mb86_xz_target.hook_len);
}

/* address への OUT の通し番号 (最初に現れる位置。無ければ -1) */
static int out_index_x(u32 address, unsigned int len)
{
	unsigned int i;

	for (i = 0; i < X.nouts; ++i)
		if (X.outs[i].address == address && X.outs[i].len == len)
			return (int)i;
	return -1;
}

static void test_xz_program(void)
{
	u32 value = 0, sent = 0, next = 0;
	int hook_front, hook_back;

	/* 記述子の形: 署名あり、hook 8 バイト、body 316 バイト、郵便受け方式 */
	CHECK(MB86_XZ_PROGRAM_BYTES == 316 && mb86_xz_target.body_len == 316 && mb86_xz_target.hook_len == 8);
	CHECK(mb86_xz_target.signature_len == 8 && mb86_xz_target.hook_write == MB86_HOOK_FRONT_FIRST);
	CHECK(mb86_xz_target.mailbox_address == MB86_XZ_MAILBOX_ADDRESS);

	fresh_x();
	CHECK(mb86_check_fresh(&bridge_x, &mb86_xz_target) == 0);
	/* 署名が違うと -ENODEV、hook が違うと -EBUSY */
	X.mem[mb86_xz_target.signature_address] ^= 1;
	CHECK(mb86_check_fresh(&bridge_x, &mb86_xz_target) == -ENODEV);
	fresh_x();
	X.mem[mb86_xz_target.hook_address] ^= 0xff;
	CHECK(mb86_check_fresh(&bridge_x, &mb86_xz_target) == -EBUSY);

	/* 導入: 郵便受けの初期化が hook より先で、hook は先頭側 → 後半の順 */
	fresh_x();
	CHECK(mb86_prog_install(&bridge_x, &mb86_xz_target) == 0);
	CHECK(xrd32(MB86_XZ_MAILBOX_ADDRESS) == 0);
	CHECK(xrd32(MB86_XZ_MAILBOX_ADDRESS + 0x10) == MB86_XZ_RING_CPU);
	CHECK(xrd32(MB86_XZ_MAILBOX_ADDRESS + 0x14) == MB86_XZ_RING_CPU + MB86_XZ_RING_SIZE);
	CHECK(!memcmp(X.mem + mb86_xz_target.body_address, mb86_xz_program, MB86_XZ_PROGRAM_BYTES));
	CHECK(!memcmp(X.mem + mb86_xz_target.hook_address, mb86_xz_target.hook_patch, 8));
	hook_front = out_index_x(mb86_xz_target.hook_address, 4);
	hook_back = out_index_x(mb86_xz_target.hook_address + 4, 4);
	CHECK(hook_front >= 0 && hook_back > hook_front);
	CHECK(out_index_x(MB86_XZ_MAILBOX_ADDRESS + 0x10, 4) >= 0 &&
	      out_index_x(MB86_XZ_MAILBOX_ADDRESS + 0x10, 4) < hook_front);

	/* 操作: PING の代替 (チップ窓の語)、読み出し、書き込み、ポンプ */
	CHECK(mb86_xz_ping(&bridge_x) == 0);
	CHECK(mb86_xz_read_word(&bridge_x, 0xf02008, &value) == 0 && value == 0);
	CHECK(mb86_xz_write_word(&bridge_x, 0xf02008, 0x12345678) == 0);
	CHECK(mb86_xz_read_word(&bridge_x, 0xf02008, &value) == 0 && value == 0x12345678);
	CHECK(mb86_xz_pump(&bridge_x, 16, 0x200000, MB86_XZ_RING_CPU + 192, &sent, &next) == 0);
	CHECK(sent == 16 && next == MB86_XZ_RING_CPU + 192 + 16 * 512);
	/* 語数の上限 */
	CHECK(mb86_xz_read_words(&bridge_x, 0xf00000, &value, MB86_XZ_READ_MAX_WORDS + 1) == -EINVAL);

	/* 復元: hook は末尾側 → 先頭側の順で戻り、原状照合も通る */
	X.nouts = 0;
	CHECK(mb86_prog_remove(&bridge_x) == 0);
	hook_front = out_index_x(mb86_xz_target.hook_address, 4);
	hook_back = out_index_x(mb86_xz_target.hook_address + 4, 4);
	CHECK(hook_back >= 0 && hook_front > hook_back);
	CHECK(mb86_check_fresh(&bridge_x, &mb86_xz_target) == 0);
}


/* 郵便受けの PUMP: 書き込みの順序と、失敗の区別 */
static void test_xz_pump(void)
{
	const u32 mb = MB86_XZ_MAILBOX_ADDRESS;
	u32 sent = 0, next = 0;
	unsigned int at;

	fresh_x();
	CHECK(mb86_xz_pump(&bridge_x, 16, 0x200000, MB86_XZ_RING_CPU, &sent, &next) == -EINVAL);	/* 導入前 */
	CHECK(mb86_prog_install(&bridge_x, &mb86_xz_target) == 0);
	X.calls = X.nouts = 0;
	CHECK(mb86_xz_pump(&bridge_x, 0, 0x200000, MB86_XZ_RING_CPU, &sent, &next) == -EINVAL && X.calls == 0);
	/* 引数 → 結果の初期化 → 操作番号 → 起動 */
	CHECK(mb86_xz_pump(&bridge_x, 32, 0x200000, MB86_XZ_RING_CPU + 192, &sent, &next) == 0 && sent == 32);
	CHECK(X.nouts == 6 && X.outs[0].address == mb + 4 && X.outs[1].address == mb + 8 && X.outs[2].address == mb + 0xc);
	CHECK(X.outs[3].address == mb + 0x20 && X.outs[4].address == mb && X.outs[5].address == MB86_XZ_TRIGGER_ADDRESS);
	CHECK(xrd32(mb + 4) == 32 && xrd32(mb + 8) == 0x200000 && xrd32(mb + 0xc) == MB86_XZ_RING_CPU + 192);
	/* 待ちの上限 (結果 1) は -ETIMEDOUT、その他の結果と送出数の食い違いは -EIO */
	X.pump_status = 1;
	CHECK(mb86_xz_pump(&bridge_x, 16, 0x200000, MB86_XZ_RING_CPU, &sent, &next) == -ETIMEDOUT);
	X.pump_status = 2;
	CHECK(mb86_xz_pump(&bridge_x, 16, 0x200000, MB86_XZ_RING_CPU, &sent, &next) == -EIO);
	X.pump_status = 0;
	X.pump_lost = 8;
	CHECK(mb86_xz_pump(&bridge_x, 16, 0x200000, MB86_XZ_RING_CPU, &sent, &next) == -EIO && sent == 8);
	X.pump_lost = 0;
	/* 引数、起動、結果の読みのどの転送の失敗も、そのエラーで止まる */
	for (at = 1; at <= 7; ++at) {
		X.calls = 0;
		X.fail_at = at;
		X.fail_ret = -EPIPE;
		CHECK(mb86_xz_pump(&bridge_x, 16, 0x200000, MB86_XZ_RING_CPU, &sent, &next) == -EPIPE && X.calls == at);
	}
	X.fail_at = 0;
	CHECK(mb86_xz_pump(&bridge_x, 16, 0x200000, MB86_XZ_RING_CPU, &sent, &next) == 0 && sent == 16);
	/* hook が外れていると本体を通らず、結果が初期値のまま残る */
	memcpy(X.mem + mb86_xz_target.hook_address, mb86_xz_target.hook_original, mb86_xz_target.hook_len);
	CHECK(mb86_xz_pump(&bridge_x, 16, 0x200000, MB86_XZ_RING_CPU, &sent, &next) == -EIO);
}

/* 前面の表が、同じ順序、アドレス、バイト列で届くこと、周波数の境界、ロック判定の境界 */
static void test_xz_tune(void)
{
	static const struct {
		u32 khz;
		u8 low, high;
	} freq[] = {
		{ 470000, 0x80, 0x75 },	/* 下限: 30080 */
		{ 473143, 0x49, 0x76 },	/* 13ch: 30281 */
		{ 545143, 0x49, 0x88 },	/* 25ch: 34889 */
		{ 575143, 0xc9, 0x8f },	/* 30ch: 36809 */
		{ 770000, 0x80, 0xc0 },	/* 上限: 49280 */
	};
	static const struct {
		u8 status, quality;
		bool locked;
	} locks[] = {
		{ 0x00, 0xa9, true }, { 0x08, 0xa9, false }, { 0x20, 0xa9, false }, { 0x46, 0xa7, false }, { 0x46, 0xa8, true },
	};
	unsigned int i, k;
	bool locked = false;

	fresh_x();
	CHECK(mb86_xz_fe_init(&bridge_x) == 0 && X.nxfers == MB86_XZ_FE_INIT_COUNT && X.nxfers == 58);
	for (i = 0; i < MB86_XZ_FE_INIT_COUNT; ++i) {
		const struct mb86_xz_fe_write *w = &mb86_xz_fe_writes[i];

		CHECK(X.xfers[i].address == w->address && X.xfers[i].wlen == w->length && !memcmp(X.xfers[i].w, w->data, w->length));
	}
	/* 選局: 表の値のうち、周波数の 2 バイトだけが変わる */
	for (i = 0; i < sizeof(freq) / sizeof(freq[0]); ++i) {
		fresh_x();
		CHECK(mb86_xz_fe_tune_freq(&bridge_x, freq[i].khz) == 0 && X.nxfers == MB86_XZ_FE_TUNE_COUNT);
		for (k = 0; k < MB86_XZ_FE_TUNE_COUNT; ++k) {
			const struct mb86_xz_fe_write *w = &mb86_xz_fe_writes[MB86_XZ_FE_INIT_COUNT + k];
			u8 expect[40];

			memcpy(expect, w->data, w->length);
			if (k == MB86_XZ_FE_FREQ_INDEX) {
				expect[7] = freq[i].low;
				expect[9] = freq[i].high;
			}
			CHECK(X.xfers[k].address == w->address && X.xfers[k].wlen == w->length &&
			      !memcmp(X.xfers[k].w, expect, w->length));
		}
	}
	/* 範囲外は何も送らない */
	fresh_x();
	CHECK(mb86_xz_fe_tune_freq(&bridge_x, 469999) == -EINVAL && mb86_xz_fe_tune_freq(&bridge_x, 770001) == -EINVAL && X.calls == 0);
	/* 復調器が応答しない */
	X.nack_all = 1;
	CHECK(mb86_xz_fe_init(&bridge_x) == -ENXIO && mb86_xz_fe_tune_freq(&bridge_x, 545143) == -ENXIO && X.nxfers == 0);
	CHECK(mb86_xz_fe_locked(&bridge_x, &locked) == -ENXIO);
	/* ロック判定: (0x80 & 0x28) == 0 かつ (0xB0 & 0x0F) >= 8 */
	for (i = 0; i < sizeof(locks) / sizeof(locks[0]); ++i) {
		fresh_x();
		X.demod_t[0x80] = locks[i].status;
		X.demod_t[0xb0] = locks[i].quality;
		locked = !locks[i].locked;
		CHECK(mb86_xz_fe_locked(&bridge_x, &locked) == 0 && locked == locks[i].locked);
	}
	/* 休止: 地上波 0x18 へ 03 90、衛星 0x19 へ 17 01 */
	fresh_x();
	CHECK(mb86_xz_fe_sleep(&bridge_x) == 0 && X.nxfers == 2);
	CHECK(X.xfers[0].address == 0x18 && X.xfers[0].wlen == 2 && X.xfers[0].w[0] == 0x03 && X.xfers[0].w[1] == 0x90);
	CHECK(X.xfers[1].address == 0x19 && X.xfers[1].wlen == 2 && X.xfers[1].w[0] == 0x17 && X.xfers[1].w[1] == 0x01);
}

/* SoC の初期化の順序と途中の失敗、カードの検出の極性と線の値 */
static void test_xz_board_card(void)
{
	unsigned int at, total;
	bool present = true;

	fresh_x();
	CHECK(mb86_xz_board_open(&bridge_x) == 0);
	total = X.calls;
	/* クロックのゲートは PLL より先 */
	CHECK(out_index_x(0xf10118, 4) >= 0 && out_index_x(0xf10118, 4) < out_index_x(0xf10014, 4));
	CHECK(out_index_x(0xf10014, 4) < out_index_x(0xf10018, 4) && out_index_x(0xf10018, 4) < out_index_x(0xfd8fe8, 4));
	for (at = 1; at <= total; ++at) {
		fresh_x();
		X.fail_at = at;
		X.fail_ret = -EPIPE;
		CHECK(mb86_xz_board_open(&bridge_x) == -EPIPE && X.calls == at);	/* 後続を送らない */
	}

	fresh_x();
	CHECK(mb86_card_detect(&bridge_x, &mb86_xz_target, &present) == 0 && !present);
	xwr32(0xfea01c, 1u << 10);
	CHECK(mb86_card_detect(&bridge_x, &mb86_xz_target, &present) == 0 && present);
	CHECK(mb86_card_reset(&bridge_x, &mb86_xz_target) == 0 && xrd32(0xfea004) == 6 && xrd32(0xfea034) == 1);
	CHECK(mb86_card_power_down(&bridge_x) == 0 && xrd32(0xfea004) == 8);
}

/* ---- torne の模擬機材 (XZ と同じ郵便受け方式。I2C は段階2で足す) ---- */

static struct mock_t {
	u8 mem[16 * 1024 * 1024];
	struct {
		u32 address;
		unsigned int len;
	} outs[1024];
	unsigned int nouts;
	/* I2C コントローラの模型 (復調器 0x09 は 16 ビットレジスタ、チューナー 0x60 は 8 ビットレジスタ、値はどちらも 16 ビット) */
	u8 i2c_data, i2c_status, wbuf[8];
	unsigned int phase, wlen, dev, rptr, rpos;
	u16 demod[4096], tuner[256];
	/* 失敗の注入: fail_at 番目の制御転送が fail_ret を返す */
	unsigned int calls, fail_at;
	int fail_ret;
	u32 pump_status, pump_lost;	/* PUMP の結果と、送出数を要求より減らす数 */
} T;

static void i2c_t_finish(void)
{
	if (T.dev == 0x09) {
		if (T.wlen == 4)
			T.demod[((unsigned int)T.wbuf[0] << 8) | T.wbuf[1]] = (u16)((unsigned int)T.wbuf[2] << 8 | T.wbuf[3]);
	} else if (T.dev == 0x60) {
		if (T.wlen == 3)
			T.tuner[T.wbuf[0]] = (u16)((unsigned int)T.wbuf[1] << 8 | T.wbuf[2]);
	}
	T.phase = 0;
	T.wlen = 0;
}

static void i2c_t_control(u8 c)
{
	T.i2c_status = 0;
	if (c == 0x42) {
		i2c_t_finish();
		return;
	}
	if (T.phase == 0 || (T.phase == 1 && c == 0x72)) {
		u8 byte = T.i2c_data;

		if ((byte >> 1) != 0x09 && (byte >> 1) != 0x60) {
			T.i2c_status = 0x10;
			T.phase = 1;
			return;
		}
		if (T.phase == 1) {
			/* リピーテッドスタート: 書き込みで置いたポインタのまま読みへ */
			T.rptr = T.dev == 0x09 ? ((unsigned int)T.wbuf[0] << 8) | T.wbuf[1] : T.wbuf[0];
			T.rpos = 0;
			T.phase = 2;
			return;
		}
		T.dev = byte >> 1;
		T.wlen = 0;
		T.phase = (byte & 1) ? 2 : 1;
		return;
	}
	if (T.phase == 1) {
		if (T.wlen < sizeof(T.wbuf))
			T.wbuf[T.wlen] = T.i2c_data;
		T.wlen++;
		return;
	}
	{
		u16 v = T.dev == 0x09 ? T.demod[T.rptr] : T.tuner[T.rptr];

		T.i2c_data = (u8)(v >> (8 * (1 - (T.rpos & 1))));
		T.rpos++;
	}
}

static u32 trd32(u32 address)
{
	return (u32)T.mem[address] << 24 | (u32)T.mem[address + 1] << 16 | (u32)T.mem[address + 2] << 8 | T.mem[address + 3];
}

static void twr32(u32 address, u32 value)
{
	T.mem[address] = (u8)(value >> 24);
	T.mem[address + 1] = (u8)(value >> 16);
	T.mem[address + 2] = (u8)(value >> 8);
	T.mem[address + 3] = (u8)value;
}

static void dispatch_t(void)
{
	const u32 mb = MB86_TORNE_MAILBOX_ADDRESS;
	u32 op = trd32(mb), arg0 = trd32(mb + 4), arg1 = trd32(mb + 8), arg2 = trd32(mb + 0xc);

	if (memcmp(T.mem + mb86_torne_target.hook_address, mb86_torne_target.hook_patch, mb86_torne_target.hook_len))
		return;	/* 結果は初期値 (0xFFFFFFFF) のまま */
	switch (op) {
	case MB86_TORNE_OP_READ: {
		unsigned int i;

		for (i = 0; i < arg1 && i < MB86_TORNE_READ_MAX_WORDS; i++)
			twr32(mb + 0x40 + i * 4, trd32(arg0 + i * 4));
		twr32(mb + 0x20, 0);
		break;
	}
	case MB86_TORNE_OP_WRITE:
		twr32(arg0, arg1);
		twr32(mb + 0x24, arg1);
		twr32(mb + 0x20, 0);
		break;
	case MB86_TORNE_OP_PUMP:
		twr32(mb + 0x24, arg0 - T.pump_lost);
		twr32(mb + 0x28, arg2 + arg0 * 512);
		twr32(mb + 0x20, T.pump_status);
		break;
	default:
		twr32(mb + 0x20, 5);
		break;
	}
}

static int mock_t_control(void *priv, u8 request_type, u16 value, u16 index, void *buf, u16 len, unsigned int timeout_ms)
{
	u32 address = ((u32)(value & 0xff00) << 8) | index;

	(void)priv;
	(void)timeout_ms;
	if (address + len > sizeof(T.mem))
		return -EIO;
	if (++T.calls == T.fail_at)
		return T.fail_ret;
	if (request_type == 0xc0) {
		unsigned int i;

		for (i = 0; i < len; ++i) {
			u32 a = address + i;

			if (a >= 0xfd8fe0u && a < 0xfd9000u) {
				u32 word = 0;

				if ((a & ~3u) == 0xfd8fe4u)
					word = 1;	/* 完了ビット */
				else if ((a & ~3u) == 0xfd8fe0u)
					word = T.i2c_status;
				else if ((a & ~3u) == 0xfd8ff0u)
					word = T.i2c_data;
				((u8 *)buf)[i] = (u8)(word >> (8 * (3 - (a & 3u))));
			} else {
				((u8 *)buf)[i] = T.mem[a];
			}
		}
		return len;
	}
	if (T.nouts < sizeof(T.outs) / sizeof(T.outs[0])) {
		T.outs[T.nouts].address = address;
		T.outs[T.nouts].len = len;
		T.nouts++;
	}
	if ((value & 1) && len == 8) {
		u32 val = (u32)((u8 *)buf)[0] << 24 | (u32)((u8 *)buf)[1] << 16 | (u32)((u8 *)buf)[2] << 8 | ((u8 *)buf)[3];
		u32 mask = (u32)((u8 *)buf)[4] << 24 | (u32)((u8 *)buf)[5] << 16 | (u32)((u8 *)buf)[6] << 8 | ((u8 *)buf)[7];

		twr32(address, (trd32(address) & ~mask) | (val & mask));
		return len;
	}
	memcpy(T.mem + address, buf, len);
	if (len == 4 && address == 0xfd8ff0u)
		T.i2c_data = (u8)((u32)((u8 *)buf)[0] << 24 | (u32)((u8 *)buf)[1] << 16 | (u32)((u8 *)buf)[2] << 8 | ((u8 *)buf)[3]);
	else if (len == 4 && address == 0xfd8fe4u)
		i2c_t_control((u8)((u32)((u8 *)buf)[0] << 24 | (u32)((u8 *)buf)[1] << 16 | (u32)((u8 *)buf)[2] << 8 | ((u8 *)buf)[3]));
	if (address == MB86_TORNE_TRIGGER_ADDRESS && value == MB86_TORNE_TRIGGER_VALUE)
		dispatch_t();
	return len;
}

static void mock_t_msleep(void *priv, unsigned int ms)
{
	(void)priv;
	(void)ms;
}

static u64 mock_t_now(void *priv)
{
	static u64 now;

	(void)priv;
	/* DiB の転送は回数が多く、1 回の呼び出しで大きく進めると選局の期限 (5000 ms) を
	 * 転送の途中経過だけで使い切ってしまうため、1 ms ずつ進める */
	return now += 1;
}

static void mock_t_log(void *priv, int level, const char *fmt, ...)
{
	(void)priv;
	(void)level;
	(void)fmt;
}

static const struct mb86_ops ops_t = { mock_t_control, mock_t_msleep, mock_t_now, mock_t_log, NULL, NULL };
static struct mb86_bridge bridge_t;

static void fresh_t(void)
{
	memset(&T, 0, sizeof(T));
	memset(&bridge_t, 0, sizeof(bridge_t));
	mb86_bridge_init(&bridge_t, &ops_t, NULL);
	memcpy(T.mem + 0x80000, "MB8AC018", 8);
	memcpy(T.mem + 0xf00000, "MB8AC018", 8);	/* 窓の変換先 (READ 操作で読む) */
	memcpy(T.mem + mb86_torne_target.signature_address, mb86_torne_target.signature, mb86_torne_target.signature_len);
	memcpy(T.mem + mb86_torne_target.hook_address, mb86_torne_target.hook_original, mb86_torne_target.hook_len);
	T.demod[896] = 0x01b3;	/* ベンダー ID */
	T.demod[897] = 0x8000;	/* デバイス ID */
	T.demod[568] = 0x35fe;	/* ロック状態 (信号/搬送波/同期/ロック、ステップ 5 と 7 の判定ビット込み) */
	T.demod[1284] = 2;	/* 自動探索の IRQ: FFT 成功 */
	T.tuner[0x1a] = 0x0227;	/* チューナー ID: 製品 2、P1G、MP001 */
}

static int out_index_t(u32 address, unsigned int len)
{
	unsigned int i;

	for (i = 0; i < T.nouts; ++i)
		if (T.outs[i].address == address && T.outs[i].len == len)
			return (int)i;
	return -1;
}

static void test_torne_program(void)
{
	u32 value = 0, sent = 0, next = 0;
	int hook_front, hook_back;
	bool present = false;

	/* 記述子の形: 署名あり (0xE9D94)、hook 8 バイト (0xE9E08)、body 316 バイト、郵便受け方式 */
	CHECK(MB86_TORNE_PROGRAM_BYTES == 316 && mb86_torne_target.body_len == 316 && mb86_torne_target.hook_len == 8);
	CHECK(mb86_torne_target.signature_address == 0xe9d94 && mb86_torne_target.hook_address == 0xe9e08);
	CHECK(mb86_torne_target.hook_write == MB86_HOOK_FRONT_FIRST);
	CHECK(mb86_torne_target.mailbox_address == MB86_TORNE_MAILBOX_ADDRESS);
	CHECK(mb86_torne_target.mailbox_ring_base == MB86_TORNE_RING_CPU && mb86_torne_target.mailbox_ring_size == 0x600000);

	fresh_t();
	CHECK(mb86_check_fresh(&bridge_t, &mb86_torne_target) == 0);
	T.mem[mb86_torne_target.signature_address] ^= 1;
	CHECK(mb86_check_fresh(&bridge_t, &mb86_torne_target) == -ENODEV);
	fresh_t();
	T.mem[mb86_torne_target.hook_address] ^= 0xff;
	CHECK(mb86_check_fresh(&bridge_t, &mb86_torne_target) == -EBUSY);

	/* 導入: 郵便受けの初期化 (リングは 0x80AE4000 / 0x600000) が hook より先で、hook は先頭側 → 後半の順 */
	fresh_t();
	CHECK(mb86_prog_install(&bridge_t, &mb86_torne_target) == 0);
	CHECK(trd32(MB86_TORNE_MAILBOX_ADDRESS + 0x10) == MB86_TORNE_RING_CPU);
	CHECK(trd32(MB86_TORNE_MAILBOX_ADDRESS + 0x14) == MB86_TORNE_RING_CPU + MB86_TORNE_RING_SIZE);
	CHECK(!memcmp(T.mem + mb86_torne_target.body_address, mb86_torne_program, MB86_TORNE_PROGRAM_BYTES));
	CHECK(!memcmp(T.mem + mb86_torne_target.hook_address, mb86_torne_target.hook_patch, 8));
	hook_front = out_index_t(mb86_torne_target.hook_address, 4);
	hook_back = out_index_t(mb86_torne_target.hook_address + 4, 4);
	CHECK(hook_front >= 0 && hook_back > hook_front);
	CHECK(out_index_t(MB86_TORNE_MAILBOX_ADDRESS + 0x10, 4) >= 0 &&
	      out_index_t(MB86_TORNE_MAILBOX_ADDRESS + 0x10, 4) < hook_front);

	/* 操作: PING の代替、読み出し、書き込み、ポンプ */
	CHECK(mb86_torne_ping(&bridge_t) == 0);
	CHECK(mb86_torne_read_word(&bridge_t, 0xf02008, &value) == 0 && value == 0);
	CHECK(mb86_torne_write_word(&bridge_t, 0xf02008, 0x12345678) == 0);
	CHECK(mb86_torne_read_word(&bridge_t, 0xf02008, &value) == 0 && value == 0x12345678);
	CHECK(mb86_torne_pump(&bridge_t, 16, 0x200000, MB86_TORNE_RING_CPU + 192, &sent, &next) == 0);
	CHECK(sent == 16 && next == MB86_TORNE_RING_CPU + 192 + 16 * 512);
	CHECK(mb86_torne_read_words(&bridge_t, 0xf00000, &value, MB86_TORNE_READ_MAX_WORDS + 1) == -EINVAL);

	/* 復元: hook は末尾側 → 先頭側の順で戻り、原状照合も通る */
	T.nouts = 0;
	CHECK(mb86_prog_remove(&bridge_t) == 0);
	hook_front = out_index_t(mb86_torne_target.hook_address, 4);
	hook_back = out_index_t(mb86_torne_target.hook_address + 4, 4);
	CHECK(hook_back >= 0 && hook_front > hook_back);
	CHECK(mb86_check_fresh(&bridge_t, &mb86_torne_target) == 0);

	/* カード: 検出は極性が逆 (bit10 が立っていないとき挿入) */
	fresh_t();
	CHECK(mb86_card_detect(&bridge_t, &mb86_torne_target, &present) == 0 && present);
	twr32(0xfea01c, 1u << 10);
	CHECK(mb86_card_detect(&bridge_t, &mb86_torne_target, &present) == 0 && !present);
	/* 専用列: リセット後は LINES のビット 1/2/3 が立ち、電源と BAUD が入る */
	CHECK(mb86_torne_card_reset(&bridge_t) == 0);
	CHECK(trd32(0xfea004) == 0xe && trd32(0xfea034) == 1 && trd32(0xfea008) == 0xba7f && trd32(0xfea018) == 0x1ff);
	CHECK(trd32(0xfea000) == 7 && trd32(0xfea020) == 9600);
	/* 電源切断の専用列: POWER 0、IRQ_MASK 1、LINES は部分更新で全ビットが落ち、ENABLE は 3 */
	CHECK(mb86_torne_card_power_down(&bridge_t) == 0);
	CHECK(trd32(0xfea034) == 0 && trd32(0xfea018) == 1 && trd32(0xfea004) == 0 && trd32(0xfea000) == 3);
}


/* 郵便受けの PUMP の失敗の区別と、選局の周波数の境界 */
static void test_torne_pump(void)
{
	struct mb86_torne_fe fe;
	u32 sent = 0, next = 0;
	unsigned int at;

	fresh_t();
	CHECK(mb86_torne_pump(&bridge_t, 16, 0x200000, MB86_TORNE_RING_CPU, &sent, &next) == -EINVAL);	/* 導入前 */
	CHECK(mb86_prog_install(&bridge_t, &mb86_torne_target) == 0);
	T.pump_status = 1;
	CHECK(mb86_torne_pump(&bridge_t, 16, 0x200000, MB86_TORNE_RING_CPU, &sent, &next) == -ETIMEDOUT);
	T.pump_status = 2;
	CHECK(mb86_torne_pump(&bridge_t, 16, 0x200000, MB86_TORNE_RING_CPU, &sent, &next) == -EIO);
	T.pump_status = 0;
	T.pump_lost = 8;
	CHECK(mb86_torne_pump(&bridge_t, 16, 0x200000, MB86_TORNE_RING_CPU, &sent, &next) == -EIO && sent == 8);
	T.pump_lost = 0;
	for (at = 1; at <= 7; ++at) {
		T.calls = 0;
		T.fail_at = at;
		T.fail_ret = -EPIPE;
		CHECK(mb86_torne_pump(&bridge_t, 16, 0x200000, MB86_TORNE_RING_CPU, &sent, &next) == -EPIPE && T.calls == at);
	}
	T.fail_at = 0;
	CHECK(mb86_torne_pump(&bridge_t, 16, 0x200000, MB86_TORNE_RING_CPU, &sent, &next) == 0 && sent == 16);
	memcpy(T.mem + mb86_torne_target.hook_address, mb86_torne_target.hook_original, mb86_torne_target.hook_len);
	CHECK(mb86_torne_pump(&bridge_t, 16, 0x200000, MB86_TORNE_RING_CPU, &sent, &next) == -EIO);

	fresh_t();
	CHECK(mb86_torne_board_open(&bridge_t) == 0 && mb86_torne_fe_init(&bridge_t, &fe) == 0);
	T.calls = 0;
	CHECK(mb86_torne_fe_tune_freq(&bridge_t, &fe, 469999) == -EINVAL && mb86_torne_fe_tune_freq(&bridge_t, &fe, 770001) == -EINVAL &&
	      T.calls == 0);
}

static void test_torne_board_frontend(void)
{
	struct mb86_torne_fe fe;
	bool locked = false;
	int cnr = -1, strength = 0;

	fresh_t();
	CHECK(mb86_torne_board_open(&bridge_t) == 0);
	/* I2C 初期化の値 (分周 0x08、クロック 0x3C) と USB ブロックの有効化 */
	CHECK(trd32(0xfd8ff4) == 0x08 && trd32(0xfd8fe8) == 0x3c);
	CHECK((trd32(0xfd8010) & 0x10) != 0 && (trd32(0xfd8014) & 0x10) == 0);
	/* クロック設定は上位 16 ビットへ書く */
	CHECK(trd32(0xf1010c) == 0x82010000 && trd32(0xf10118) == 0xffff0000);
	CHECK(mb86_torne_fe_init(&bridge_t, &fe) == 0);
	CHECK(mb86_torne_fe_tune(&bridge_t, &fe, 27) == 0);
	CHECK(mb86_torne_fe_tune(&bridge_t, &fe, 12) == -EINVAL);
	CHECK(mb86_torne_fe_status(&bridge_t, &fe, &locked, &cnr, &strength) == 0 && locked);
	/* 取り込み: 設定列の後にリング基底と大きさが入り、wptr は 0xD02038 から読む */
	CHECK(mb86_torne_cap_start(&bridge_t) == 0);
	CHECK(trd32(0xd02020) == MB86_TORNE_RING_BUS && trd32(0xd02024) == MB86_TORNE_RING_SIZE);
	CHECK(trd32(0xd01044) == 0x00bc0000);
	CHECK(mb86_torne_cap_run(&bridge_t) == 0);
	CHECK(trd32(0xd02010) == 0x02000000);
	/* CPU から FIFO へ書くので、EP1 を DMA モード (ビット 17) にしない */
	CHECK((trd32(0xfdbc14) & 0x20000) == 0);
	twr32(0xd02038, MB86_TORNE_RING_SIZE + 192);
	{
		u32 pos = 0;

		CHECK(mb86_torne_cap_wptr(&bridge_t, &pos) == 0 && pos == 192);
	}
	CHECK(mb86_torne_cap_set_rptr(&bridge_t, 192) == 0 && trd32(0xd0202c) == 192);
	CHECK(mb86_torne_cap_set_rptr(&bridge_t, 100) == -EINVAL);
	CHECK(mb86_torne_cap_stop(&bridge_t) == 0);
	CHECK(trd32(0xd01020) == 0x02000000);
}

static void test_xz_board_frontend(void)
{
	bool locked = false;
	u32 raw = 0, wptr = 0;

	fresh_x();
	/* SoC 表 (9 件): クロックゲートは上位半語、0xFD8010 は type 0、0xFD8FE8 は type 6 */
	CHECK(mb86_xz_board_open(&bridge_x) == 0);
	CHECK(xrd32(0xf10118) == 0xffff0000);
	CHECK(xrd32(0xfd8010) == 0x00000010);
	CHECK(xrd32(0xfd8fe8) == 0x0000003c);
	CHECK(xrd32(0xf10018) >> 16 == 0x10e4);	/* type 5: 0x1000 を足してから半語を書く */

	/* フロントエンド: 初期化表と選局表が模型のレジスタへ届く */
	CHECK(mb86_xz_fe_init(&bridge_x) == 0);
	CHECK(X.demod_t[0x0f] == 0x34 && X.demod_t[0x03] == 0x90);
	CHECK(X.demod_s[0x17] == 0x01);
	CHECK(mb86_xz_fe_tune(&bridge_x, 27) == 0);
	/* ch27: 557143 kHz × 64 / 1000 = 35657 = 0x8B49 (0x14 が下位、0x15 が上位) */
	CHECK(X.tuner[0x14] == 0x49 && X.tuner[0x15] == 0x8b);
	CHECK(mb86_xz_fe_tune(&bridge_x, 63) == -EINVAL);
	X.demod_t[0xb0] = 0x08;
	CHECK(mb86_xz_fe_locked(&bridge_x, &locked) == 0 && locked);
	X.demod_t[0x8b] = 0x12;
	X.demod_t[0x8c] = 0x34;
	X.demod_t[0x8d] = 0x56;
	CHECK(mb86_xz_fe_signal_raw(&bridge_x, &raw) == 0 && raw == 0x123456);
	CHECK(mb86_xz_fe_sleep(&bridge_x) == 0 && X.demod_s[0x17] == 0x01);

	/* 取り込みは FZ と共通 (同じ橋で動く) */
	CHECK(mb86_fz_cap_start(&bridge_x) == 0);
	xwr32(0xd02028, 12345);
	CHECK(mb86_fz_cap_wptr(&bridge_x, &wptr) == 0 && wptr == 12345);
	CHECK(mb86_fz_cap_set_rptr(&bridge_x, 192 * 7) == 0 && xrd32(0xd0202c) == 192 * 7);
	CHECK(mb86_fz_cap_run(&bridge_x) == 0 && xrd32(0xd02010) == 0x02000000);
	CHECK(mb86_fz_cap_stop(&bridge_x) == 0 && xrd32(0xd02010) == 0x04000000);
}

int main(void)
{
	test_link();
	test_check_fresh();
	test_program();
	test_exchange();
	test_i2c();
	test_card();
	test_board();
	test_frontend();
	test_pump();
	test_dt295_program();
	test_dt295_card();
	test_dt295_board_frontend();
	test_dt295_tune();
	test_dt295_capture();
	test_xz_program();
	test_xz_board_frontend();
	test_xz_pump();
	test_xz_tune();
	test_xz_board_card();
	test_torne_program();
	test_torne_pump();
	test_torne_board_frontend();
	printf("%d checks, %d failed\n", checks, fails);
	return fails ? 1 : 0;
}
