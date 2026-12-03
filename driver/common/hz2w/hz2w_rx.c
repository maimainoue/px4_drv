// SPDX-License-Identifier: GPL-2.0-only
/*
 * hz2w_rx.c - GV-MVP/HZ2W の受信の共通層 (hz2w_rx.h を参照)
 *
 * 要求の列と値は、musemugi1980/rechz2w (MIT、Copyright (c) 2026 musemugi1980) の internal/frontend と
 * internal/stream、同氏が出典とした waya0125/recgvmvp の internal/sonylj (MIT) と
 * i4M1k0SU/DTH10-series-driver の mj10x.rs (MIT) の初期化表、docs/devices/hz2w_records.md の実機の確認による。
 * 初期化表の値の MIT のライセンス文は、hz2w_auth.c の冒頭のものと同じ。
 * 試験 (tests/hz2w_rx_test.c) は、rechz2w が同じ手順で出す要求の列と 1 件ずつ突き合わせる。
 */
#include "hz2w_rx.h"
#include "hz2w_auth.h"
#include "hz2w_internal.h"

/* 生 I2C の論理ターゲット。書き込みの先頭バイトが I2C の 8 ビットアドレスになる。 */
#define RAW_I2C_TARGET 0xf0
/* チューナーの I2C アドレス (復調器のレジスタ 0xfe の中継の先) */
#define TUNER_ADDR 0xc0
#define REG_RELAY 0xfe
/* 電源の I2C アドレス。[0x80, 0x05, 値, 0x00] で、値 0x03 が入、0x00 が切。 */
#define POWER_CHIP 0x80

#define DEMOD_REG_AGC1 0x01
#define DEMOD_REG_1C 0x1c
#define DEMOD_REG_1E 0x1e
#define DEMOD_REG_1F 0x1f
#define DEMOD_REG_AGC23 0x23
#define DEMOD_REG_CNR 0x8b
#define DEMOD_REG_LOCK80 0x80
#define DEMOD_REG_LOCKB0 0xb0

/* 復調器の初期化表。ベンダーの BDA ドライバーが open 時に書く値の記録による。 */
static const u8 demod_init_table[][2] = {
	{ 0x03, 0x80 }, { 0x09, 0x10 }, { 0x11, 0x26 }, { 0x12, 0x0c }, { 0x13, 0x2b },
	{ 0x14, 0x40 }, { 0x16, 0x00 }, { 0x1c, 0x3a }, { 0x1d, 0xa0 }, { 0x1e, 0xa8 },
	{ 0x1f, 0xa8 }, { 0x30, 0x00 }, { 0x31, 0x0d }, { 0x32, 0x79 }, { 0x34, 0x0f },
	{ 0x38, 0x00 }, { 0x39, 0x94 }, { 0x3a, 0x20 }, { 0x3b, 0x21 }, { 0x3c, 0x3f },
	{ 0x71, 0x00 }, { 0x75, 0x22 }, { 0x76, 0x08 }, { 0x77, 0x01 }, { 0x7d, 0x08 },
	{ 0xef, 0x01 },
};

/* チューナー (中継 0xc0 の先) の初期化表 */
static const u8 tuner_init_table[][2] = {
	{ 0x2c, 0x34 }, { 0x4d, 0x40 }, { 0x7f, 0x02 }, { 0x9a, 0x52 }, { 0x48, 0x5a },
	{ 0x76, 0x1a }, { 0x6a, 0x48 }, { 0x64, 0x28 }, { 0x66, 0xe6 }, { 0x35, 0x0e },
	{ 0x7e, 0x01 }, { 0x0b, 0x44 }, { 0x0c, 0x00 }, { 0x10, 0x00 }, { 0x12, 0xca },
	{ 0x16, 0x90 }, { 0x32, 0x36 }, { 0xd8, 0x18 }, { 0x05, 0x01 },
};

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

static int raw_write(struct asv5211_bridge *b, const u8 *data, u8 len)
{
	return asv5211_i2c_write(b, RAW_I2C_TARGET, data, len, false);
}

static int demod_write(struct asv5211_bridge *b, u8 demod, u8 reg, u8 value)
{
	const u8 data[3] = { demod, reg, value };

	return raw_write(b, data, sizeof(data));
}

static int demod_read(struct asv5211_bridge *b, u8 demod, u8 reg, u8 *out, u8 len)
{
	const u8 data[2] = { demod, reg };
	int ret = asv5211_i2c_write(b, RAW_I2C_TARGET, data, sizeof(data), true);

	if (ret)
		return ret;
	return asv5211_i2c_raw_read(b, RAW_I2C_TARGET, out, len);
}

/* 復調器のレジスタ 0xfe の中継で、チューナーのレジスタへ書く */
static int tuner_write(struct asv5211_bridge *b, u8 demod, u8 reg, u8 value)
{
	const u8 data[5] = { demod, REG_RELAY, TUNER_ADDR, reg, value };

	return raw_write(b, data, sizeof(data));
}

static int tuner_select(struct asv5211_bridge *b, u8 demod)
{
	const u8 data[4] = { demod, REG_RELAY, TUNER_ADDR, 0xff };

	return raw_write(b, data, sizeof(data));
}

static int power(struct asv5211_bridge *b, bool on)
{
	const u8 data[4] = { POWER_CHIP, 0x05, on ? 0x03 : 0x00, 0x00 };

	return raw_write(b, data, sizeof(data));
}

static int write_demod_table(struct asv5211_bridge *b, u8 demod)
{
	unsigned int i;

	for (i = 0; i < ARRAY_LEN(demod_init_table); i++) {
		int ret = demod_write(b, demod, demod_init_table[i][0], demod_init_table[i][1]);

		if (ret)
			return ret;
	}
	return 0;
}

int hz2w_rx_uhf_channel_hz(unsigned int channel, u32 *hz)
{
	if (channel < 13 || channel > 62 || !hz)
		return -EINVAL;
	/* 473.142857 MHz から 6 MHz おき */
	*hz = 473000000u + 142857u + (channel - 13) * 6000000u;
	return 0;
}

u16 hz2w_rx_freq_code(u32 hz)
{
	const u32 khz = hz / 1000;

	return (u16)((khz * 64 + 500) / 1000);
}

int hz2w_rx_demod_init(struct asv5211_bridge *b, unsigned int tuner)
{
	const u8 demod = HZ2W_RX_DEMOD_ADDR(tuner);
	unsigned int i;
	int ret;

	if (!demod)
		return -EINVAL;
	ret = power(b, true);
	if (ret)
		return ret;
	b->ops->msleep(b->priv, 110);
	ret = tuner_select(b, demod);
	if (ret)
		return ret;
	ret = write_demod_table(b, demod);
	if (ret)
		return ret;
	ret = tuner_select(b, demod);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_LEN(tuner_init_table); i++) {
		ret = tuner_write(b, demod, tuner_init_table[i][0], tuner_init_table[i][1]);
		if (ret)
			return ret;
	}
	/* 初期化の最後の 0x1c は、系統で値が違う (ベンダーの記録: 0x30 は 0x2a、0x34 は 0x3a) */
	ret = demod_write(b, demod, DEMOD_REG_1C, tuner == 0 ? 0x2a : 0x3a);
	if (ret)
		return ret;
	ret = tuner_write(b, demod, 0x10, 0x40);
	if (ret)
		return ret;
	/* 0x34 は、ベンダーが初期化表を 2 回実行する。1 回だけだとロックしない (0x80=0xaf、0xb0=0xa0 のまま)。 */
	if (tuner == 1) {
		ret = write_demod_table(b, demod);
		if (ret)
			return ret;
	}
	return power(b, false);
}

/*
 * 解除で、1 系統目へ送るカードのセッションの命令 (ワイヤ形式。ビットを反転すると T=1 のブロックになる)。
 * ベンダーの解除の順序 (IFS 要求、カード情報、シード、末尾の 9 バイト) を、そのまま再現する。
 */
static const u8 unlock_cmd_ifs[5] = { 0x00, 0x83, 0x80, 0x7f, 0x7c };
static const u8 unlock_cmd_card_info[9] = { 0x00, 0x00, 0xa0, 0x09, 0x4c, 0x00, 0x00, 0x00, 0xe5 };
static const u8 unlock_cmd_final[9] = { 0x00, 0x02, 0xa0, 0x09, 0x0c, 0x00, 0x00, 0x00, 0xa7 };

#define ASIE_ADDR_TUNER0 0x4a
#define ASIE_ADDR_TUNER1 0x4c
#define ASIE_REG_CMD 0x00
#define ASIE_REG_LEN 0x02
#define ASIE_REG_PAGE 0x3a
#define ASIE_REG_LEN_HI 0x38
#define ASIE_REG_BUFFER 0x40
#define ASIE_CARD_PAGE_SIZE 64
#define UNLOCK_COMMAND_WAIT_MS 100

/* カードのコマンドブロックの書き込み (64 バイトごとにページを切り替える)。実行は、末尾のレジスタ 0x00 = 0x0a */
static int asie_block_write(struct asv5211_bridge *b, u8 addr, const u8 *data, u8 len)
{
	unsigned int i;
	int ret = asv5211_guarded_write(b, addr, ASIE_REG_LEN, len);

	if (ret)
		return ret;
	ret = asv5211_guarded_write(b, addr, ASIE_REG_LEN_HI, 0);
	if (ret)
		return ret;
	for (i = 0; i < len; i++) {
		if (i % ASIE_CARD_PAGE_SIZE == 0) {
			ret = asv5211_guarded_write(b, addr, ASIE_REG_PAGE, (u8)(i / ASIE_CARD_PAGE_SIZE));
			if (ret)
				return ret;
		}
		ret = asv5211_guarded_write(b, addr, (u8)(ASIE_REG_BUFFER + i % ASIE_CARD_PAGE_SIZE), data[i]);
		if (ret)
			return ret;
	}
	return asv5211_guarded_write(b, addr, ASIE_REG_CMD, 0x0a);
}

static int unlock_card_command(struct asv5211_bridge *b, u8 addr, const u8 *wire, u8 len)
{
	int ret = asv5211_guarded_write(b, addr, ASIE_REG_CMD, 0x0c);

	if (ret)
		return ret;
	ret = asie_block_write(b, addr, wire, len);
	if (ret)
		return ret;
	b->ops->msleep(b->priv, UNLOCK_COMMAND_WAIT_MS);
	return 0;
}

/* チューナー直接 I2C の認証: [0xc0, 0x00] を stop なしで書き、4 バイトの問いを読み、8 バイトの答えを書く */
static int tuner_auth(struct asv5211_bridge *b)
{
	static const u8 probe[2] = { TUNER_ADDR, 0x00 };
	u8 challenge[HZ2W_AUTH_CHALLENGE_SIZE];
	u8 data[2 + HZ2W_AUTH_RESPONSE_SIZE] = { TUNER_ADDR, 0x10 };
	int ret = asv5211_i2c_write(b, RAW_I2C_TARGET, probe, sizeof(probe), true);

	if (ret)
		return ret;
	ret = asv5211_i2c_raw_read(b, RAW_I2C_TARGET, challenge, sizeof(challenge));
	if (ret)
		return ret;
	hz2w_auth_response(challenge, data + 2);
	return raw_write(b, data, sizeof(data));
}

int hz2w_rx_unlock(struct asv5211_bridge *b)
{
	static const u8 addrs[HZ2W_RX_TUNERS] = { ASIE_ADDR_TUNER0, ASIE_ADDR_TUNER1 };
	unsigned int i, j;
	int ret = unlock_card_command(b, ASIE_ADDR_TUNER0, unlock_cmd_ifs, sizeof(unlock_cmd_ifs));

	if (ret)
		return ret;
	ret = unlock_card_command(b, ASIE_ADDR_TUNER0, unlock_cmd_card_info, sizeof(unlock_cmd_card_info));
	if (ret)
		return ret;
	for (i = 0; i < HZ2W_RX_TUNERS; i++) {
		/* シードは全部 0 (レジスタ 0x10-0x1f)。0 を書いても、ガード付きで書かないと設定されない。 */
		for (j = 0; j < 16; j++) {
			ret = asv5211_guarded_write(b, addrs[i], (u8)(0x10 + j), 0);
			if (ret)
				return ret;
		}
		ret = asv5211_reg_write(b, addrs[i], 0x05, 0xa0);
		if (ret)
			return ret;
		ret = tuner_auth(b);
		if (ret)
			return ret;
	}
	return unlock_card_command(b, ASIE_ADDR_TUNER0, unlock_cmd_final, sizeof(unlock_cmd_final));
}

int hz2w_rx_tune(struct asv5211_bridge *b, unsigned int tuner, u32 hz)
{
	const u8 demod = HZ2W_RX_DEMOD_ADDR(tuner);
	u16 code;
	int ret;
	unsigned int i;

	if (!demod || hz < HZ2W_RX_FREQ_MIN_HZ || hz > HZ2W_RX_FREQ_MAX_HZ)
		return -EINVAL;
	code = hz2w_rx_freq_code(hz);
	/* 選局のたびに、チューナー直接 I2C の認証を行う */
	ret = tuner_auth(b);
	if (ret)
		return ret;
	ret = power(b, true);
	if (ret)
		return ret;
	/* チューナー 1 は、選局の直前に復調器の初期化表を、もう一度実行する (電源が入っている間に行う) */
	if (tuner == 1) {
		ret = write_demod_table(b, demod);
		if (ret)
			return ret;
	}
	ret = demod_write(b, demod, DEMOD_REG_1E, 0xa8);
	if (ret)
		return ret;
	ret = demod_write(b, demod, DEMOD_REG_1F, 0xa8);
	if (ret)
		return ret;
	{
		/* 9 ステップ (recgvmvp の TuneISDBT と、実機でロックを再現した手順で同じ)。0 は復調器、1 はチューナー。 */
		const struct {
			u8 to_tuner, reg, value;
		} steps[] = {
			{ 0, 0x25, 0x00 }, { 0, 0x23, 0x4d }, { 1, 0x11, 0x00 }, { 1, 0x13, 0x15 },
			{ 1, 0x14, (u8)code }, { 1, 0x15, (u8)(code >> 8) }, { 1, 0x11, 0x02 },
			{ 0, DEMOD_REG_AGC1, 0x40 }, { 0, 0x23, 0x4c },
		};

		for (i = 0; i < ARRAY_LEN(steps); i++) {
			ret = steps[i].to_tuner ? tuner_write(b, demod, steps[i].reg, steps[i].value)
						: demod_write(b, demod, steps[i].reg, steps[i].value);
			if (ret)
				return ret;
		}
	}
	ret = demod_write(b, demod, DEMOD_REG_1E, 0x80);
	if (ret)
		return ret;
	ret = demod_write(b, demod, DEMOD_REG_1F, 0x08);
	if (ret)
		return ret;
	/* 9 ステップの最後の 2 つ (ステップ 8 と 9) を、もう 1 回 */
	ret = demod_write(b, demod, DEMOD_REG_AGC1, 0x40);
	if (ret)
		return ret;
	ret = demod_write(b, demod, DEMOD_REG_AGC23, 0x4c);
	if (ret)
		return ret;
	return power(b, false);
}

int hz2w_rx_lock(struct asv5211_bridge *b, unsigned int tuner, bool *locked, u8 *reg80, u8 *regb0)
{
	const u8 demod = HZ2W_RX_DEMOD_ADDR(tuner);
	u8 v80 = 0, vb0 = 0;
	int ret;

	if (!demod || !locked)
		return -EINVAL;
	ret = demod_read(b, demod, DEMOD_REG_LOCK80, &v80, 1);
	if (ret)
		return ret;
	ret = demod_read(b, demod, DEMOD_REG_LOCKB0, &vb0, 1);
	if (ret)
		return ret;
	if (reg80)
		*reg80 = v80;
	if (regb0)
		*regb0 = vb0;
	*locked = (v80 & 0x3f) == 0 && (vb0 & 0x0f) >= 8;
	return 0;
}

int hz2w_rx_wait_lock(struct asv5211_bridge *b, unsigned int tuner, unsigned int timeout_ms,
		      u8 *reg80, u8 *regb0)
{
	/* 期限は 1 回だけ決める (読み出しや待ちで延ばさない) */
	const u64 deadline = b->ops->now_ms(b->priv) + timeout_ms;

	for (;;) {
		bool locked = false;
		int ret = hz2w_rx_lock(b, tuner, &locked, reg80, regb0);
		const u64 now = b->ops->now_ms(b->priv);

		if (ret)
			return ret;
		/* 読み出しが期限を過ぎて返ったときは、ロックを観測できていても成功にしない (期限は 1 回の読み出しの途中でも延びない) */
		if (locked && now <= deadline)
			return 0;
		if (now >= deadline)
			return -ETIMEDOUT;
		b->ops->msleep(b->priv, HZ2W_RX_LOCK_POLL_MS);
	}
}

int hz2w_rx_cnr_raw(struct asv5211_bridge *b, unsigned int tuner, u32 *raw)
{
	const u8 demod = HZ2W_RX_DEMOD_ADDR(tuner);
	u8 v[3];
	int ret;

	if (!demod || !raw)
		return -EINVAL;
	ret = demod_read(b, demod, DEMOD_REG_CNR, v, sizeof(v));
	if (ret)
		return ret;
	*raw = ((u32)v[0] << 16) | ((u32)v[1] << 8) | v[2];
	return 0;
}

u32 hz2w_rx_cnr_centi_db(u32 raw)
{
	/* 32.0 - raw / 2000.0 dB を 5〜35 dB に丸める (recgvmvp の CNApproxDB と同じ換算)。生の値が 0 なら 25 dB。 */
	const u32 drop = raw / 20;

	if (!raw)
		return 2500;
	if (drop >= 2700)
		return 500;
	return 3200 - drop;
}

int hz2w_rx_stream_start(struct asv5211_bridge *b, unsigned int tuner)
{
	static const struct {
		u8 reg, value;
		u16 index;
	} writes[] = {
		/* wIndex の意味は未確定。ベンダーの記録の値のまま再現する。 */
		{ 0x3f, 0x00, 0x000f }, { 0x41, 0x1f, 0x00ff }, { 0x43, 0x1f, 0x00ff },
	};
	u8 table[66];
	u8 buf[3];
	u8 status[1];
	unsigned int i;
	int ret;

	if (tuner >= HZ2W_RX_TUNERS)
		return -EINVAL;
	/* フィルタ表の読み出し (状態 + 65 バイト)。値は使わないが、ベンダーの順序に含まれる。 */
	ret = asv5211_ctl_in(b, 0x04, (u16)(tuner << 7), 0, table, sizeof(table));
	if (ret)
		return ret;
	if (table[0] != 1)
		return -EIO;
	/* フィルタのリセット。応答の 1 バイトの意味は未確認のため、状態としては見ない。 */
	ret = asv5211_ctl_in(b, 0x09, (u16)(tuner | 0x100), 0, status, sizeof(status));
	if (ret)
		return ret;
	b->ops->msleep(b->priv, 150);
	for (i = 0; i < sizeof(writes) / sizeof(writes[0]); i++) {
		/* チューナー 1 のレジスタは、0x80 のビットを立てる */
		const u8 reg = (u8)(writes[i].reg | (tuner == 1 ? 0x80 : 0));

		ret = asv5211_ctl_in(b, 0x05, (u16)(reg | (writes[i].value << 8)), writes[i].index, buf, sizeof(buf));
		if (ret)
			return ret;
		if (buf[0] != 1)
			return -EIO;
	}
	/* 開始後の状態の読み出し。ベンダーは初回のバルク転送の後に送る。 */
	return asv5211_ctl_in(b, 0x06, (u16)tuner, 0, status, sizeof(status));
}

int hz2w_rx_stream_stop(struct asv5211_bridge *b, unsigned int tuner)
{
	u8 status[1];

	if (tuner >= HZ2W_RX_TUNERS)
		return -EINVAL;
	return asv5211_ctl_in(b, 0x07, (u16)tuner, 0, status, sizeof(status));
}
