// SPDX-License-Identifier: GPL-2.0-only
/*
 * mactv_core.c - I-O DATA GV-MACTV の基板の起動、フロントエンド (Sony SMT-MJ110)、
 * TS の開始と停止、内蔵カードの初期化。
 *
 * 手順と値は recasv (musemugi1980/recasv) の GV-MACTV 実機確認による。
 * この基板の確定事項:
 *   - チューナーへの書き込みは復調器の中継 (ターゲット 0x30、先頭 [fe c0]) で送る。
 *     生ターゲット 0xf0 の経路は届かない (実機で確認)。
 *   - 電源チップは無く、フロントエンドの電源は GPIO 列だけが担う。
 *   - ASIC (0x48) はフロントエンドの電源が入った後、GPIO bit4 を High へ戻す
 *     リセットのパルスを送ったときだけ応答する (bit4 が ASIC のリセット線で Low 有効。
 *     FE 電源列の最初の書き込みが bit4 を Low にする)。
 *   - 要求 0x19 (生 I2C 読み) は純正 firmware で制御パイプが固まるため、この層では使わない。
 */
#include "mactv_core.h"
#include "asv5211_internal.h"

#define DEMOD_ADDR 0x30

#define REQ_CUSTOMER_INFO 0x0c
#define REQ_FILTER_READ 0x04
#define REQ_FILTER_WRITE 0x05
#define REQ_STREAM_START 0x06
#define REQ_STREAM_STOP 0x07
#define REQ_FILTER_RESET 0x09
#define REQ_REQ21 0x21
#define REQ_REQ23 0x23

#define STEP(ret, expr)                                                                       \
	do {                                                                                  \
		if (!(ret))                                                                   \
			(ret) = (expr);                                                       \
	} while (0)

static void wait_ms(struct asv5211_bridge *b, unsigned int ms)
{
	b->ops->msleep(b->priv, ms);
}

static int demod_write(struct asv5211_bridge *b, u8 reg, u8 value)
{
	return asv5211_reg_write(b, DEMOD_ADDR, reg, value);
}

static int demod_read(struct asv5211_bridge *b, u8 reg, u8 *value)
{
	return asv5211_reg_read(b, DEMOD_ADDR, reg, value);
}

/* チューナーへのフレームは復調器の中継で送る (先頭に fe c0 を付ける)。 */
static int tuner_frame(struct asv5211_bridge *b, const u8 *bytes, unsigned int n)
{
	u8 frame[8];

	if (n + 2 > sizeof(frame))
		return -EINVAL;
	frame[0] = 0xfe;
	frame[1] = 0xc0;
	memcpy(frame + 2, bytes, n);
	return asv5211_i2c_write(b, DEMOD_ADDR, frame, (u8)(n + 2), false);
}

static int tuner_write(struct asv5211_bridge *b, u8 reg, u8 value)
{
	const u8 bytes[2] = { reg, value };

	return tuner_frame(b, bytes, sizeof(bytes));
}

/* 復調器の初期化表 (25 書き込み。2 回送る。0x34 の値を含む表全体が実機の形) */
static const u8 demod_init[][2] = {
	{ 0x03, 0x80 }, { 0x09, 0x10 }, { 0x11, 0x26 }, { 0x12, 0x0c }, { 0x13, 0x2b },
	{ 0x14, 0x40 }, { 0x16, 0x00 }, { 0x1c, 0x2a }, { 0x1d, 0xa0 }, { 0x1e, 0xa8 },
	{ 0x1f, 0xa8 }, { 0x30, 0x00 }, { 0x31, 0x0d }, { 0x32, 0x79 }, { 0x34, 0x0f },
	{ 0x38, 0x00 }, { 0x39, 0x94 }, { 0x3a, 0x20 }, { 0x3b, 0x21 }, { 0x3c, 0x3f },
	{ 0x71, 0x00 }, { 0x75, 0x22 }, { 0x77, 0x01 }, { 0x7d, 0x80 }, { 0xef, 0x01 },
};

/* チューナーの初期化表 (19 書き込み) */
static const u8 tuner_init[][2] = {
	{ 0x2c, 0x34 }, { 0x4d, 0x40 }, { 0x7f, 0x02 }, { 0x9a, 0x52 }, { 0x48, 0x5a },
	{ 0x76, 0x1a }, { 0x6a, 0x48 }, { 0x64, 0x28 }, { 0x66, 0xe6 }, { 0x35, 0x0e },
	{ 0x7e, 0x01 }, { 0x0b, 0x44 }, { 0x0c, 0x00 }, { 0x10, 0x00 }, { 0x12, 0xca },
	{ 0x16, 0x90 }, { 0x32, 0x36 }, { 0xd8, 0x18 }, { 0x05, 0x01 },
};

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

static int demod_init_all(struct asv5211_bridge *b)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_LEN(demod_init); i++)
		STEP(ret, demod_write(b, demod_init[i][0], demod_init[i][1]));
	return ret;
}

/*
 * フロントエンドの電源と初期化。
 * 純正ドライバーの起動時に送る GPIO 3 つ (start() の分) は、実機で省略できることを
 * 確認したため送らない (有無の全 8 通りで ASIC の応答と受信が変わらなかった)。
 */
static int frontend_init(struct asv5211_bridge *b)
{
	/* FE 電源の GPIO 列: (値, マスク, 待ち ms) */
	static const struct {
		u8 value;
		u8 mask;
		unsigned int wait;
	} power[] = {
		{ 0x08, 0x7c, 50 },
		{ 0x00, 0x08, 70 },
		{ 0x60, 0x60, 30 },
		{ 0x04, 0x04, 10 },
	};
	const u8 ff = 0xff;
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_LEN(power); i++) {
		STEP(ret, asv5211_gpio(b, false, power[i].value, power[i].mask, NULL));
		if (ret)
			return ret;
		wait_ms(b, power[i].wait);
	}
	/* 初期化: ff フレーム → 復調表 → ff フレーム → チューナー表 → チューナー 0x10=0x40 → 500 ms → 復調表 (2 回目) */
	STEP(ret, tuner_frame(b, &ff, 1));
	STEP(ret, demod_init_all(b));
	STEP(ret, tuner_frame(b, &ff, 1));
	for (i = 0; i < ARRAY_LEN(tuner_init); i++)
		STEP(ret, tuner_write(b, tuner_init[i][0], tuner_init[i][1]));
	STEP(ret, tuner_write(b, 0x10, 0x40));
	if (ret)
		return ret;
	wait_ms(b, 500);
	return demod_init_all(b);
}

/*
 * ASIC のリセットと版の確認。フロントエンドの初期化が済んでから呼ぶこと
 * (FE 電源列が bit4 を Low にしており、mask 0x11 のパルスが最後に High へ戻す)。
 * 待ち時間は HZ2W のパルス (25/25/50 ms) と異なり、実機で確認した 50/50/100 ms を使う。
 */
static int asic_reset(struct asv5211_bridge *b)
{
	static const struct {
		u8 value;
		unsigned int wait;
	} pulse[] = {
		{ 0xff, 50 },
		{ 0x00, 50 },
		{ 0xff, 100 },
	};
	u8 aux[1];
	u8 version = 0;
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_LEN(pulse); i++) {
		STEP(ret, asv5211_gpio(b, false, pulse[i].value, 0x11, NULL));
		if (ret)
			return ret;
		wait_ms(b, pulse[i].wait);
	}
	/* 0x23 と 0x21 は応答が状態バイトだけ (長く取ると STALL する) */
	STEP(ret, asv5211_ctl_in(b, REQ_REQ23, MACTV_ASIE_ADDR, 0, aux, sizeof(aux)));
	STEP(ret, asv5211_ctl_in(b, REQ_REQ21, 0x0100, 0, aux, sizeof(aux)));
	if (ret)
		return ret;
	ret = asv5211_reg_read(b, MACTV_ASIE_ADDR, 0x09, &version);
	if (ret) {
		b->ops->log(b->priv, ASV5211_LOG_ERR, "card interface IC does not respond (%d)", ret);
		return ret;
	}
	if (version != 0x06) {
		b->ops->log(b->priv, ASV5211_LOG_ERR, "unexpected card interface IC version 0x%02x", version);
		return -ENODEV;
	}
	return 0;
}

int mactv_board_open(struct asv5211_bridge *b)
{
	u8 info[58];
	int ret;

	ret = asv5211_ctl_in(b, REQ_CUSTOMER_INFO, 0, 0, info, sizeof(info));
	if (ret)
		return ret;
	/* +0x02 に VID/PID がビッグエンディアンで入る (応答の先頭 1 バイトは状態) */
	if (info[0] != 1 || info[3] != 0x04 || info[4] != 0xbb || info[5] != 0x05 || info[6] != 0x23) {
		b->ops->log(b->priv, ASV5211_LOG_ERR, "unexpected board information");
		return -ENODEV;
	}
	ret = frontend_init(b);
	if (ret)
		return ret;
	return asic_reset(b);
}

void mactv_board_close(struct asv5211_bridge *b)
{
	u8 aux[1];

	/* HZ2W の閉じる手順を、この機種の ASIC のアドレスで送る形 (実機で確認)。 */
	asv5211_ctl_in(b, REQ_STREAM_STOP, 0, 0, aux, sizeof(aux));
	asv5211_reg_write(b, MACTV_ASIE_ADDR, 0x80, 0x00);
	asv5211_reg_write(b, MACTV_ASIE_ADDR, 0x04, 0x00);
	asv5211_reg_write(b, MACTV_ASIE_ADDR, 0x00, 0x00);
	asv5211_ctl_in(b, REQ_REQ21, 0, 0, aux, sizeof(aux));
	asv5211_gpio(b, false, 0x00, 0xd4, NULL);
	asv5211_gpio(b, false, 0x08, 0x08, NULL);
}

int mactv_tune(struct asv5211_bridge *b, unsigned int freq_khz)
{
	/* PLL の値 V = (kHz × 64 + 500) / 1000 (ch27 の 557143 kHz で 35657) */
	const u16 v = (u16)((freq_khz * 64 + 500) / 1000);
	const u8 pll[4] = { 0x14, (u8)(v & 0xff), 0x15, (u8)(v >> 8) };
	int ret = 0;

	STEP(ret, demod_write(b, 0x1c, 0x3a));	/* セレクタ */
	STEP(ret, demod_write(b, 0x1e, 0xa8));	/* TS 出力を止める */
	STEP(ret, demod_write(b, 0x1f, 0xa8));
	STEP(ret, demod_write(b, 0x25, 0x00));
	STEP(ret, demod_write(b, 0x23, 0x4d));
	STEP(ret, tuner_write(b, 0x11, 0x00));
	STEP(ret, tuner_write(b, 0x13, 0x15));
	/* PLL は reg 0x14 = 下位、0x15 = 上位を 1 フレームで送る */
	STEP(ret, tuner_frame(b, pll, sizeof(pll)));
	STEP(ret, tuner_write(b, 0x11, 0x02));
	STEP(ret, demod_write(b, 0x01, 0x40));
	STEP(ret, demod_write(b, 0x23, 0x4c));
	STEP(ret, demod_write(b, 0x1e, 0x80));	/* TS 出力を出す */
	STEP(ret, demod_write(b, 0x1f, 0x08));
	STEP(ret, demod_write(b, 0x01, 0x40));
	STEP(ret, demod_write(b, 0x23, 0x4c));
	return ret;
}

int mactv_is_locked(struct asv5211_bridge *b, bool *locked)
{
	u8 v = 0;
	int ret;

	*locked = false;
	ret = demod_read(b, 0x80, &v);
	if (ret)
		return ret;
	if (v & 0x28)
		return 0;
	ret = demod_read(b, 0xb0, &v);
	if (ret)
		return ret;
	*locked = (v & 0x0f) >= 8;
	return 0;
}

int mactv_read_cnr_raw(struct asv5211_bridge *b, u32 *raw)
{
	u8 v[3];
	int ret = 0;

	STEP(ret, demod_read(b, 0x8b, &v[0]));
	STEP(ret, demod_read(b, 0x8c, &v[1]));
	STEP(ret, demod_read(b, 0x8d, &v[2]));
	if (!ret)
		*raw = ((u32)v[0] << 16) | ((u32)v[1] << 8) | v[2];
	return ret;
}

u32 mactv_cnr_centi_db(u32 raw)
{
	/* 32.0 − raw / 2000.0 dB (実機の照合済み)。0 から 40 dB の範囲に収める。 */
	const u32 drop = raw / 20;

	if (drop >= 3200)
		return 0;
	if (3200 - drop > 4000)
		return 4000;
	return 3200 - drop;
}

int mactv_prepare_stream(struct asv5211_bridge *b)
{
	unsigned int i;
	int ret;

	ret = asv5211_reg_write(b, MACTV_ASIE_ADDR, 0x05, 0x81);
	if (ret)
		return ret;
	/*
	 * レジスタ 0x10 から 0x1f へ 0 をガード付きで書く。
	 * asv5211_guarded_write は 1 バイトごとに nonce を取り直し r を 0xcd に固定する形で、
	 * recasv の形 (nonce は 1 回、r は位置で変える) と符号化の選び方が異なるが、
	 * 機器は送られた r で復号するため、段階2の実機確認でこの形でも DES の鍵が
	 * 固定鍵に一致すること (TS が同期・連続性のエラーなく取れること) を確認した。
	 */
	for (i = 0; i < 0x10; i++) {
		ret = asv5211_guarded_write(b, MACTV_ASIE_ADDR, (u8)(0x10 + i), 0x00);
		if (ret)
			return ret;
	}
	return 0;
}

int mactv_stream_start(struct asv5211_bridge *b)
{
	/* フィルタ経路: 表読み (0x04) → リセット (0x09) → 150 ms → インデックス付き書き込み (0x05) ×3 → 開始 (0x06) */
	static const struct {
		u8 reg;
		u8 value;
		u16 index;
	} writes[] = {
		{ 0x3f, 0x00, 0x000f },
		{ 0x41, 0x1f, 0x00ff },
		{ 0x43, 0x1f, 0x00ff },
	};
	u8 table[66];
	u8 buf[3];
	unsigned int i;
	int ret = 0;

	STEP(ret, asv5211_ctl_in(b, REQ_FILTER_READ, 0, 0, table, sizeof(table)));
	STEP(ret, asv5211_ctl_in(b, REQ_FILTER_RESET, (u16)(0 | (1 << 8)), 0, buf, 1));
	if (ret)
		return ret;
	wait_ms(b, 150);
	for (i = 0; i < ARRAY_LEN(writes); i++)
		STEP(ret, asv5211_ctl_in(b, REQ_FILTER_WRITE,
					 (u16)(writes[i].reg | (writes[i].value << 8)),
					 writes[i].index, buf, sizeof(buf)));
	STEP(ret, asv5211_ctl_in(b, REQ_STREAM_START, 0, 0, buf, 1));
	return ret;
}

int mactv_stream_stop(struct asv5211_bridge *b)
{
	u8 buf[1];

	return asv5211_ctl_in(b, REQ_STREAM_STOP, 0, 0, buf, sizeof(buf));
}

void mactv_card_init(struct hz2w_card *card, struct asv5211_bridge *bridge)
{
	hz2w_card_init_addr(card, bridge, MACTV_ASIE_ADDR);
	/* 受信中も使うため、ASIE5606 を初期値へ戻さない (TS の暗号の設定が消える) */
	card->keep_ic_state = true;
}
