// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * fsusb2n_tuner.c - 慶安 KTV-FSUSB2N / KTV-FSPCIE のチューナーの周波数に依存する値の計算
 *
 * 根拠と制約は fsusb2n_tuner.h を参照。表は Linux の drivers/media/tuners/tda18271-maps.c
 * (GPL-2.0-or-later、Copyright (C) 2007, 2008 Michael Krufky) の TDA18271C2 用の表から、
 * UHF 13〜62ch の計算に当たる行だけを写した。VHF と CATV の行は、観測していないため持たない。
 */
#include "fsusb2n_tuner.h"

/* 中心周波数 (kHz)。recfsusb2n のチャンネル表と同じく、473.143 MHz に 6 MHz ずつ足した値 */
#define UHF13_KHZ 473143U
#define UHF_STEP_KHZ 6000U

/*
 * 校正用 PLL の周波数 = 中心 + 3 MHz、メイン PLL の周波数 = 中心 + 4 MHz (観測。IF は 4 MHz)。
 * メイン PLL の分周値は、中心周波数が正確には 473 1/7 MHz なので、7 分の 1 MHz を単位にして切り捨てる。
 * kHz へ丸めた値で計算すると、観測した 27ch の MD が 2 ずれる。
 * 校正用 PLL は、観測と同じく kHz へ丸めた中心周波数で計算する (UHF 13、20、27、28、35、40、45、52、62ch の
 * CD1〜CD3 がこの式で一致し、7 分の 1 MHz の単位では 1〜2 ずれる)。
 */
#define CAL_OFFSET_KHZ 3000U
#define MAIN_OFFSET_KHZ 4000U
#define UHF13_SEVENTH_MHZ 3312U /* 473 1/7 MHz = 3312/7 MHz */
#define UHF_STEP_SEVENTH_MHZ 42U
#define MAIN_OFFSET_SEVENTH_MHZ 28U

struct map { u32 rfmax_khz; u8 val; };
struct pll_map { u32 lomax_khz; u8 pd; u8 d; };

/* ゲインテーパー (EP2 の下位 5 ビット)。中心周波数が rfmax 以下の最初の行 */
static const struct map gain_taper[] = {
	{ 476300, 0x19 }, { 494800, 0x18 }, { 513300, 0x17 }, { 531800, 0x16 },
	{ 550300, 0x15 }, { 568900, 0x14 }, { 587400, 0x13 }, { 605900, 0x12 },
	{ 624400, 0x11 }, { 642900, 0x10 }, { 661400, 0x0f }, { 679900, 0x0e },
	{ 698400, 0x0d }, { 716900, 0x0c }, { 735400, 0x0b }, { 753900, 0x0a },
	{ 772500, 0x09 },
};

/* RF フィルターの K、M (EB13 のビット 6〜2)。TDA18271C2 用 */
static const struct map km[] = {
	{ 720000, 0x24 }, { 865000, 0x3c },
};

/* イメージ除去の測定の選択 (EP5 の下位 3 ビット) */
static const struct map ir_measure[] = {
	{ 600000, 6 }, { 865000, 7 },
};

/* 校正用 PLL (TDA18271C2 用) */
static const struct pll_map cal_pll[] = {
	{ 502500, 0xa3, 0x0e }, { 541000, 0x9d, 0x0d }, { 586000, 0x9c, 0x0c },
	{ 639000, 0x9b, 0x0b }, { 703000, 0x9a, 0x0a }, { 781000, 0x99, 0x09 },
};

/* メイン PLL (TDA18271C2 用) */
static const struct pll_map main_pll[] = {
	{ 497000, 0x20, 0x10 }, { 530000, 0x17, 0x0f }, { 568000, 0x16, 0x0e },
	{ 611000, 0x15, 0x0d }, { 662000, 0x14, 0x0c }, { 722000, 0x13, 0x0b },
	{ 795000, 0x12, 0x0a },
};

#define ARRAY_LEN(a) (sizeof(a) / sizeof((a)[0]))

static int map_lookup(const struct map *m, unsigned int n, u32 khz, u8 *val)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		if (khz <= m[i].rfmax_khz) {
			*val = m[i].val;
			return 0;
		}
	}
	return -EOPNOTSUPP;
}

static int pll_lookup(const struct pll_map *m, unsigned int n, u32 khz, u8 *pd, u8 *d)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		if (khz <= m[i].lomax_khz) {
			*pd = m[i].pd;
			*d = m[i].d;
			return 0;
		}
	}
	return -EOPNOTSUPP;
}

int fsusb2n_tuner_calc(unsigned int channel, struct fsusb2n_tuner_params *params)
{
	struct fsusb2n_tuner_params p = { 0 };
	u32 khz, cal_khz, main_khz, cal_div, main_div;
	u8 taper, d, main_d;
	int ret;

	if (!params)
		return -EINVAL;
	if (channel < FSUSB2N_CHANNEL_UHF_MIN || channel > FSUSB2N_CHANNEL_UHF_MAX)
		return -EOPNOTSUPP;

	khz = UHF13_KHZ + UHF_STEP_KHZ * (channel - FSUSB2N_CHANNEL_UHF_MIN);
	cal_khz = khz + CAL_OFFSET_KHZ;
	main_khz = khz + MAIN_OFFSET_KHZ;

	ret = map_lookup(gain_taper, ARRAY_LEN(gain_taper), khz, &taper);
	if (!ret)
		ret = map_lookup(km, ARRAY_LEN(km), khz, &p.km);
	if (!ret)
		ret = map_lookup(ir_measure, ARRAY_LEN(ir_measure), khz, &p.ep5_ir);
	if (!ret)
		ret = pll_lookup(cal_pll, ARRAY_LEN(cal_pll), cal_khz, &p.cal_pd, &d);
	if (!ret)
		ret = pll_lookup(main_pll, ARRAY_LEN(main_pll), main_khz, &p.main_pd, &main_d);
	if (ret)
		return ret;

	/* RF バンド 6 (457.8〜865 MHz。UHF 全体で同じ) を上位 3 ビットへ */
	p.ep2 = (u8)((6U << 5) | taper);

	/* d は 0x0e 以下、cal_khz は 770143 以下なので、(d * kHz) << 7 は 32 ビットに収まる (最大で約 13.8 億) */
	cal_div = (((u32)d * cal_khz) << 7) / 125U;
	p.cal_div[0] = (u8)(cal_div >> 16);
	p.cal_div[1] = (u8)(cal_div >> 8);
	p.cal_div[2] = (u8)cal_div;

	/* L は 7 分の 1 MHz 単位 (最大 5398)。L * d * 1024 / 7 は最大で約 8.8 千万 */
	main_div = ((UHF13_SEVENTH_MHZ + UHF_STEP_SEVENTH_MHZ * (channel - FSUSB2N_CHANNEL_UHF_MIN) +
		     MAIN_OFFSET_SEVENTH_MHZ) * (u32)main_d * 1024U) / 7U;
	p.main_div[0] = (u8)((main_div >> 16) & 0x7f);
	p.main_div[1] = (u8)(main_div >> 8);
	p.main_div[2] = (u8)main_div;
	/* IF ノッチ (0x80) と、観測した 9 つのチャンネルすべてで立っていた 0x08 */
	p.main_pd |= 0x88;

	*params = p;
	return 0;
}

int fsusb2n_tuner_channel_from_khz(u32 khz, unsigned int *channel)
{
	u32 rel, ch_index, center, diff;

	if (!channel)
		return -EINVAL;
	/* 13ch の中心から 3 MHz (半チャンネル) 手前までを、最も近いチャンネルへ丸める */
	if (khz + UHF_STEP_KHZ / 2 < UHF13_KHZ)
		return -EINVAL;
	rel = khz + UHF_STEP_KHZ / 2 - UHF13_KHZ;
	ch_index = rel / UHF_STEP_KHZ;
	if (ch_index > FSUSB2N_CHANNEL_UHF_MAX - FSUSB2N_CHANNEL_UHF_MIN)
		return -EINVAL;
	center = UHF13_KHZ + UHF_STEP_KHZ * ch_index;
	diff = khz > center ? khz - center : center - khz;
	if (diff > FSUSB2N_FREQ_TOLERANCE_KHZ)
		return -EINVAL;
	*channel = FSUSB2N_CHANNEL_UHF_MIN + ch_index;
	return 0;
}
