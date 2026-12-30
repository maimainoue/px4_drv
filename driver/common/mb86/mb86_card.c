// SPDX-License-Identifier: GPL-2.0-only
/*
 * MB86 系の内蔵カードリーダー: 検出、電源投入 (17 段)、電源切断 (5 段)。
 * 各段の必要性 (最小化) は確かめていない。値は dt295_card / xz_card と recmb86 で実証済みのもの。
 */
#include "mb86_card.h"

#define CARD_ENABLE 0xfea000u
#define CARD_LINES 0xfea004u
#define CARD_BAUD 0xfea008u
#define CARD_FIFO 0xfea014u
#define CARD_IRQ_MASK 0xfea018u
#define CARD_IRQ 0xfea01cu
#define CARD_CWT 0xfea020u
#define CARD_BWT 0xfea024u
#define CARD_POWER 0xfea034u
#define CARD_RECV_LRC 0xfea03cu
#define CARD_PRESENT_BIT 10

#define STEP_WAIT_MS 20u
#define COUNT_WAIT_MS 50u

/* カード端子語 (MB8AC031 系の検出と third の導出で使う) */
#define PIN_WORD_POLARITY 0xf00220u	/* 下位バイトが極性 */
#define PIN_WORD_INSERT 0xf00224u	/* 上位バイトが挿入 */
#define PIN_WORD_OTHER 0xf0022cu	/* bit15-8 が第 3 の端子 */

struct card_step {
	u32 address;
	u32 value;
	unsigned int wait_ms;
};

static int run_steps(struct mb86_bridge *b, const struct card_step *steps, unsigned int count)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; !ret && i < count; ++i) {
		ret = mb86_write32(b, steps[i].address, steps[i].value);
		if (!ret && steps[i].wait_ms)
			b->ops->msleep(b->priv, steps[i].wait_ms);
	}
	return ret;
}

int mb86_card_detect(struct mb86_bridge *b, const struct mb86_target *target, bool *present)
{
	u32 irq = 0;
	int ret;

	if (!target || !present)
		return -EINVAL;
	*present = false;
	ret = mb86_read32(b, CARD_IRQ, &irq);
	if (ret)
		return ret;
	switch (target->card_present_mode) {
	case MB86_CARD_PRESENT_IRQ_BIT10:
		*present = ((irq >> CARD_PRESENT_BIT) & 1u) != 0;
		break;
	case MB86_CARD_PRESENT_IRQ_BIT10_INVERTED:
		*present = ((irq >> CARD_PRESENT_BIT) & 1u) == 0;
		break;
	case MB86_CARD_PRESENT_IRQ_XOR_INSERT: {
		u32 insert = 0;

		ret = mb86_read32(b, PIN_WORD_INSERT, &insert);
		if (ret)
			return ret;
		*present = (((irq >> CARD_PRESENT_BIT) ^ (insert >> 24)) & 1u) != 0;
		break;
	}
	default:
		return -EINVAL;
	}
	return 0;
}

/* 端子語から third を導出する (MB8AC031 系。px4_drv の dt295_card_reset の前段と同じ検査)。 */
static int card_third_pin_words(struct mb86_bridge *b, u32 *third)
{
	u32 polarity_word = 0, insert_word = 0, other_word = 0, polarity, insert, other;
	int ret = mb86_read32(b, PIN_WORD_POLARITY, &polarity_word);

	if (!ret)
		ret = mb86_read32(b, PIN_WORD_INSERT, &insert_word);
	if (!ret)
		ret = mb86_read32(b, PIN_WORD_OTHER, &other_word);
	if (ret)
		return ret;
	polarity = polarity_word & 0xffu;
	insert = insert_word >> 24;
	other = (other_word >> 8) & 0xffu;
	if (polarity > 1 || insert > 1 || other > 1)
		return -EIO;
	if (polarity == 1 && insert == 1 && other == 0)
		return -EIO;
	*third = polarity == 0 ? 8u : 0u;
	return 0;
}

int mb86_card_reset(struct mb86_bridge *b, const struct mb86_target *target)
{
	struct card_step steps[17];
	u32 lines = 0, third;
	int ret;

	if (!target)
		return -EINVAL;
	if (target->card_third_mode == MB86_CARD_THIRD_PIN_WORDS) {
		ret = card_third_pin_words(b, &third);
		if (ret)
			return ret;
	} else {
		third = target->card_third;
	}
	ret = mb86_read32(b, CARD_LINES, &lines);
	if (ret)
		return ret;
	steps[0] = (struct card_step){ CARD_IRQ, 0x3ff, STEP_WAIT_MS };
	steps[1] = (struct card_step){ CARD_LINES, lines & ~4u, STEP_WAIT_MS };
	steps[2] = (struct card_step){ CARD_FIFO, 0, STEP_WAIT_MS };
	steps[3] = (struct card_step){ CARD_ENABLE, 0, STEP_WAIT_MS };
	steps[4] = (struct card_step){ CARD_ENABLE, 7, STEP_WAIT_MS };
	steps[5] = (struct card_step){ CARD_LINES, third, STEP_WAIT_MS };
	steps[6] = (struct card_step){ CARD_BAUD, 0xba7f, STEP_WAIT_MS };
	steps[7] = (struct card_step){ CARD_LINES, third | 2, STEP_WAIT_MS };
	steps[8] = (struct card_step){ CARD_ENABLE, 0, STEP_WAIT_MS };
	steps[9] = (struct card_step){ CARD_ENABLE, 7, STEP_WAIT_MS };
	steps[10] = (struct card_step){ CARD_RECV_LRC, 0x3b, STEP_WAIT_MS };
	steps[11] = (struct card_step){ CARD_CWT, 9600, STEP_WAIT_MS };
	steps[12] = (struct card_step){ CARD_BWT, 0, STEP_WAIT_MS };
	steps[13] = (struct card_step){ CARD_IRQ_MASK, 0, STEP_WAIT_MS };
	steps[14] = (struct card_step){ CARD_FIFO, 0x0d, COUNT_WAIT_MS };
	steps[15] = (struct card_step){ CARD_POWER, 1, STEP_WAIT_MS };
	steps[16] = (struct card_step){ CARD_LINES, third | 6, STEP_WAIT_MS };
	return run_steps(b, steps, sizeof(steps) / sizeof(steps[0]));
}

int mb86_card_power_down(struct mb86_bridge *b)
{
	static const struct card_step steps[] = {
		{ CARD_LINES, 2, STEP_WAIT_MS },
		{ CARD_FIFO, 0, STEP_WAIT_MS },
		{ CARD_ENABLE, 3, STEP_WAIT_MS },
		{ CARD_LINES, 0, STEP_WAIT_MS },
		{ CARD_LINES, 8, STEP_WAIT_MS },
	};

	return run_steps(b, steps, sizeof(steps) / sizeof(steps[0]));
}
