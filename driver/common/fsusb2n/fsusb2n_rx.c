// SPDX-License-Identifier: GPL-2.0-only
/*
 * fsusb2n_rx.c - 慶安 KTV-FSUSB2N / KTV-FSPCIE の受信の手順 (観測した列の再現)
 *
 * 根拠と制約は fsusb2n_rx.h を参照。表は fsusb2n_rx_uhf27.inc (観測から自動生成)。
 */
#include "fsusb2n_rx.h"
#include "fsusb2n_tuner.h"

#include "fsusb2n_rx_uhf27.inc"

/*
 * 観測した UHF 27ch の列 (tuner_uhf27) のうち、チャンネルによって値が変わる書き込みの位置。
 * UHF 13、20、27、28、35、40、45、52、62ch の 9 つの観測で、これ以外の書き込みは全チャンネルで同一だった。
 * 位置と形が観測の表と一致することは tests/fsusb2n_rx_test.c が確かめる。
 */
#define STEP_EB13 33 /* { 0x1c, EB13 } */
#define STEP_CAL 38 /* { 0x05, EP3, EP4, EP5, CPD, CD1-3, MPD, MD1-3 } */
#define STEP_EP2_A 39 /* { 0x04, EP2 } */
#define STEP_EP2_B 41 /* { 0x04, EP2 } */
#define STEP_CHANNEL 49 /* { 0x01, TM, PL, EP1, EP2, EP3, EP4, EP5, CPD, CD1-3, MPD, MD1-3 } */

/* 観測した 27ch の書き込みへ、チャンネルの値を入れる。i が対象の位置でなければ何もしない。 */
static void rx_patch_step(unsigned int i, struct fsusb2n_tuner_step *s, const struct fsusb2n_tuner_params *p)
{
	switch (i) {
	case STEP_EB13:
		s->data[1] = (u8)((s->data[1] & 0x83) | p->km);
		break;
	case STEP_CAL:
		s->data[4] = p->cal_pd;
		s->data[5] = p->cal_div[0];
		s->data[6] = p->cal_div[1];
		s->data[7] = p->cal_div[2];
		s->data[8] = p->main_pd;
		s->data[9] = p->main_div[0];
		s->data[10] = p->main_div[1];
		s->data[11] = p->main_div[2];
		break;
	case STEP_EP2_A:
	case STEP_EP2_B:
		s->data[1] = p->ep2;
		break;
	case STEP_CHANNEL:
		s->data[4] = p->ep2;
		s->data[7] = (u8)((s->data[7] & 0xf8) | p->ep5_ir);
		s->data[8] = p->cal_pd;
		s->data[9] = p->cal_div[0];
		s->data[10] = p->cal_div[1];
		s->data[11] = p->cal_div[2];
		s->data[12] = p->main_pd;
		s->data[13] = p->main_div[0];
		s->data[14] = p->main_div[1];
		s->data[15] = p->main_div[2];
		break;
	default:
		break;
	}
}

/* I2C の書き込み。観測では、書き込みの直前に毎回、レジスター 0x06 へ 0x44 を書いていた。 */
static int rx_i2c_write(struct em2874 *dev, u8 addr, const u8 *data, u16 len)
{
	int ret = em2874_reg_write(dev, FSUSB2N_REG_I2C_CLOCK, FSUSB2N_I2C_CLOCK_DEFAULT);

	if (ret)
		return ret;
	return em2874_i2c_write(dev, addr, data, len, true);
}

/* チューナーへの書き込みは、復調器のレジスター 0xfe のゲートで囲む (観測した 55 組すべてで、この形) */
static int rx_tuner_write(struct em2874 *dev, const u8 *data, u16 len)
{
	static const u8 gate_open[] = { FSUSB2N_DEMOD_REG_GATE, 0x00 };
	static const u8 gate_close[] = { FSUSB2N_DEMOD_REG_GATE, 0x01 };
	int ret;

	ret = rx_i2c_write(dev, FSUSB2N_I2C_DEMOD, gate_open, sizeof(gate_open));
	if (ret) {
		/*
		 * 開く書き込みの OUT が成功し、完了の確認だけが失敗した場合は、ゲートが開いている可能性がある。切断以外は、閉じる書き込みを
		 * 試みて、元のエラーを返す (閉じる書き込みの失敗は、元のエラーを隠さない)。
		 */
		if (ret != -ENODEV)
			(void)rx_i2c_write(dev, FSUSB2N_I2C_DEMOD, gate_close, sizeof(gate_close));
		return ret;
	}
	ret = rx_i2c_write(dev, FSUSB2N_I2C_TUNER, data, len);
	if (ret) {
		/*
		 * ゲートを開いたまま残すと、以後の復調器へのアクセスがチューナーへ届く可能性がある。閉じる書き込みを試みて、
		 * 元のエラーを返す (閉じる書き込みの失敗は、元のエラーを隠さない)。
		 */
		(void)rx_i2c_write(dev, FSUSB2N_I2C_DEMOD, gate_close, sizeof(gate_close));
		return ret;
	}
	return rx_i2c_write(dev, FSUSB2N_I2C_DEMOD, gate_close, sizeof(gate_close));
}

int fsusb2n_rx_identify(struct em2874 *dev)
{
	static const u8 eeprom_offset[] = { FSUSB2N_EEPROM_ID_OFFSET_HI, FSUSB2N_EEPROM_ID_OFFSET_LO };
	static const u8 gate_open[] = { FSUSB2N_DEMOD_REG_GATE, 0x00 };
	static const u8 gate_close[] = { FSUSB2N_DEMOD_REG_GATE, 0x01 };
	static const u8 tuner_reg0[] = { 0x00 };
	u8 id[2], tuner_id;
	int ret, close_ret;

	if (!dev)
		return -EINVAL;
	/* 観測した順序: EEPROM のアドレスを stop なしで書き、2 バイトを読む。最初の書き込みだけ 0x42 */
	ret = em2874_reg_write(dev, FSUSB2N_REG_I2C_CLOCK, FSUSB2N_I2C_CLOCK_EEPROM);
	if (ret)
		return ret;
	ret = em2874_i2c_write(dev, FSUSB2N_I2C_EEPROM, eeprom_offset, sizeof(eeprom_offset), false);
	if (ret)
		return ret;
	ret = em2874_i2c_read(dev, FSUSB2N_I2C_EEPROM, id, sizeof(id));
	if (ret)
		return ret;
	if (id[0] != 0x29 || id[1] != 0x00)
		return -EOPNOTSUPP;

	/* ゲートを開き、チューナーのレジスター 0 を読む (stop なしの書き込みで番号を指定し、読む) */
	ret = rx_i2c_write(dev, FSUSB2N_I2C_DEMOD, gate_open, sizeof(gate_open));
	if (ret) {
		/* 開く書き込みの完了の確認だけが失敗したときの、ゲートの閉鎖 (rx_tuner_write と同じ。切断では試みない) */
		if (ret != -ENODEV)
			(void)em2874_i2c_write(dev, FSUSB2N_I2C_DEMOD, gate_close, sizeof(gate_close), true);
		return ret;
	}
	ret = em2874_i2c_write(dev, FSUSB2N_I2C_TUNER, tuner_reg0, sizeof(tuner_reg0), false);
	if (!ret)
		ret = em2874_i2c_read(dev, FSUSB2N_I2C_TUNER, &tuner_id, 1);
	/* 観測した順序では、ゲートを閉じる書き込みの直前に 0x06 を書かない (識別だけの例外) */
	close_ret = em2874_i2c_write(dev, FSUSB2N_I2C_DEMOD, gate_close, sizeof(gate_close), true);
	if (ret)
		return ret;
	if (close_ret)
		return close_ret;
	if ((tuner_id & FSUSB2N_TUNER_ID_MASK) != FSUSB2N_TUNER_ID_TDA18271HD)
		return -EOPNOTSUPP;
	return 0;
}

int fsusb2n_rx_tune(struct em2874 *dev, unsigned int channel)
{
	struct fsusb2n_tuner_params params;
	unsigned int i;
	int ret;

	if (!dev)
		return -EINVAL;
	/* 範囲外のチャンネルでは、何も転送しない */
	ret = fsusb2n_tuner_calc(channel, &params);
	if (ret)
		return ret;
	/* 初期化の済んでいないブリッジへ、復調器とチューナーの列を送らない。 */
	if (!dev->bridge_ready)
		return -EINVAL;

	for (i = 0; i < sizeof(tuner_uhf27) / sizeof(tuner_uhf27[0]); i++) {
		struct fsusb2n_tuner_step step = tuner_uhf27[i];
		const struct fsusb2n_tuner_step *s = &step;

		rx_patch_step(i, &step, &params);
		/* 待ちは、転送単位のロックと TS の配信のロックを保持せずに行う。選局全体を直列化するロックは、呼び出し側が保持する (em2874.h の ops->msleep) */
		if (s->wait_ms)
			dev->ops->msleep(dev->priv, s->wait_ms);
		ret = rx_tuner_write(dev, s->data, s->len);
		if (ret)
			return ret;
	}
	if (FSUSB2N_DEMOD_INIT_WAIT_MS)
		dev->ops->msleep(dev->priv, FSUSB2N_DEMOD_INIT_WAIT_MS);
	for (i = 0; i < sizeof(demod_init) / sizeof(demod_init[0]); i++) {
		ret = rx_i2c_write(dev, FSUSB2N_I2C_DEMOD, demod_init[i], 2);
		if (ret)
			return ret;
	}
	return 0;
}

int fsusb2n_rx_read_state(struct em2874 *dev, u8 *state)
{
	static const u8 state_reg[] = { FSUSB2N_DEMOD_REG_STATE };
	int ret;

	if (!dev || !state)
		return -EINVAL;
	/* 状態のレジスターの番号を stop なしで書き、1 バイト読む */
	ret = em2874_reg_write(dev, FSUSB2N_REG_I2C_CLOCK, FSUSB2N_I2C_CLOCK_DEFAULT);
	if (ret)
		return ret;
	ret = em2874_i2c_write(dev, FSUSB2N_I2C_DEMOD, state_reg, sizeof(state_reg), false);
	if (ret)
		return ret;
	return em2874_i2c_read(dev, FSUSB2N_I2C_DEMOD, state, 1);
}

int fsusb2n_rx_wait_lock(struct em2874 *dev, u32 timeout_ms, u8 *state)
{
	u64 deadline;
	const u64 outer_deadline = dev ? dev->deadline_ms : ~(u64)0;
	int ret = 0;

	if (!dev || !dev->ops || !dev->ops->now_ms || !dev->ops->msleep)
		return -EINVAL;
	if (state)
		*state = 0;
	deadline = dev->ops->now_ms(dev->priv) + timeout_ms;
	/* 呼び出し側の期限があれば、最初に早い方を選び、待ち、転送、最後の判定へ同じ期限を使う */
	if (outer_deadline < deadline)
		deadline = outer_deadline;
	for (;;) {
		u64 now = dev->ops->now_ms(dev->priv);
		u32 wait = FSUSB2N_LOCK_POLL_MS;
		u8 v;

		/* 次の確認 (待ちと読み出し) を始める前に期限を過ぎていれば、待たない */
		if (now >= deadline) {
			ret = -ETIMEDOUT;
			break;
		}
		/* 観測では、最初の確認も、復調器の初期化の約 100 ms 後だった。残りがその間隔より短いときは、残りで切る。 */
		if (deadline - now < wait)
			wait = (u32)(deadline - now);
		dev->ops->msleep(dev->priv, wait);
		/* 読み出しの転送にも、同じ期限を適用する */
		em2874_set_deadline(dev, deadline);
		ret = fsusb2n_rx_read_state(dev, &v);
		em2874_set_deadline(dev, outer_deadline);
		if (ret)
			break;
		if (state)
			*state = v;
		/* 読み出した状態は返すが、期限の後に得たロックは、期限内のロックとして返さない */
		if (dev->ops->now_ms(dev->priv) > deadline) {
			ret = -ETIMEDOUT;
			break;
		}
		if (v >= FSUSB2N_DEMOD_STATE_LOCKED)
			return 0;
	}
	return ret;
}

int fsusb2n_rx_standby(struct em2874 *dev)
{
	static const u8 standby[] = { 0x05, 0xdd };

	if (!dev)
		return -EINVAL;
	return rx_tuner_write(dev, standby, sizeof(standby));
}
