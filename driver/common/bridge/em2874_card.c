// SPDX-License-Identifier: GPL-2.0-only
/*
 * em2874_card.c - EM2874 の内蔵カード (レジスター 0x70〜0x75 と、要求 0x14 のバッファ)
 *
 * EM2874 は UART ではなく、T=1 のブロックを丸ごとバッファへ受け渡す。host/core/smart_card.cpp から見た
 * カードの操作を、次のように写す (HZ2W の hz2w_card.c と同じ形)。
 *   ResetCard      電源投入と ATR の受信。ATR は受信バッファへ入れる。
 *   WriteCardData  T=1 のブロックを 1 つ送り、応答のブロックを受信バッファへ入れるまで待つ。
 *   ReadCardData   受信バッファの取り出し。
 * 要求の形と手順は em2874.h を参照。
 */
#include "em2874.h"
#include "em2874_internal.h"

/*
 * 開始の後、最初に 0x70 を読むまでの待ち (ミリ秒)。直後の値が安定しているかは未確認で、観測した ATR の待ちでは、
 * 最初の読み出しが 3 だった。往復を自作の試験ツールで測ったときと同じく、短く待ってから読む。
 */
#define EM2874_CARD_FIRST_POLL_WAIT_MS 8U

/*
 * 観測した固定の待ちは維持するが、操作全体の絶対期限の内に収まらないときは、待たずに -ETIMEDOUT を返す
 * (待った後の次の転送で初めて期限切れになり、期限を大きく超えて戻るのを避ける)。
 */
static int em2874_card_sleep(struct em2874 *dev, u64 deadline, u32 ms)
{
	if (deadline != ~(u64)0 && dev->ops->now_ms(dev->priv) + ms > deadline)
		return -ETIMEDOUT;
	dev->ops->msleep(dev->priv, ms);
	return 0;
}

/* 0x70 が READY になるまで待つ。first_wait_ms は最初の読み出しの前の待ち。 */
static int em2874_card_wait_ready(struct em2874 *dev, u64 deadline, u32 first_wait_ms)
{
	if (first_wait_ms) {
		int wait_ret = em2874_card_sleep(dev, deadline, first_wait_ms);

		if (wait_ret)
			return wait_ret;
	}
	for (;;) {
		u8 status;
		int ret = em2874_reg_read_dl(dev, deadline, EM2874_REG_CARD_STATUS, &status);

		/*
		 * 状態の読み出し (0x70) は、WinUSB の制御転送が、まれに ERROR_GEN_FAILURE (-EIO) で失敗する。
		 * 実機 (Windows、受信とカードの同時負荷) では、約 1 万回の往復に 1 回の割合で出て、直後の読み出しは成功した。
		 * 読み出しは何度繰り返しても機器の状態を変えないため、1 回だけ読み直す。再試行は期限の内に限り (読み出しが期限を確かめる)、
		 * 書き込みと他のエラー (-EPIPE を含む。回復は未確認) には広げない。
		 */
		if (ret == -EIO)
			ret = em2874_reg_read_dl(dev, deadline, EM2874_REG_CARD_STATUS, &status);
		if (ret)
			return ret;
		if (status == EM2874_CARD_STATUS_READY)
			return 0;
		if (status == EM2874_CARD_STATUS_ERROR) {
			/* カードの異常。以後のブロックの送信は、リセットからやり直す。 */
			dev->card.ready = false;
			return -EIO;
		}
		/* 3、4 (ATR の受信の途中) と 0x80 (こちらが書いた開始の表示) は、完了を待つ。 */
		if (dev->ops->now_ms(dev->priv) >= deadline)
			return -ETIMEDOUT;
		ret = em2874_card_sleep(dev, deadline, EM2874_CARD_POLL_MS);
		if (ret)
			return ret;
	}
}

/* バッファを 64 バイトずつ、要求 0x14 で書く。base は wIndex の先頭 (送信は 0x200) */
static int em2874_card_buf_write(struct em2874 *dev, u64 deadline, u16 base, const u8 *data,
				 u16 len)
{
	u8 buf[EM2874_CARD_CHUNK];
	u16 i;

	for (i = 0; i < len; i += EM2874_CARD_CHUNK) {
		u16 n = len - i > EM2874_CARD_CHUNK ? EM2874_CARD_CHUNK : (u16)(len - i);
		int ret;

		memcpy(buf, data + i, n);
		ret = em2874_transfer(dev, deadline, EM2874_REQ_OUT, EM2874_REQ_CARD_BUF, 0,
				      (u16)(base + i), buf, n);
		if (ret)
			return ret;
	}
	return 0;
}

static int em2874_card_buf_read(struct em2874 *dev, u64 deadline, u16 base, u8 *data, u16 len)
{
	u16 i;

	for (i = 0; i < len; i += EM2874_CARD_CHUNK) {
		u16 n = len - i > EM2874_CARD_CHUNK ? EM2874_CARD_CHUNK : (u16)(len - i);
		int ret = em2874_transfer(dev, deadline, EM2874_REQ_IN, EM2874_REQ_CARD_BUF, 0,
					  (u16)(base + i), data + i, n);

		if (ret)
			return ret;
	}
	return 0;
}

/*
 * 応答の長さ (0x71) を読み、バッファから受信バッファへ入れる。長さが 0 のときは、応答が入っていない。
 * 容量を超える長さは、読み出さずに断る (バッファの先の内容は、観測していない)。
 */
static int em2874_card_fetch(struct em2874 *dev, u64 deadline)
{
	u8 len;
	int ret;

	ret = em2874_reg_read_dl(dev, deadline, EM2874_REG_CARD_LEN, &len);
	if (ret)
		return ret;
	if (!len)
		return -EPROTO;
	if (len > EM2874_CARD_BLOCK_MAX)
		return -EMSGSIZE;
	ret = em2874_card_buf_read(dev, deadline, EM2874_CARD_BUF_RX, dev->card.rx, len);
	if (ret)
		return ret;
	dev->card.rx_len = len;
	dev->card.rx_pos = 0;
	return 0;
}

/*
 * 最後の転送は期限内に完了を確かめて返るが、その後に中断されると、成功を確定するまでに期限を過ぎることがある。
 * 期限を過ぎた成功を返すと、呼び出し側が期限切れの結果を確定する。
 */
static int em2874_card_deadline_check(struct em2874 *dev, u64 deadline)
{
	if (deadline != ~(u64)0 && dev->ops->now_ms(dev->priv) >= deadline)
		return -ETIMEDOUT;
	return 0;
}

int em2874_card_reset(struct em2874 *dev)
{
	u64 deadline;
	int ret;

	if (!em2874_ops_valid(dev))
		return -EINVAL;
	if (!dev->available)
		return -ENODEV;
	if (!dev->bridge_ready)
		return -EINVAL;
	/* 前のセッションの ATR や応答を、新しい ATR の読み出しへ混ぜない。 */
	memset(&dev->card, 0, sizeof(dev->card));
	ret = em2874_op_deadline(dev, EM2874_CARD_DEFAULT_DEADLINE_MS, &deadline);
	if (ret)
		return ret;

	ret = em2874_card_wait_ready(dev, deadline, 0);
	if (ret)
		goto fail;
	ret = em2874_reg_write_dl(dev, deadline, EM2874_REG_CARD_CTRL0, 0x01);
	if (ret)
		goto fail;
	ret = em2874_reg_write_dl(dev, deadline, EM2874_REG_CARD_CTRL1, 0x01);
	if (ret)
		goto fail;
	/* 待ちは、USB と制御ロックを保持せずに行う (呼び出し側の責任。em2874.h の ops->msleep) */
	ret = em2874_card_sleep(dev, deadline, EM2874_CARD_RESET_WAIT_MS);
	if (ret)
		goto fail;
	/* GPIO の 0x7e は、観測した遷移 (3e の次)。ビットごとの意味は未確認 */
	ret = em2874_reg_write_dl(dev, deadline, EM2874_REG_GPIO, 0x7e);
	if (ret)
		goto fail;
	ret = em2874_card_wait_ready(dev, deadline, EM2874_CARD_FIRST_POLL_WAIT_MS);
	if (ret)
		goto fail;
	ret = em2874_card_fetch(dev, deadline);
	if (ret)
		goto fail;
	/* ATR は少なくとも TS と T0 の 2 バイトを持つ。1 バイトの応答を成功にすると、上位層が残りを期限まで待ち続ける。 */
	if (dev->card.rx_len < 2) {
		ret = -EPROTO;
		goto fail;
	}
	ret = em2874_card_deadline_check(dev, deadline);
	if (ret)
		goto fail;
	dev->card.ready = true;
	return 0;

fail:
	/* 途中の失敗で、ATR の一部や古い応答を、読み出しへ残さない。 */
	dev->card.rx_len = 0;
	dev->card.rx_pos = 0;
	dev->card.ready = false;
	EM2874_LOG(dev, EM2874_LOG_ERR, "em2874: card reset failed (%d)\n", ret);
	return ret;
}

int em2874_card_rx_ready(struct em2874 *dev, bool *ready)
{
	if (!dev || !ready)
		return -EINVAL;
	if (!dev->available)
		return -ENODEV;
	*ready = dev->card.rx_len > dev->card.rx_pos;
	return 0;
}

int em2874_card_read(struct em2874 *dev, u8 *buf, u8 *len)
{
	u8 avail, n;

	if (!dev || !buf || !len)
		return -EINVAL;
	if (!dev->available)
		return -ENODEV;
	avail = (u8)(dev->card.rx_len - dev->card.rx_pos);
	n = avail < *len ? avail : *len;
	memcpy(buf, dev->card.rx + dev->card.rx_pos, n);
	dev->card.rx_pos = (u8)(dev->card.rx_pos + n);
	*len = n;
	return 0;
}

int em2874_card_write(struct em2874 *dev, const u8 *data, u8 len)
{
	u64 deadline;
	int ret;

	if (!em2874_ops_valid(dev))
		return -EINVAL;
	/*
	 * 長さの不正で断るときも、前の応答の読み残しを消す。残すと、拒否した要求の後の READ が、
	 * 前の要求の応答を今回の応答として返す。
	 */
	dev->card.rx_len = 0;
	dev->card.rx_pos = 0;
	if (!data || len < EM2874_CARD_BLOCK_MIN || len > EM2874_CARD_BLOCK_MAX)
		return -EINVAL;
	if (!dev->available)
		return -ENODEV;
	if (!dev->bridge_ready || !dev->card.ready)
		return -EINVAL;
	ret = em2874_op_deadline(dev, EM2874_CARD_DEFAULT_DEADLINE_MS, &deadline);
	if (ret)
		return ret;

	/* 前の完了を確かめてから送る。完了の表示 (READY) が残ったまま次を始めると、応答が入る前に完了と見える。 */
	ret = em2874_card_wait_ready(dev, deadline, 0);
	if (ret)
		goto fail;
	ret = em2874_reg_write_dl(dev, deadline, EM2874_REG_CARD_CTRL0, 0x01);
	if (ret)
		goto fail;
	ret = em2874_card_buf_write(dev, deadline, EM2874_CARD_BUF_TX, data, len);
	if (ret)
		goto fail;
	ret = em2874_reg_write_dl(dev, deadline, EM2874_REG_CARD_START, 0x00);
	if (ret)
		goto fail;
	/*
	 * 完了の表示を消してから、長さを書いて開始する。0x80 を書かないと、前回の受信バッファが残ったまま、
	 * 応答が入る前に完了と見えた (自作の試験ツールで確認)。
	 */
	/*
	 * BUSY を書いた後に待ちが期限へ収まらないと、LEN を書けず、0x80 が残る。0x80 のままでは次の操作が
	 * READY を待って止まるため、書く前に、開始の待ちまでが期限へ収まるかを確かめる。
	 */
	if (deadline != ~(u64)0 &&
	    dev->ops->now_ms(dev->priv) + EM2874_CARD_START_WAIT_MS >= deadline) {
		ret = -ETIMEDOUT;
		goto fail;
	}
	ret = em2874_reg_write_dl(dev, deadline, EM2874_REG_CARD_STATUS, EM2874_CARD_STATUS_BUSY);
	if (ret)
		goto fail;
	if (EM2874_CARD_START_WAIT_MS) {
		ret = em2874_card_sleep(dev, deadline, EM2874_CARD_START_WAIT_MS);
		if (ret)
			goto fail;
	}
	ret = em2874_reg_write_dl(dev, deadline, EM2874_REG_CARD_LEN, len);
	if (ret)
		goto fail;
	ret = em2874_card_wait_ready(dev, deadline, EM2874_CARD_FIRST_POLL_WAIT_MS);
	if (ret)
		goto fail;
	ret = em2874_card_fetch(dev, deadline);
	if (ret)
		goto fail;
	/* 応答は、少なくとも NAD、PCB、LEN、LRC の 4 バイトを持つ。短い応答を成功にすると、上位層が残りを期限まで待ち続ける。 */
	if (dev->card.rx_len < EM2874_CARD_BLOCK_MIN) {
		ret = -EPROTO;
		goto fail;
	}
	/*
	 * LEN (3 バイト目) が示すブロックの長さ (NAD、PCB、LEN、情報、LRC) に満たない応答も成功にしない。このブリッジは READY の後に
	 * READ で補充しないため、途中で切れた応答を公開すると、上位は不足分を取れず、形式不正ではなく期限切れとして再送する。
	 * LRC などの検査は上位に残す。
	 */
	if (dev->card.rx_len < (u8)(dev->card.rx[2] + 4) || dev->card.rx[2] > EM2874_CARD_BLOCK_MAX - 4) {
		ret = -EPROTO;
		goto fail;
	}
	ret = em2874_card_deadline_check(dev, deadline);
	if (ret)
		goto fail;
	return 0;

fail:
	dev->card.rx_len = 0;
	dev->card.rx_pos = 0;
	return ret;
}
