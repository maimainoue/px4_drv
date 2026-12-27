/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * fz_bcas.c - GV-MVP/FZ 系の B-CAS 中継 (fz_core.h)
 *
 * カードは機器のスロットにあり、APDU はセキュアチャネル経由の
 * レジスタ窓 (送信 0x8219c、状態 0x822ac、応答 0x822ae) で中継する。
 * コマンドはセッション鍵の AES-CBC で暗号化し、応答も同じ鍵で復号する。
 * 放送の MULTI2 解除は機器内部でカードと直接行われるため、ホスト側は
 * ECM を扱わない。ホストが要るのは初期化 (INT / IDI の中継) と
 * retainSecureEP による Contents Key の取得で、中継の仕組み自体は汎用のため、
 * カード提供 (fz_bcas_relay) では任意の APDU をそのままカードへ送る。
 */
#include "fz_core.h"
#include "fz_internal.h"

#include "dth11_crypto.h"

/* 作業バッファの大きさ。2 バイトずつの入れ替えで、送信 APDU の上限
 * (FZ_BCAS_APDU_MAX) に先頭 4 バイトを足した長さの 2 倍まで読み書きする */
#define FZ_BCAS_WORK (2 * (FZ_BCAS_APDU_MAX + 4))

static void aes_cbc(const u8 key[16], u8 *data, size_t len, bool encrypt)
{
	struct dth11_aes aes;
	u8 prev[16];
	size_t off;

	dth11_aes_set_key(&aes, key);
	memset(prev, 0, sizeof(prev));
	for (off = 0; off < len; off += 16) {
		if (encrypt) {
			u8 in[16];
			int i;

			for (i = 0; i < 16; i++)
				in[i] = (u8)(data[off + i] ^ prev[i]);
			dth11_aes_encrypt_block(&aes, in, data + off);
			memcpy(prev, data + off, 16);
		} else {
			u8 in[16];
			int i;

			memcpy(in, data + off, 16);
			dth11_aes_decrypt_block(&aes, in, data + off);
			for (i = 0; i < 16; i++)
				data[off + i] = (u8)(data[off + i] ^ prev[i]);
			memcpy(prev, in, 16);
		}
	}
}

int fz_bcas_state(struct fz_dev *dev, u8 *nibble, u32 *length)
{
	u8 st[2];
	int ret = fz_reg_read(dev, FZ_REG_BCAS_STATE, st, sizeof(st));

	if (ret)
		return ret;
	if (nibble)
		*nibble = (u8)((st[0] >> 4) & 0x0f);
	if (length)
		*length = ((u32)(st[0] & 0x0f) << 8) | st[1];
	return 0;
}

/* 応答用意 (ニブル 3) を待つ。処理中 (ニブル 2) の間だけ待ち続ける */
static bool bcas_poll_ready(struct fz_dev *dev, int tries)
{
	int i;

	for (i = 0; i < tries; i++) {
		u8 nibble;

		if (fz_bcas_state(dev, &nibble, NULL))
			return false;
		if (nibble == 3)
			return true;
		if (nibble != 2)
			return false;
		if (dev->ops && dev->ops->msleep)
			dev->ops->msleep(dev->priv, 20);
	}
	return false;
}

int fz_bcas_send(struct fz_dev *dev, const u8 *apdu, size_t len)
{
	u8 buf[FZ_BCAS_WORK];
	u8 temp[FZ_BCAS_WORK];
	size_t total, enc_len, i;
	u32 cmd_size;
	int ret;

	if (!dev->has_session_key)
		return -ENOKEY;
	if (len > FZ_BCAS_APDU_MAX)
		return -EINVAL;
	memset(buf, 0, sizeof(buf));
	memset(temp, 0, sizeof(temp));
	buf[0] = 0xff;
	buf[1] = 0x00;
	buf[2] = 0xff;
	buf[3] = 0x00;
	for (i = 0; i < len; i += 2) {
		if (i + 1 < len) {
			buf[4 + i] = apdu[i + 1];
			buf[4 + i + 1] = apdu[i];
		} else {
			buf[4 + i] = 0x00;
			buf[4 + i + 1] = apdu[i];
		}
	}
	total = len + 4;
	if (total & 1)
		total++;
	enc_len = (total + 15) & ~(size_t)15;
	/* 2 バイトずつ入れ替えた列を暗号化し、暗号文を再度入れ替えて戻す。
	 * 最後に全体を、暗号化長の 2 倍バイトまで入れ替える */
	for (i = 0; i < enc_len; i++) {
		temp[i * 2] = buf[i * 2 + 1];
		temp[i * 2 + 1] = buf[i * 2];
	}
	aes_cbc(dev->session_key, temp, enc_len, true);
	for (i = 0; i < 0x88; i++) {
		buf[i * 2] = temp[i * 2 + 1];
		buf[i * 2 + 1] = temp[i * 2];
	}
	for (i = 0; i + 1 < enc_len * 2; i += 2) {
		u8 t = buf[i];

		buf[i] = buf[i + 1];
		buf[i + 1] = t;
	}
	ret = fz_window_write(dev, FZ_REG_BCAS_CMD, buf, enc_len);
	if (ret)
		return ret;
	cmd_size = (u32)((len + 4 + 1) & ~(size_t)1);
	return fz_api_cmd(dev, 0x0a, 0x10, (u8)(cmd_size >> 8), (u8)cmd_size);
}

int fz_bcas_recv(struct fz_dev *dev, u8 *out, size_t cap, size_t *out_len)
{
	u8 raw[512];
	u32 resp_len, enc_len;

	if (!dev->has_session_key)
		return -ENOKEY;
	if (!bcas_poll_ready(dev, 30))
		return -ETIMEDOUT;
	if (fz_bcas_state(dev, NULL, &resp_len))
		return -EIO;
	if (resp_len == 0 || resp_len > 512)
		resp_len = 256;
	if (resp_len < 16)
		resp_len = 16;
	enc_len = (resp_len + 15) & ~(u32)15;
	if (fz_window_read(dev, FZ_REG_BCAS_RESP, raw, enc_len))
		return -EIO;
	aes_cbc(dev->session_key, raw, enc_len, false);
	if (enc_len >= 4 && raw[0] == 0xff && raw[1] == 0x00 && raw[2] == 0xff && raw[3] == 0x00) {
		resp_len = enc_len - 4;
		if (resp_len > cap)
			resp_len = (u32)cap;
		memcpy(out, raw + 4, resp_len);
	} else {
		resp_len = enc_len;
		if (resp_len > cap)
			resp_len = (u32)cap;
		memcpy(out, raw, resp_len);
	}
	*out_len = resp_len;
	return 0;
}

int fz_retain_secure_ep(struct fz_dev *dev)
{
	/* パラメータ 12 バイトのうち 4 バイト目だけが 0x03 */
	u8 params[12];
	u8 resp[FZ_SECURE_BLOCK_SIZE];
	int ret;

	memset(params, 0, sizeof(params));
	params[3] = 0x03;
	ret = fz_secure_command(dev, 0x07010600, 3, params, sizeof(params),
				true, true, resp);
	if (ret)
		return ret;
	/* 応答ブロック (処理済み) の [16:32] が Contents Key */
	memcpy(dev->contents_key, resp + 16, 16);
	dev->has_contents_key = true;
	return 0;
}

/* APDU を 1 往復させ、応答の長さを返す。失敗は -errno */
int fz_bcas_relay(struct fz_dev *dev, const u8 *apdu, size_t len,
		  u8 *resp, size_t cap, size_t *resp_len)
{
	u8 msg[64];
	int ret = fz_bcas_send(dev, apdu, len);

	if (ret)
		return ret;
	fz_get_ack(dev, 3000, msg, sizeof(msg));
	if (dev->ops && dev->ops->msleep)
		dev->ops->msleep(dev->priv, 50);
	return fz_bcas_recv(dev, resp, cap, resp_len);
}

int fz_bcas_init_reader(struct fz_dev *dev, struct fz_card_info *info)
{
	static const u8 apdu_int[5] = { 0x90, 0x30, 0x00, 0x00, 0x00 };
	static const u8 apdu_idi[5] = { 0x90, 0x32, 0x00, 0x00, 0x00 };
	u8 msg[64];
	u8 resp[512];
	size_t resp_len = 0;
	bool ready = false;
	int ret, i;

	ret = fz_api_cmd(dev, 0x0a, 0x00, 0x00, 0x01);
	if (ret)
		return ret;
	fz_get_ack(dev, 2000, msg, sizeof(msg));
	ret = fz_api_cmd(dev, 0x0a, 0x01, 0x00, 0x01);
	if (ret)
		return ret;
	fz_get_ack(dev, 2000, msg, sizeof(msg));
	for (i = 0; i < 20; i++) {
		u8 nibble;

		ret = fz_bcas_state(dev, &nibble, NULL);
		if (ret)
			return ret;
		if (nibble == 3) {
			ready = true;
			break;
		}
		if (nibble != 2)
			break;
		if (dev->ops && dev->ops->msleep)
			dev->ops->msleep(dev->priv, 20);
	}
	if (!ready)
		return -ENODEV;
	ret = fz_bcas_relay(dev, apdu_int, sizeof(apdu_int), resp, sizeof(resp), &resp_len);
	if (ret)
		return ret;
	if (info) {
		memset(info, 0, sizeof(*info));
		if (resp_len >= 58) {
			memcpy(info->system_key, resp + 10, 32);
			memcpy(info->cbc_init, resp + 42, 8);
			for (i = 0; i < 8; i++)
				info->card_id = (info->card_id << 8) | resp[50 + i];
		}
	}
	/* IDI の応答は初期化の成否に使わない (公式フローでも読み捨てる) */
	if (fz_bcas_relay(dev, apdu_idi, sizeof(apdu_idi), resp, sizeof(resp), &resp_len))
		FZ_LOG(dev, FZ_LOG_ERR, "fz: IDI response failed\n");
	return 0;
}

int fz_bcas_init(struct fz_dev *dev, struct fz_card_info *info)
{
	int ret = fz_bcas_init_reader(dev, info);

	if (ret)
		return ret;
	/* retainSecureEP の前後に 0x04020200 を挟むのが公式の形 */
	fz_send_0402(dev);
	ret = fz_retain_secure_ep(dev);
	if (ret)
		return ret;
	fz_send_0402(dev);
	return 0;
}
