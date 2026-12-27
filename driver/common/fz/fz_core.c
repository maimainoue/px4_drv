/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * fz_core.c - GV-MVP/FZ 系の制御経路 (fz_core.h)
 *
 * レジスタと API のフレーミング、起動、Secure Auth、周期セキュア
 * コマンド対、定常ポーリング、TRC 投入、ストリームの開始と停止、
 * 終了処理を置く。B-CAS の中継は fz_bcas.c、チューナーは fz_tuner.c。
 * 暗号は dth11_crypto (SHA-1 と AES-128) を再利用する。
 */
#include "fz_core.h"
#include "fz_internal.h"
#include "fz_tables.h"

#include "dth11_crypto.h"

/* ---- 認証の定数 (PROTOCOL.md の付録 C) ---- */

const u8 fz_driver_version[32] = {
	0x15, 0x00, 0x95, 0xf8, 0xc5, 0x08, 0x43, 0xa5, 0xa9, 0x45, 0xf2, 0x5b, 0x63, 0x73, 0x3e, 0x0b,
	0x36, 0x42, 0x63, 0x09, 0x4a, 0x1d, 0x4e, 0x9e, 0x9a, 0x33, 0x95, 0xf8, 0xc5, 0x08, 0xa2, 0x52,
};

const u8 fz_magic_number[28] = {
	0xc2, 0x94, 0xa1, 0xbd, 0x41, 0xa9, 0xe3, 0x8e, 0xf3, 0x5b, 0xa1, 0x83, 0x6b, 0x93, 0xda, 0x6c,
	0xd9, 0x5a, 0x1f, 0x24, 0x8b, 0xa9, 0x3d, 0x6b, 0x39, 0xd2, 0xa3, 0x6b,
};

const u8 fz_password_list[16][32] = {
	{ 0x25, 0x59, 0xd4, 0x29, 0xc2, 0xfb, 0xbf, 0xd2, 0x30, 0x93, 0x01, 0x71, 0x2f, 0x89, 0x01, 0xed,
	  0x8e, 0x94, 0xb0, 0xf3, 0x4e, 0x1f, 0xb8, 0x27, 0x83, 0xd9, 0x1b, 0xe2, 0xb8, 0x98, 0xa0, 0xd1 },
	{ 0x9e, 0x4e, 0xd3, 0x72, 0x51, 0x03, 0x3c, 0x64, 0xd6, 0xb1, 0x1a, 0xc8, 0x86, 0xf7, 0xc8, 0xaa,
	  0x4b, 0x3e, 0xdd, 0xa5, 0x0e, 0x87, 0x5a, 0xc0, 0x6c, 0xc2, 0x3d, 0xd1, 0x05, 0x53, 0xe1, 0x04 },
	{ 0x7d, 0xde, 0x0c, 0xe5, 0xa0, 0x35, 0x1b, 0x3b, 0x15, 0x92, 0x17, 0xe1, 0xb4, 0x60, 0xc3, 0x46,
	  0x59, 0x8d, 0xd5, 0x4c, 0xf9, 0x10, 0x47, 0xb0, 0x59, 0x94, 0x9c, 0xd0, 0xfc, 0xa5, 0x95, 0x60 },
	{ 0xf6, 0xbe, 0x41, 0xe6, 0x6c, 0xa1, 0x20, 0x36, 0x70, 0x45, 0xd2, 0xe0, 0x07, 0x4b, 0x3d, 0x54,
	  0x08, 0x13, 0x47, 0x1d, 0xda, 0x18, 0x3f, 0x8e, 0xb4, 0x4b, 0xd7, 0x97, 0xe5, 0x89, 0x8b, 0x0d },
	{ 0xf5, 0x5b, 0x71, 0x26, 0x82, 0xa0, 0xec, 0x53, 0x4d, 0x34, 0x77, 0x2e, 0x34, 0xda, 0x1e, 0x59,
	  0x2e, 0xda, 0xa5, 0xca, 0xb8, 0xf1, 0xd5, 0x10, 0x42, 0xf2, 0x25, 0x56, 0x08, 0x87, 0x45, 0x46 },
	{ 0x5c, 0x30, 0xf9, 0xf5, 0xb3, 0xd9, 0x1c, 0x26, 0x8f, 0xc0, 0x3b, 0x55, 0x9e, 0x79, 0xb6, 0x05,
	  0x97, 0x86, 0x47, 0x3b, 0x6f, 0xa3, 0xe1, 0x7c, 0x7e, 0xd5, 0xcd, 0x0d, 0xa1, 0x50, 0x2f, 0xe3 },
	{ 0x7d, 0xed, 0x56, 0x9c, 0xf8, 0xc2, 0x82, 0x9f, 0x49, 0x21, 0x1d, 0xd0, 0xe3, 0x0a, 0x8b, 0x09,
	  0x93, 0xc9, 0x6d, 0x1b, 0xfe, 0x0d, 0x14, 0x66, 0x7f, 0x2b, 0x01, 0x74, 0x3f, 0xbf, 0xcb, 0x7c },
	{ 0x7d, 0xba, 0xd7, 0xa2, 0x0c, 0x58, 0xbf, 0xb7, 0x5e, 0x48, 0x8f, 0xb0, 0x24, 0xea, 0x07, 0x33,
	  0x90, 0xd5, 0x7f, 0x69, 0xad, 0xd5, 0x9f, 0x28, 0xf8, 0x22, 0xa7, 0x7b, 0x79, 0xc5, 0x02, 0xde },
	{ 0x9b, 0xdb, 0x72, 0xb2, 0x6d, 0x24, 0x1f, 0x5c, 0xa8, 0xd6, 0xa8, 0x07, 0xdb, 0x46, 0x18, 0x6b,
	  0x7a, 0xa5, 0x2f, 0x45, 0xc0, 0xaa, 0x23, 0xc0, 0xd6, 0x01, 0xa5, 0xb0, 0x0b, 0x75, 0x25, 0x64 },
	{ 0x47, 0x28, 0x44, 0xe0, 0x21, 0x87, 0xc0, 0x1b, 0x4d, 0x96, 0x24, 0x40, 0x77, 0x6f, 0xe3, 0xf1,
	  0xc3, 0xbc, 0xad, 0x06, 0x2d, 0xb2, 0xc5, 0x65, 0x5f, 0x54, 0xdd, 0x11, 0x4a, 0x2d, 0x08, 0xe4 },
	{ 0x79, 0x0c, 0x4f, 0x02, 0x1e, 0x59, 0xd4, 0xf9, 0x07, 0x3d, 0xd8, 0x93, 0xc0, 0x26, 0x91, 0xbf,
	  0x06, 0xcd, 0xd3, 0x7f, 0x21, 0xb3, 0x67, 0xe3, 0x50, 0xc2, 0x58, 0x69, 0x43, 0x16, 0xad, 0x50 },
	{ 0x2e, 0x1c, 0x82, 0x8e, 0xdd, 0x2f, 0xb5, 0x9c, 0x83, 0xb7, 0x5c, 0x3e, 0x2a, 0x4b, 0x08, 0xf6,
	  0x09, 0x69, 0x0f, 0x82, 0x80, 0xd2, 0x9d, 0x24, 0x2a, 0xbd, 0xa3, 0x75, 0xa7, 0x3f, 0x6d, 0x11 },
	{ 0xb7, 0xb6, 0xe6, 0x35, 0x71, 0xea, 0x21, 0xae, 0x8b, 0xc3, 0xd9, 0x7c, 0x23, 0xcc, 0xa6, 0x55,
	  0x8a, 0xef, 0x34, 0x0e, 0x5f, 0xec, 0x49, 0x0c, 0x38, 0xb5, 0x58, 0xb8, 0x7e, 0xa8, 0x7e, 0xe4 },
	{ 0xe1, 0x69, 0xbf, 0x62, 0xfe, 0xa7, 0xee, 0x5f, 0xf9, 0x9c, 0xb6, 0x82, 0x78, 0x9d, 0x5d, 0x03,
	  0x72, 0xf8, 0xf3, 0xd6, 0x9a, 0xc8, 0x65, 0x67, 0xc0, 0x19, 0xf7, 0xe7, 0xa9, 0x1e, 0x92, 0x4c },
	{ 0xf9, 0x2d, 0x71, 0x0c, 0x78, 0xd4, 0xcf, 0xf1, 0xf4, 0x4b, 0xf2, 0x9e, 0xb4, 0x7d, 0x38, 0x43,
	  0xdd, 0x5d, 0x1b, 0xbb, 0xc3, 0x5c, 0x81, 0x2d, 0x9b, 0x7b, 0xfd, 0xe1, 0x54, 0x9b, 0x4c, 0xa2 },
	{ 0x8f, 0x9d, 0xd2, 0xb4, 0xc1, 0x37, 0x32, 0xc6, 0x99, 0xb5, 0x56, 0x35, 0x37, 0xd2, 0x83, 0x0f,
	  0x34, 0x59, 0x2d, 0xe0, 0x31, 0xa2, 0x73, 0x70, 0x7b, 0x75, 0x5c, 0x49, 0xca, 0x59, 0x64, 0x80 },
};

/* ---- 小物 ---- */

/* 先頭 count バイトを 2 バイトずつ前後入れ替える */
static void swap16(u8 *buf, size_t count)
{
	size_t i;

	for (i = 0; i + 1 < count; i += 2) {
		u8 t = buf[i];

		buf[i] = buf[i + 1];
		buf[i + 1] = t;
	}
}

/* 4 バイトごとの並びを逆にする */
static void bswap32(const u8 *in, u8 *out, size_t len)
{
	size_t i;

	for (i = 0; i + 3 < len; i += 4) {
		out[i] = in[i + 3];
		out[i + 1] = in[i + 2];
		out[i + 2] = in[i + 1];
		out[i + 3] = in[i];
	}
}

/* AES-CBC (IV は全ゼロ)。len は 16 の倍数 */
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

static void msleep(struct fz_dev *dev, unsigned int ms)
{
	if (dev->ops && dev->ops->msleep)
		dev->ops->msleep(dev->priv, ms);
}

void fz_dev_init(struct fz_dev *dev, const struct fz_ops *ops, void *priv,
		 u8 ep_out, u8 ep_ts, u8 ep_int)
{
	memset(dev, 0, sizeof(*dev));
	dev->ops = ops;
	dev->priv = priv;
	dev->ep_out = ep_out;
	dev->ep_ts = ep_ts;
	dev->ep_int = ep_int;
}

/* ---- レジスタと API のフレーミング ---- */

int fz_reg_read(struct fz_dev *dev, u32 reg, void *buf, size_t len)
{
	int ret;

	if (!dev->ops || !dev->ops->control_in)
		return -ENOSYS;
	ret = dev->ops->control_in(dev->priv, 0xc0, FZ_REQ_REG,
				   (u16)((reg >> 8) & 0xf00), (u16)(reg & 0xffff),
				   buf, len, FZ_CTRL_TIMEOUT_MS);
	return ret < 0 ? ret : 0;
}

int fz_reg_write(struct fz_dev *dev, u32 reg, const void *buf, size_t len)
{
	int ret;

	if (!dev->ops || !dev->ops->control_out)
		return -ENOSYS;
	ret = dev->ops->control_out(dev->priv, 0x40, FZ_REQ_REG,
				    (u16)((reg >> 8) & 0xf00), (u16)(reg & 0xffff),
				    buf, len, FZ_CTRL_TIMEOUT_MS);
	return ret < 0 ? ret : 0;
}

int fz_read_state(struct fz_dev *dev, u16 *state)
{
	u8 b[2];
	int ret = fz_reg_read(dev, FZ_REG_STATE, b, sizeof(b));

	if (ret)
		return ret;
	*state = (u16)(((u16)b[0] << 8) | b[1]);
	return 0;
}

int fz_chip_window(struct fz_dev *dev, u8 out[8])
{
	return fz_reg_read(dev, FZ_REG_WINDOW, out, 8);
}

int fz_read_irq_status(struct fz_dev *dev, u16 *irq)
{
	u8 b[2];
	int ret = fz_reg_read(dev, FZ_REG_IRQ_STATUS, b, sizeof(b));

	if (ret)
		return ret;
	*irq = (u16)(((u16)b[0] << 8) | b[1]);
	return 0;
}

int fz_api_cmd(struct fz_dev *dev, u8 cmd, u8 a, u8 b, u8 c)
{
	u8 buf[6];
	int ret;

	if (!dev->ops || !dev->ops->control_out)
		return -ENOSYS;
	buf[0] = 0;
	buf[1] = dev->seq;
	buf[2] = cmd;
	buf[3] = a;
	buf[4] = b;
	buf[5] = c;
	dev->seq = (u8)(dev->seq + 1 >= 0x3f ? 0 : dev->seq + 1);
	ret = dev->ops->control_out(dev->priv, 0x40, FZ_REQ_API, 0, 0,
				    buf, sizeof(buf), FZ_CTRL_TIMEOUT_MS);
	return ret < 0 ? ret : 0;
}

int fz_get_ack(struct fz_dev *dev, u32 timeout_ms, u8 *buf, size_t cap)
{
	if (!dev->ops || !dev->ops->interrupt_in)
		return -ENOSYS;
	return dev->ops->interrupt_in(dev->priv, dev->ep_int, buf, cap, timeout_ms);
}

bool fz_wait_state_change(struct fz_dev *dev, int tries, u32 timeout_ms)
{
	u8 msg[64];
	int i;

	for (i = 0; i < tries; i++) {
		int n = fz_get_ack(dev, timeout_ms, msg, sizeof(msg));

		if (n > 0 && msg[0] == 0x20)
			return true;
	}
	return false;
}

int fz_window_write(struct fz_dev *dev, u32 base, const u8 *data, size_t len)
{
	size_t off;

	for (off = 0; off < len; off += 64) {
		size_t n = len - off;
		int ret;

		if (n > 64)
			n = 64;
		ret = fz_reg_write(dev, base + (u32)off, data + off, n);
		if (ret)
			return ret;
	}
	return 0;
}

int fz_window_read(struct fz_dev *dev, u32 base, u8 *data, size_t len)
{
	size_t off;

	for (off = 0; off < len; off += 64) {
		size_t n = len - off;
		int ret;

		if (n > 64)
			n = 64;
		ret = fz_reg_read(dev, base + (u32)off, data + off, n);
		if (ret)
			return ret;
	}
	return 0;
}

/* ---- 起動と IDLE 遷移 ---- */

static int bulk_write_all(struct fz_dev *dev, u8 ep, const u8 *data, size_t len)
{
	size_t sent = 0;

	if (!dev->ops || !dev->ops->bulk_out)
		return -ENOSYS;
	while (sent < len) {
		int n = dev->ops->bulk_out(dev->priv, ep, data + sent, len - sent, 5000);

		if (n < 0)
			return n;
		if (n == 0)
			return -EIO;
		sent += (size_t)n;
	}
	return 0;
}

int fz_boot(struct fz_dev *dev, const u8 *idle_fw, size_t len, u16 *state)
{
	u16 st;
	int ret, i;

	ret = fz_read_state(dev, &st);
	if (ret)
		return ret;
	if (st != FZ_STATE_RESIDENT) {
		*state = st;
		return 0;
	}
	/* IRQ の ready ビット (2 バイト目の 0x04) が立つのを待って消す */
	for (i = 0; i < 100; i++) {
		u8 b[2];

		ret = fz_reg_read(dev, FZ_REG_IRQ_STATUS, b, sizeof(b));
		if (ret)
			return ret;
		if (b[1] & 0x04)
			break;
		msleep(dev, 2);
	}
	{
		static const u8 clear[2] = { 0x00, 0x04 };

		ret = fz_reg_write(dev, FZ_REG_IRQ_STATUS, clear, sizeof(clear));
		if (ret)
			return ret;
	}
	if (dev->ops && dev->ops->clear_halt)
		dev->ops->clear_halt(dev->priv, dev->ep_out);
	ret = bulk_write_all(dev, dev->ep_out, idle_fw, len);
	if (ret)
		return ret;
	{
		static const u8 trig[2] = { 0x00, 0x04 };

		ret = fz_reg_write(dev, FZ_REG_BOOT_TRIG, trig, sizeof(trig));
		if (ret)
			return ret;
	}
	msleep(dev, 1000);
	ret = fz_read_state(dev, &st);
	if (ret)
		return ret;
	*state = st;
	return 0;
}

int fz_go_idle(struct fz_dev *dev, u16 *state)
{
	u16 st = 0;
	int ret, i;

	ret = fz_api_cmd(dev, 0x01, 0x00, 0x00, 0x00);
	if (ret)
		return ret;
	fz_wait_state_change(dev, 30, 500);
	{
		static const u8 clear[2] = { 0x00, 0x04 };

		ret = fz_reg_write(dev, FZ_REG_IRQ_STATUS, clear, sizeof(clear));
		if (ret)
			return ret;
	}
	msleep(dev, 200);
	for (i = 0; i < 5; i++) {
		ret = fz_read_state(dev, &st);
		if (ret)
			return ret;
		if (st == FZ_STATE_IDLE) {
			*state = st;
			return 0;
		}
		msleep(dev, 500);
	}
	*state = st;
	return -ETIMEDOUT;
}

int fz_return_to_idle(struct fz_dev *dev, u16 *state)
{
	u16 st = 0;
	int ret, i;

	ret = fz_api_cmd(dev, 0x05, 0x00, 0x00, 0x04);
	if (ret)
		return ret;
	fz_wait_state_change(dev, 5, 2000);
	ret = fz_api_cmd(dev, 0x05, 0x00, 0x00, 0x01);
	if (ret)
		return ret;
	fz_wait_state_change(dev, 5, 2000);
	msleep(dev, 500);
	for (i = 0; i < 10; i++) {
		ret = fz_read_state(dev, &st);
		if (ret)
			return ret;
		if (st == FZ_STATE_IDLE) {
			*state = st;
			return 0;
		}
		msleep(dev, 500);
	}
	*state = st;
	return -ETIMEDOUT;
}

/* ---- セキュアコマンド ---- */

static void put_split(u8 *dst, u32 v)
{
	dst[0] = (u8)(v >> 16);
	dst[1] = (u8)(v >> 24);
	dst[2] = (u8)v;
	dst[3] = (u8)(v >> 8);
}

void fz_secure_build_block(u8 block[FZ_SECURE_BLOCK_SIZE], u32 cmd_id,
			   u32 param_count, const void *params, size_t params_len)
{
	memset(block, 0, FZ_SECURE_BLOCK_SIZE);
	put_split(block, cmd_id);
	put_split(block + 8, param_count);
	block[12] = block[13] = block[14] = block[15] = 0xff;
	if (params && params_len) {
		if (params_len > FZ_SECURE_BLOCK_SIZE - 16)
			params_len = FZ_SECURE_BLOCK_SIZE - 16;
		memcpy(block + 16, params, params_len);
	}
}

void fz_secure_process_response(u8 block[FZ_SECURE_BLOCK_SIZE], const u8 key[16])
{
	swap16(block, 510);
	if (key) {
		u8 cipher[496];
		int i;

		for (i = 0; i < 248; i++) {
			cipher[i * 2] = block[12 + i * 2 + 1];
			cipher[i * 2 + 1] = block[12 + i * 2];
		}
		aes_cbc(key, cipher, sizeof(cipher), false);
		memcpy(block + 12, cipher, sizeof(cipher));
	}
}

static u32 wire_dword(const u8 *wire, size_t off)
{
	u32 lo = (u32)wire[off] | ((u32)wire[off + 1] << 8);
	u32 hi = (u32)wire[off + 2] | ((u32)wire[off + 3] << 8);

	return (lo << 16) | hi;
}

void fz_secure_decode(const u8 block[FZ_SECURE_BLOCK_SIZE], u8 decoded[256],
		      u32 *status, u32 *param_count)
{
	u32 pc = wire_dword(block, 8);
	u32 st = wire_dword(block, 4);
	u32 i;

	memset(decoded, 0, 256);
	decoded[0] = (u8)st;
	decoded[1] = (u8)(st >> 8);
	decoded[2] = (u8)(st >> 16);
	decoded[3] = (u8)(st >> 24);
	for (i = 0; i < pc; i++) {
		size_t off = 4 + (size_t)i * 4;
		u32 v;

		if (off + 4 > 256)
			break;
		v = wire_dword(block, 16 + (size_t)i * 4);
		decoded[off] = (u8)v;
		decoded[off + 1] = (u8)(v >> 8);
		decoded[off + 2] = (u8)(v >> 16);
		decoded[off + 3] = (u8)(v >> 24);
	}
	if (status)
		*status = st;
	if (param_count)
		*param_count = pc;
}

int fz_secure_command(struct fz_dev *dev, u32 cmd_id, u32 param_count,
		      const void *params, size_t params_len,
		      bool encrypt_req, bool decrypt_resp,
		      u8 resp[FZ_SECURE_BLOCK_SIZE])
{
	u8 block[FZ_SECURE_BLOCK_SIZE];
	u8 msg[64];
	bool encrypted = encrypt_req && dev->has_session_key;
	bool got = false;
	int ret, i;

	fz_secure_build_block(block, cmd_id, param_count, params, params_len);
	if (encrypted) {
		u8 cipher[496];

		aes_cbc(dev->session_key, block + 12, 496, true);
		/* 暗号文は 2 バイトずつ入れ替えて戻してから全体を入れ替える */
		for (i = 0; i < 248; i++) {
			cipher[i * 2] = block[12 + i * 2 + 1];
			cipher[i * 2 + 1] = block[12 + i * 2];
		}
		memcpy(block + 12, cipher, sizeof(cipher));
		swap16(block, 510);
	} else {
		swap16(block, 12);
	}
	ret = fz_window_write(dev, FZ_REG_SECURE, block, sizeof(block));
	if (ret)
		return ret;
	ret = fz_api_cmd(dev, 0x08, 0x00, 0x00, 0x00);
	if (ret)
		return ret;
	for (i = 0; i < 20 && !got; i++)
		got = fz_get_ack(dev, 500, msg, sizeof(msg)) > 0;
	if (!got)
		FZ_LOG(dev, FZ_LOG_ERR, "fz: no ACK for secure command 0x%08x\n", cmd_id);
	ret = fz_window_read(dev, FZ_REG_SECURE, resp, FZ_SECURE_BLOCK_SIZE);
	if (ret)
		return ret;
	fz_secure_process_response(resp, decrypt_resp && dev->has_session_key ?
				     dev->session_key : NULL);
	return 0;
}

/* ---- Secure Auth ---- */

/*
 * 公式ドライバが認証前に 1 回だけ行う割り込み一括設定。
 * API [03] のあと 2 つのバンクへ決まった値を書き、0x901b4 の
 * ビット 2 から 9 を読み戻しながら 1 つずつ立てる。
 * 第 2 バンクを触らない実装でも認証と受信は通るが、公式の形に合わせる。
 * 失敗しても認証は続行する (ログだけに残す)。
 */
static void interrupt_setup(struct fz_dev *dev)
{
	static const struct {
		u32 reg;
		u8 data[2];
	} writes[] = {
		{ FZ_REG_IRQ_ENABLE, { 0x00, 0x00 } },
		{ FZ_REG_IRQ_STATUS, { 0x0f, 0xfc } },
		{ FZ_REG_IRQ2_ENABLE, { 0x00, 0x00 } },
		{ FZ_REG_STAT_901B0, { 0xf3, 0xfe } },
		{ FZ_REG_IRQ_ENABLE, { 0x0f, 0xf4 } },
	};
	u8 msg[64];
	size_t i;
	int bit;

	fz_get_ack(dev, 200, msg, sizeof(msg));
	if (fz_api_cmd(dev, 0x03, 0x00, 0x00, 0x00))
		FZ_LOG(dev, FZ_LOG_ERR, "fz: interrupt setup: [03] failed\n");
	else if (fz_get_ack(dev, 500, msg, sizeof(msg)) < 0)
		FZ_LOG(dev, FZ_LOG_ERR, "fz: interrupt setup: no ACK for [03]\n");
	for (i = 0; i < sizeof(writes) / sizeof(writes[0]); i++) {
		if (fz_reg_write(dev, writes[i].reg, writes[i].data, 2))
			FZ_LOG(dev, FZ_LOG_ERR, "fz: interrupt setup: write 0x%05x failed\n",
			       writes[i].reg);
	}
	for (bit = 2; bit <= 9; bit++) {
		u8 v[2];
		u16 cur;

		if (fz_reg_read(dev, FZ_REG_IRQ2_ENABLE, v, 2))
			return;
		cur = (u16)(((u16)v[0] << 8) | v[1]);
		cur = (u16)(cur | (1u << bit));
		v[0] = (u8)(cur >> 8);
		v[1] = (u8)cur;
		if (fz_reg_write(dev, FZ_REG_IRQ2_ENABLE, v, 2))
			return;
	}
}

int fz_password_index(u8 secure_version)
{
	/* SHA1 の入力は magic number、secure_version、0x0b の 30 バイト */
	u8 in[30];
	u8 sum[20];

	memcpy(in, fz_magic_number, sizeof(fz_magic_number));
	in[28] = secure_version;
	in[29] = 0x0b;
	dth11_sha1(in, sizeof(in), sum);
	return sum[19] & 0x0f;
}

void fz_derive_session_key(const u8 decoded[256], const u8 password[32],
			   u8 challenge_hash[20], u8 key[16])
{
	u8 challenge[64];
	u8 h2[20];

	bswap32(decoded + 4, challenge, 32);
	bswap32(password, challenge + 32, 32);
	dth11_sha1(challenge, sizeof(challenge), challenge_hash);
	{
		u8 in[52];

		memcpy(in, challenge_hash, 20);
		bswap32(password, in + 20, 32);
		dth11_sha1(in, sizeof(in), h2);
	}
	memcpy(key, h2 + 16, 4);
	memcpy(key + 4, h2 + 6, 4);
	memcpy(key + 8, h2 + 11, 4);
	memcpy(key + 12, h2, 4);
}

int fz_authenticate(struct fz_dev *dev)
{
	u8 resp[FZ_SECURE_BLOCK_SIZE];
	u8 decoded[256];
	u8 challenge_hash[20];
	u8 key[16];
	u32 status;
	int idx, ret;

	interrupt_setup(dev);
	ret = fz_secure_command(dev, 0x01010000, 8, fz_driver_version, 32,
				false, false, resp);
	if (ret)
		return ret;
	fz_secure_decode(resp, decoded, &status, NULL);
	if (status != 0) {
		FZ_LOG(dev, FZ_LOG_ERR, "fz: CER_START status 0x%08x\n", status);
		return -EACCES;
	}
	idx = fz_password_index(decoded[0x27]);
	fz_derive_session_key(decoded, fz_password_list[idx], challenge_hash, key);
	ret = fz_secure_command(dev, 0x01020000, 5, challenge_hash, 20,
				false, false, resp);
	if (ret)
		return ret;
	fz_secure_decode(resp, decoded, &status, NULL);
	if (status != 0) {
		FZ_LOG(dev, FZ_LOG_ERR, "fz: CER_RES_SEND status 0x%08x\n", status);
		return -EACCES;
	}
	memcpy(dev->session_key, key, 16);
	dev->has_session_key = true;
	dev->pair_counter = 1;
	return 0;
}

/* ---- 周期セキュアコマンド対 ---- */

void fz_pair_params(const u8 processed_resp[FZ_SECURE_BLOCK_SIZE], u32 counter, u8 out[20])
{
	u8 in[32 + 28 + 4];

	memcpy(in, processed_resp + 16, 32);
	memcpy(in + 32, fz_magic_number, sizeof(fz_magic_number));
	in[60] = (u8)(counter >> 24);
	in[61] = (u8)(counter >> 16);
	in[62] = (u8)(counter >> 8);
	in[63] = (u8)counter;
	dth11_sha1(in, sizeof(in), out);
}

int fz_periodic_pair(struct fz_dev *dev, u32 *status1, u32 *status2)
{
	u8 resp[FZ_SECURE_BLOCK_SIZE];
	u8 decoded[256];
	u8 params[20];
	u32 s1 = 0, s2 = 0;
	int ret;

	/* cmd1 は平文で送るが、応答の領域は暗号化されている (このコマンドだけの例外) */
	ret = fz_secure_command(dev, 0x02010200, 0, NULL, 0, false, true, resp);
	if (ret)
		return ret;
	fz_secure_decode(resp, decoded, &s1, NULL);
	fz_pair_params(resp, dev->pair_counter, params);
	ret = fz_secure_command(dev, 0x02020400, 5, params, sizeof(params),
				true, true, resp);
	if (ret) {
		if (status1)
			*status1 = s1;
		return ret;
	}
	fz_secure_decode(resp, decoded, &s2, NULL);
	if (s1 == 0 && s2 == 0) {
		dev->pair_counter++;
		if (dev->pair_counter == 0)
			dev->pair_counter = 1;
	}
	if (status1)
		*status1 = s1;
	if (status2)
		*status2 = s2;
	return 0;
}

void fz_send_0402(struct fz_dev *dev)
{
	u8 resp[FZ_SECURE_BLOCK_SIZE];
	u8 decoded[256];
	u32 status, pc;

	/* 応答の領域は 0x02010200 と同様に暗号化されている前提で復号する。
	 * status と paramCount は平文領域なので影響しない。 */
	if (fz_secure_command(dev, 0x04020200, 0, NULL, 0, false, true, resp)) {
		FZ_LOG(dev, FZ_LOG_ERR, "fz: 04020200 failed\n");
		return;
	}
	fz_secure_decode(resp, decoded, &status, &pc);
	FZ_LOG(dev, FZ_LOG_DEBUG, "fz: 04020200 status 0x%08x, paramCount %u\n", status, pc);
}

int fz_release_secure(struct fz_dev *dev, u32 kind, u32 index, u32 *status)
{
	u8 params[8];
	u8 resp[FZ_SECURE_BLOCK_SIZE];
	u8 decoded[256];
	int ret;

	params[0] = (u8)(kind >> 24);
	params[1] = (u8)(kind >> 16);
	params[2] = (u8)(kind >> 8);
	params[3] = (u8)kind;
	params[4] = (u8)(index >> 24);
	params[5] = (u8)(index >> 16);
	params[6] = (u8)(index >> 8);
	params[7] = (u8)index;
	ret = fz_secure_command(dev, 0x07030400, 2, params, sizeof(params),
				true, true, resp);
	if (ret)
		return ret;
	fz_secure_decode(resp, decoded, status, NULL);
	return 0;
}

/* ---- 定常ポーリング ---- */

int fz_poll_status(struct fz_dev *dev, u16 *irq_out, u32 *counter_out)
{
	static const u32 stat_regs[] = { FZ_REG_STAT_901B0, 0x90198, 0x82002 };
	u8 msg[64];
	u8 b[4];
	u16 irq;
	size_t i;
	int ret;

	fz_get_ack(dev, 2, msg, sizeof(msg));
	ret = fz_read_irq_status(dev, &irq);
	if (ret)
		return ret;
	for (i = 0; i < sizeof(stat_regs) / sizeof(stat_regs[0]); i++) {
		ret = fz_reg_read(dev, stat_regs[i], b, 4);
		if (ret)
			return ret;
	}
	ret = fz_reg_read(dev, 0x82010, b, 4);
	if (ret)
		return ret;
	if (counter_out)
		*counter_out = (u32)b[0] | ((u32)b[1] << 8) | ((u32)b[2] << 16) | ((u32)b[3] << 24);
	if (irq != 0) {
		u8 w[2] = { (u8)(irq >> 8), (u8)irq };

		ret = fz_reg_write(dev, FZ_REG_IRQ_STATUS, w, sizeof(w));
		if (ret)
			return ret;
	}
	{
		static const u8 strobe[2] = { 0x00, 0x04 };

		fz_reg_write(dev, FZ_REG_STAT_901B0, strobe, sizeof(strobe));
	}
	if (irq_out)
		*irq_out = irq;
	return 0;
}

/* ---- TRC 投入とストリーム ---- */

int fz_load_trc(struct fz_dev *dev, const u8 *fw, size_t len, u16 *state)
{
	u8 msg[64];
	u32 reg;
	size_t i;
	int ret;

	if (len < 8 || memcmp(fw, FZ_FW_MAGIC, 8))
		return -EINVAL;
	for (reg = 0x1000; reg < 0x1500; reg += 2) {
		static const u8 zero[2] = { 0x00, 0x00 };

		ret = fz_reg_write(dev, reg, zero, sizeof(zero));
		if (ret)
			return ret;
	}
	for (i = 0; i < FZ_TRC_PARAM_COUNT; i++) {
		u8 v[2] = { fz_trc_params[i].hi, fz_trc_params[i].lo };

		ret = fz_reg_write(dev, fz_trc_params[i].reg, v, sizeof(v));
		if (ret)
			return ret;
	}
	ret = fz_api_cmd(dev, 0x04, 0x00, 0x00, 0x00);
	if (ret)
		return ret;
	fz_get_ack(dev, 1000, msg, sizeof(msg));
	if (dev->ops && dev->ops->clear_halt)
		dev->ops->clear_halt(dev->priv, dev->ep_out);
	ret = bulk_write_all(dev, dev->ep_out, fw, len);
	if (ret)
		return ret;
	msleep(dev, 1);
	ret = fz_api_cmd(dev, 0x04, 0x20, 0x00, 0x00);
	if (ret)
		return ret;
	fz_get_ack(dev, 1000, msg, sizeof(msg));
	fz_wait_state_change(dev, 20, 500);
	return fz_read_state(dev, state);
}

int fz_start_stream(struct fz_dev *dev)
{
	u8 msg[64];
	int ret, n;

	if (dev->ops && dev->ops->clear_halt)
		dev->ops->clear_halt(dev->priv, dev->ep_ts);
	ret = fz_api_cmd(dev, 0x05, 0x00, 0x00, 0x02);
	if (ret)
		return ret;
	n = fz_get_ack(dev, 1000, msg, sizeof(msg));
	if (n >= 6)
		FZ_LOG(dev, FZ_LOG_INFO,
		       "fz: start stream: ACK %02x %02x %02x %02x %02x %02x\n",
		       msg[0], msg[1], msg[2], msg[3], msg[4], msg[5]);
	else
		FZ_LOG(dev, FZ_LOG_ERR, "fz: start stream: ACK (none)\n");
	msleep(dev, 100);
	return 0;
}

void fz_stop_stream(struct fz_dev *dev)
{
	u8 msg[64];
	u16 before = 0, after = 0;
	bool have_before = !fz_read_state(dev, &before);
	int n;

	fz_api_cmd(dev, 0x05, 0x00, 0x00, 0x00);
	n = fz_get_ack(dev, 500, msg, sizeof(msg));
	if (fz_read_state(dev, &after)) {
		FZ_LOG(dev, FZ_LOG_ERR, "fz: stop stream: STATE unreadable after stop\n");
		return;
	}
	/* サブ 0x00 が STATE をどう残すかは、この行で前後を並べて確認する */
	if (n >= 6) {
		if (have_before)
			FZ_LOG(dev, FZ_LOG_INFO,
			       "fz: stop stream: STATE 0x%04x -> 0x%04x, ACK %02x %02x %02x %02x %02x %02x\n",
			       before, after, msg[0], msg[1], msg[2], msg[3], msg[4], msg[5]);
		else
			FZ_LOG(dev, FZ_LOG_INFO,
			       "fz: stop stream: STATE -> 0x%04x, ACK %02x %02x %02x %02x %02x %02x\n",
			       after, msg[0], msg[1], msg[2], msg[3], msg[4], msg[5]);
	} else {
		if (have_before)
			FZ_LOG(dev, FZ_LOG_INFO,
			       "fz: stop stream: STATE 0x%04x -> 0x%04x, ACK (none)\n",
			       before, after);
		else
			FZ_LOG(dev, FZ_LOG_INFO,
			       "fz: stop stream: STATE -> 0x%04x, ACK (none)\n", after);
	}
}

int fz_register_pid_filter(struct fz_dev *dev)
{
	u8 msg[64];
	size_t i;
	int ret;

	for (i = 0; i < FZ_PID_FILTER_COUNT; i++) {
		ret = fz_reg_write(dev, FZ_REG_PID_FILTER, fz_pid_filter_ch27[i], 6);
		if (ret)
			return ret;
		ret = fz_api_cmd(dev, 0x05, 0x01, 0x00, 0x00);
		if (ret)
			return ret;
		if (fz_get_ack(dev, 500, msg, sizeof(msg)) < 0)
			FZ_LOG(dev, FZ_LOG_ERR, "fz: PID filter %zu: no ACK\n", i);
	}
	return 0;
}

/* ---- 停止ステップと終了処理 ---- */

/* 停止ステップ 1 つ分の結果。ACK のバイト列は、コマンドが機器へ
 * 届いたかの切り分けに使うため、呼び出し側へも返す */
struct fz_step_result {
	bool ack_seen;
	bool change_seen;
	u8 ack[6];
	u16 state;	/* ステップ後の STATE (読めないときは state_valid が偽) */
	bool state_valid;
};

/*
 * 停止ステップ 1 つ分: コマンドを送り、ACK と STATE_CHANGE の
 * 両方が揃うまで割り込みメッセージへ反応する。公式ドライバの
 * EP3 ポンプは ACK には 0x0008、STATE_CHANGE には 0x0004 を
 * IRQ_STATUS へ書き戻し、状態遷移はこの反応の中で完了する。
 * 結果は INFO ログへ 1 行で残す (ACK の有無とバイト列、
 * STATE_CHANGE の有無、ステップ後の STATE)。成否の判断は
 * 呼び出し側が STATE を読んで行う。tag はログの出所で、終了処理と
 * 停止対のどちらの経路から呼ばれたかを示す。
 */
static void stop_step(struct fz_dev *dev, const char *tag, u8 cmd, u8 sub,
		      u16 want, const char *name, struct fz_step_result *result)
{
	u8 msg[64];
	struct fz_step_result res;
	bool ack_seen = false, change_seen = false;
	int i;

	memset(&res, 0, sizeof(res));
	if (fz_api_cmd(dev, cmd, 0x00, 0x00, sub)) {
		FZ_LOG(dev, FZ_LOG_ERR, "fz: %s: %s: send failed\n", tag, name);
		if (result)
			*result = res;
		return;
	}
	for (i = 0; i < 10 && !(ack_seen && change_seen); i++) {
		int n = fz_get_ack(dev, 200, msg, sizeof(msg));

		if (n <= 0)
			continue;
		if (n >= 6 && msg[0] == 0x10 && msg[4] == cmd) {
			static const u8 w[2] = { 0x00, 0x08 };

			if (!ack_seen)
				memcpy(res.ack, msg, 6);
			ack_seen = true;
			fz_reg_write(dev, FZ_REG_IRQ_STATUS, w, sizeof(w));
		} else if (msg[0] == 0x20) {
			static const u8 w[2] = { 0x00, 0x04 };

			change_seen = true;
			fz_reg_write(dev, FZ_REG_IRQ_STATUS, w, sizeof(w));
		} else {
			static const u8 w[2] = { 0x00, 0x08 };

			fz_reg_write(dev, FZ_REG_IRQ_STATUS, w, sizeof(w));
		}
	}
	res.ack_seen = ack_seen;
	res.change_seen = change_seen;
	res.state_valid = !fz_read_state(dev, &res.state);
	if (res.state_valid && ack_seen)
		FZ_LOG(dev, FZ_LOG_INFO,
		       "fz: %s: %s: ACK %02x %02x %02x %02x %02x %02x, STATE_CHANGE %s, STATE 0x%04x (want 0x%04x)\n",
		       tag, name, res.ack[0], res.ack[1], res.ack[2], res.ack[3],
		       res.ack[4], res.ack[5], change_seen ? "seen" : "missing",
		       res.state, want);
	else if (res.state_valid)
		FZ_LOG(dev, FZ_LOG_INFO,
		       "fz: %s: %s: ACK missing, STATE_CHANGE %s, STATE 0x%04x (want 0x%04x)\n",
		       tag, name, change_seen ? "seen" : "missing", res.state, want);
	else
		FZ_LOG(dev, FZ_LOG_INFO,
		       "fz: %s: %s: ACK %s, STATE_CHANGE %s, STATE unreadable (want 0x%04x)\n",
		       tag, name, ack_seen ? "seen" : "missing",
		       change_seen ? "seen" : "missing", want);
	if (result)
		*result = res;
}

/*
 * チャンネル変更の前の停止対。停止ステップの反応 (ACK と STATE_CHANGE への
 * IRQ 書き戻し) は終了処理の stop_step と同じものを使う。終了処理と
 * 違い、対の後の STATE を確かめ、TRC 状態へ戻らなければ失敗として返す
 * (呼び出し側は、この失敗のまま選局へ進まない)。
 *
 * 前提として、呼び出し側は EP TS の読み出しを回したまま呼ぶこと。
 * 読み出しを止めた後では、サブ 0x04 へ ACK が返っても STATE_CHANGE が
 * 来ず、STATE が 0x0002 に張り付く (実機確認、PROTOCOL.md §13)。
 * ホストは受信の停止時に、読み出しを止める前へ対を済ませる。
 */
int fz_stop_pair(struct fz_dev *dev, u16 *state)
{
	u16 st;
	int ret = fz_read_state(dev, &st);

	if (ret)
		return ret;
	FZ_LOG(dev, FZ_LOG_INFO, "fz: stop pair: STATE 0x%04x\n", st);
	if (st == FZ_STATE_TRC) {
		/* 終了処理と同じ理由で、IRQ の未クリアビットが残ったままだと
		 * 停止ステップが 0x0002 に張り付くため、先に全クリアして進める */
		static const u8 all[2] = { 0x07, 0xfc };

		fz_reg_write(dev, FZ_REG_IRQ_STATUS, all, sizeof(all));
		msleep(dev, 200);
		ret = fz_read_state(dev, &st);
		if (ret)
			return ret;
		FZ_LOG(dev, FZ_LOG_INFO,
		       "fz: stop pair: STATE after IRQ clear 0x%04x\n", st);
	}
	if (st == FZ_STATE_TRC || st == FZ_STATE_TRC_IRQ) {
		stop_step(dev, "stop pair", 0x05, 0x04, FZ_STATE_STOPPED,
			  "sub 0x04", NULL);
		ret = fz_read_state(dev, &st);
		if (ret)
			return ret;
		if (st != FZ_STATE_STOPPED) {
			*state = st;
			FZ_LOG(dev, FZ_LOG_ERR,
			       "fz: stop pair: STATE 0x%04x after sub 0x04 (want 0x%04x)\n",
			       st, FZ_STATE_STOPPED);
			return -ETIMEDOUT;
		}
	}
	if (st == FZ_STATE_STOPPED) {
		stop_step(dev, "stop pair", 0x05, 0x01, FZ_STATE_TRC,
			  "sub 0x01", NULL);
		ret = fz_read_state(dev, &st);
		if (ret)
			return ret;
	}
	*state = st;
	FZ_LOG(dev, FZ_LOG_INFO, "fz: stop pair: done, STATE 0x%04x\n", st);
	if (st != FZ_STATE_TRC && st != FZ_STATE_TRC_IRQ)
		return -ETIMEDOUT;
	return 0;
}

static void release_log(struct fz_dev *dev, u32 kind, u32 index)
{
	u32 status = 0;

	if (fz_release_secure(dev, kind, index, &status))
		FZ_LOG(dev, FZ_LOG_ERR, "fz: shutdown: release (%u, %u) failed\n", kind, index);
	else
		FZ_LOG(dev, FZ_LOG_DEBUG, "fz: shutdown: release (%u, %u) status 0x%08x\n",
		       kind, index, status);
}

void fz_shutdown(struct fz_dev *dev)
{
	u16 st;
	int ret = fz_read_state(dev, &st);

	if (ret) {
		FZ_LOG(dev, FZ_LOG_ERR, "fz: shutdown: STATE unreadable\n");
		return;
	}
	if (st == FZ_STATE_TRC || st == FZ_STATE_TRC_IRQ) {
		if (st == FZ_STATE_TRC) {
			/* IRQ の未クリアビットが残ったままだと停止ステップが
			 * 0x0002 に張り付くため、先に全クリアして進める */
			static const u8 all[2] = { 0x07, 0xfc };

			fz_reg_write(dev, FZ_REG_IRQ_STATUS, all, sizeof(all));
			msleep(dev, 200);
		}
		release_log(dev, 3, 2);
		stop_step(dev, "shutdown", 0x05, 0x04, FZ_STATE_STOPPED,
			  "stop sub 0x04", NULL);
		{
			static const u8 w[2] = { 0x00, 0x40 };

			fz_reg_write(dev, FZ_REG_STAT_901B0, w, sizeof(w));
		}
		/* 公式の最終終了では 0x04 から 0x01 まで約 2 秒空く */
		msleep(dev, 2000);
		stop_step(dev, "shutdown", 0x05, 0x01, FZ_STATE_TRC,
			  "stop sub 0x01", NULL);
		stop_step(dev, "shutdown", 0x01, 0x00, FZ_STATE_IDLE, "IDLE", NULL);
	} else if (st != FZ_STATE_IDLE) {
		FZ_LOG(dev, FZ_LOG_ERR, "fz: shutdown: unexpected STATE 0x%04x\n", st);
		return;
	}
	release_log(dev, 3, 1);
	release_log(dev, 9, 0);
	/* セッションの状態は一括して破棄し、再接続後に古い状態を使わない */
	memset(dev->session_key, 0, sizeof(dev->session_key));
	memset(dev->contents_key, 0, sizeof(dev->contents_key));
	dev->has_session_key = false;
	dev->has_contents_key = false;
	dev->pair_counter = 0;
}
