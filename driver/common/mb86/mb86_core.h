/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * mb86_core.h - Fujitsu MB86 系 SoC (boot0 直接方式) の共通層
 *
 * OS 非依存。USB の制御転送と時間は struct mb86_ops の関数で受け取るので、同じコードを、ユーザー空間の試験
 * (libusb) とカーネルモジュールの両方で使える。
 *
 * 機材の仕組み (recmb86 で実証した範囲):
 *  - ホストはベンダー要求 0xBC で、機材のメモリとレジスタを、24 ビットのアドレスで直接読み書きする。
 *    読み出しは 1 回 64 バイトまで。書き込みは、この共通層では 1 回 4 バイトに区切る
 *    (機種によっては 64 バイトの書き込みも通るが、4 バイトは全系統で通る)。
 *  - 0x80000 <= addr < 0xA0000 の窓アドレスは、boot0 が (addr & 0x3FFFF) + 0xF00000 の CPU アドレスへ変換する。
 *    機材内プログラムへ渡すアドレスは、窓ではなく変換後の CPU アドレスで渡す。
 *  - マスク付き書き込み (wValue の最下位ビット 1) は、値 4 バイト + マスク 4 バイトの 8 バイトを 1 回で送る。
 *  - 機種差 (チップ窓、STATE、hook、署名、body、staging、magic、交換の起動方法、カードの判定) は
 *    struct mb86_target に閉じ込める。使うのは FZ (fz_target.c)、DT295 系 (dt295_target.c)、
 *    XZ 系 (xz_target.c。交換はパケット型ではなく郵便受け方式で、操作は xz_mailbox.c)、
 *    torne (torne_target.c。郵便受け方式で、操作は torne_mailbox.c、カードのリセット列は専用)。
 */
#ifndef MB86_CORE_H
#define MB86_CORE_H

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/string.h>
#include <linux/errno.h>
#else
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#endif

#define MB86_PACKET_SIZE 64u
#define MB86_BODY_SAVE_MAX 512u
#define MB86_HOOK_SAVE_MAX 64u

/* パケット (+8) の操作番号と応答の状態。レイアウトは recmb86 のパケット交換型そのまま:
 * +0 magic、+4 連番、+8 操作番号 (応答では状態)、+12/+16 引数と結果、+20 ABI 版 (PUMP では読み出し位置)、+24.. 結果データ。 */
#define MB86_OP_PING 1u
#define MB86_OP_PEEK 2u
#define MB86_OP_MEMTEST 3u
#define MB86_OP_PUMP 4u
#define MB86_STATUS_OK 0u
#define MB86_STATUS_INVALID 5u

#define MB86_LOG_ERR 0
#define MB86_LOG_INFO 1
#define MB86_LOG_DEBUG 2

/* カードの挿入判定の系統差。 */
enum mb86_card_present_mode {
	/* IRQ 語 (0xFEA01C) の bit10 単独 (MB8AC018 系: FZ / XZ で実証) */
	MB86_CARD_PRESENT_IRQ_BIT10 = 0,
	/* IRQ bit10 と挿入端子語 (0xF00224 の上位バイト) の XOR (MB8AC031 系: DT295 で実証) */
	MB86_CARD_PRESENT_IRQ_XOR_INSERT = 1,
	/* IRQ bit10 が立っていないときに挿入 (torne。FZ / XZ と極性が逆) */
	MB86_CARD_PRESENT_IRQ_BIT10_INVERTED = 2,
};

/* hook の書き方。復元は、導入と逆の順序で書く。 */
enum mb86_hook_write {
	/* 末尾側から 4 バイト単位 (FZ。設置途中の IN 転送が半端な hook に当たらない順序) */
	MB86_HOOK_TAIL_FIRST = 0,
	/* 1 回の転送で全体を書く (DT295 系) */
	MB86_HOOK_SINGLE = 1,
	/* 先頭側から 4 バイト単位 (XZ 系。hook が次の書き込み要求自身の経路にあるための順序) */
	MB86_HOOK_FRONT_FIRST = 2,
};

/* カードのリセット列で使う third の決め方。 */
enum mb86_card_third_mode {
	/* 記述子の card_third をそのまま使う (MB8AC018 系は 0) */
	MB86_CARD_THIRD_FIXED = 0,
	/* 端子語 (極性 0xF00220 / 挿入 0xF00224 / 第 3 0xF0022C) から導出する (MB8AC031 系) */
	MB86_CARD_THIRD_PIN_WORDS = 1,
};

/* 機種 1 件の記述子。hook_patch は hook_len バイト全体のパッチ済みバイト列 (スタブ + 埋め草を含む)。 */
struct mb86_target {
	const char *name;
	u32 chip_address;		/* チップ窓の先頭 */
	const u8 *chip_expect;		/* 期待する識別文字列 (chip_expect_len バイト) */
	unsigned int chip_expect_len;
	u32 state_address;		/* STATE 語 (起動直後は上位 16 ビットが 0) */
	u32 signature_address;		/* boot0 の署名 */
	const u8 *signature;
	unsigned int signature_len;
	u32 hook_address;
	unsigned int hook_len;
	const u8 *hook_original;
	const u8 *hook_patch;
	u32 body_address;
	const u8 *body;
	unsigned int body_len;
	unsigned int body_save_len;	/* 原状保存する長さ (body_len 以上、MB86_BODY_SAVE_MAX 以下) */
	u32 staging_address;		/* パケット交換型の staging (制御ブロック) */
	u32 packet_magic;
	/*
	 * 交換の起動方法。0 なら、staging へ語順を逆に書いて IN 読みで起動する (FZ)。
	 * 非 0 なら、その値を wValue にした OUT で 64 バイトを 1 回で書き、IN 読みで応答を取る (DT295 系。値はアドレス上位とマーカの下位バイト)。
	 */
	u16 exchange_marker;
	enum mb86_hook_write hook_write;
	/*
	 * 郵便受け方式 (XZ 系) の置き場。0 以外なら、導入のとき body の書き込みの後・hook の前に、
	 * mailbox + 0 へ 0、+ 0x10 へリング先頭 (CPU アドレス)、+ 0x14 へその終わりを書く。
	 */
	u32 mailbox_address;
	u32 mailbox_ring_base;
	u32 mailbox_ring_size;
	u32 card_third;			/* カードのリセット列の途中で LINES へ書く値 (third_mode が FIXED のとき) */
	enum mb86_card_present_mode card_present_mode;
	enum mb86_card_third_mode card_third_mode;
};

/* ホストから見た機材: USB の制御転送、時間、ログ。排他は呼び出し側 (1 転送ずつ完結させる) が持つ。 */
struct mb86_ops {
	/* ベンダー要求 0xBC の制御転送 (request_type は 0xC0 または 0x40)。長さ、または -errno を返す。 */
	int (*control)(void *priv, u8 request_type, u16 value, u16 index, void *buf, u16 len, unsigned int timeout_ms);
	void (*msleep)(void *priv, unsigned int ms);
	u64 (*now_ms)(void *priv); /* 単調増加のミリ秒 */
	void (*log)(void *priv, int level, const char *fmt, ...);
	/*
	 * 任意: パケット交換の組 (書き込みと応答の読み) の間、他の制御転送を挟まないためのロック。
	 * DT295 系のマーカ OUT は組の原子性が要るため、カーネル側が提供する。NULL なら使わない。
	 */
	int (*lock)(void *priv);
	void (*unlock)(void *priv);
};

struct mb86_bridge {
	const struct mb86_ops *ops;
	void *priv;
	const struct mb86_target *target;	/* 導入した記述子 (復元で使う) */
	bool program_installed;			/* hook と本体を導入している */
	u8 saved_body[MB86_BODY_SAVE_MAX];	/* 導入前の本体の領域 */
	u8 saved_hook[MB86_HOOK_SAVE_MAX];	/* 導入前の hook */
	u32 seq;				/* パケットの連番 */
};

#ifdef __cplusplus
extern "C" {
#endif

void mb86_bridge_init(struct mb86_bridge *b, const struct mb86_ops *ops, void *priv);

/* ---- リンク (mb86_link.c): 24 ビットのアドレス ---- */
int mb86_read(struct mb86_bridge *b, u32 address, void *buf, unsigned int len);		/* 64 バイトずつに分ける */
int mb86_write(struct mb86_bridge *b, u32 address, const void *buf, unsigned int len);	/* 4 バイトずつに分ける */
int mb86_write_once(struct mb86_bridge *b, u32 address, const void *buf, unsigned int len);	/* 1 回の転送で書く (64 バイトまで) */
int mb86_read32(struct mb86_bridge *b, u32 address, u32 *value);
int mb86_write32(struct mb86_bridge *b, u32 address, u32 value);
int mb86_read16(struct mb86_bridge *b, u32 address, u16 *value);
/* マスク付き書き込み: *addr = (*addr & ~mask) | (value & mask) を boot0 が行う (8 バイトを 1 回で送る)。 */
int mb86_write_masked32(struct mb86_bridge *b, u32 address, u32 value, u32 mask);
/* 窓アドレス (0x80000..0xA0000) を CPU アドレスへ変換する。それ以外はそのまま。 */
u32 mb86_cpu_addr_for_window(u32 address);

/* ---- 機材内プログラム (mb86_program.c): パケット交換型 ---- */
/*
 * 起動直後の確認 (チップ窓、STATE、boot0 の署名、hook の元の値)。
 * チップ窓か署名が違えば -ENODEV、起動直後でなければ -EBUSY。確認に失敗したら何も書かない。
 */
int mb86_check_fresh(struct mb86_bridge *b, const struct mb86_target *target);
/* 原状を保存してから、本体を書いて読み戻し、最後に hook を末尾側から 4 バイト単位で書いて読み戻す。 */
int mb86_prog_install(struct mb86_bridge *b, const struct mb86_target *target);
/* hook を先に元へ戻し、次に本体の領域を元に戻す。 */
int mb86_prog_remove(struct mb86_bridge *b);
void mb86_build_packet(const struct mb86_target *target, u32 seq, u32 op, u32 arg0, u32 arg1, u8 packet[MB86_PACKET_SIZE]);
u32 mb86_packet_word(const u8 packet[MB86_PACKET_SIZE], unsigned int offset);
/*
 * パケットを 1 往復させ、応答 64 バイトを返す。起動方法は記述子の exchange_marker で決まる
 * (0: staging へ語順を逆に書いて IN 読みで起動、非 0: マーカ付き OUT の一括書きで起動)。
 */
int mb86_exchange(struct mb86_bridge *b, const u8 packet[MB86_PACKET_SIZE], u8 reply[MB86_PACKET_SIZE]);
/* PING (操作 1)。応答の状態が 0 で、+12 と +20 が 1 のときだけ成功。 */
int mb86_ping(struct mb86_bridge *b);
/* PEEK (操作 2)。cpu_address は窓アドレスではなく CPU アドレスで渡す。 */
int mb86_peek(struct mb86_bridge *b, u32 cpu_address, u32 *value);
/*
 * PUMP (操作 4)。リングの読み出し位置 (CPU アドレス) から 512 バイト単位を units 個、bulk IN の FIFO へ送らせる。
 * 呼び出し側は、先に bulk IN の受信を始めておくこと (送らせてから読む順序では機器側の FIFO が満ちて止まる)。
 * 状態 1 (待ちの上限) は -ETIMEDOUT、送出数が units と違う場合は -EIO。
 * *sent には送出数、*next_pos には次の読み出し位置 (CPU アドレス) を返す。
 */
int mb86_pump(struct mb86_bridge *b, u32 units, u32 wait_limit, u32 ring_pos_cpu, u32 *sent, u32 *next_pos);

/* ---- I2C コントローラ (mb86_i2c.c): SoC の 0xFD8FE0 台の直接駆動 ---- */
/* I2C (7 ビットアドレス)。-ETIMEDOUT (時間切れ) / -ENXIO (ACK なし) / -EIO。 */
int mb86_i2c_transfer(struct mb86_bridge *b, u8 address, const u8 *wbuf, unsigned int wlen, u8 *rbuf, unsigned int rlen);

#ifdef __cplusplus
}
#endif

#endif /* MB86_CORE_H */
