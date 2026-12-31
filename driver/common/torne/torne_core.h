/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * torne_core.h - types and the TS framer shared by the Fujitsu MB86 devices
 *
 * The control of the devices is in driver/common/mb86. What is left here is OS independent: the fixed-width
 * types that torne_card.h uses, and the framer (torne_framer.c).
 */
#ifndef TORNE_CORE_H
#define TORNE_CORE_H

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
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;
#endif

#define TORNE_TS_PACKET_SIZE 188
#define TORNE_SOURCE_PACKET_SIZE 192 /* 4-byte arrival timestamp + TS packet */

#ifdef __cplusplus
extern "C" {
#endif

/* turns 192-byte units (timestamp + packet) into 188-byte TS packets; a unit may straddle two reads */
#define TORNE_FRAMER_CAP 32768
struct torne_framer {
	u8 buf[TORNE_FRAMER_CAP];
	size_t len;
};
void torne_framer_reset(struct torne_framer *f);
/* appends whole TS packets to out (room for raw_len / 192 * 188 + 188 bytes); returns bytes written */
size_t torne_framer_feed(struct torne_framer *f, const u8 *raw, size_t raw_len, u8 *out);
/* stateless: takes whole units off data, returns the bytes used */
size_t torne_ts_extract(const u8 *data, size_t len, u8 *out, size_t *written);

#ifdef __cplusplus
}
#endif
#endif /* TORNE_CORE_H */
