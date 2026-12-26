/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * em2874_internal.h - em2874.c と em2874_card.c が共有する内部関数。公開しない。
 */
#ifndef EM2874_INTERNAL_H
#define EM2874_INTERNAL_H

#include "em2874.h"

#define EM2874_LOG(dev, level, ...)                                                    \
	do {                                                                           \
		if ((dev)->ops && (dev)->ops->log)                                     \
			(dev)->ops->log((dev)->priv, (level), __VA_ARGS__);            \
	} while (0)

void em2874_discard_state(struct em2874 *dev);
bool em2874_ops_valid(const struct em2874 *dev);
/* 呼び出し側が期限を渡していればそれを、なければ now + default_ms を、操作全体の期限とする。 */
int em2874_op_deadline(struct em2874 *dev, u32 default_ms, u64 *deadline);
int em2874_transfer(struct em2874 *dev, u64 deadline, u8 request_type, u8 request, u16 value,
		    u16 index, void *buf, u16 len);
int em2874_reg_read_dl(struct em2874 *dev, u64 deadline, u16 reg, u8 *value);
/* GPIO (0x80) も書ける。公開の em2874_reg_write は 0x80 を断る。 */
int em2874_reg_write_dl(struct em2874 *dev, u64 deadline, u16 reg, u8 value);

#endif
