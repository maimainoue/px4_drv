// md5.h

#pragma once

#include <stdint.h>
#include <stddef.h>

struct md5_ctx {
	uint32_t a, b, c, d;
	uint8_t buf[64];
	uint64_t len;
	size_t fill;
};

void md5_init(struct md5_ctx *ctx);
void md5_update(struct md5_ctx *ctx, const void *data, size_t size);
void md5_final(struct md5_ctx *ctx, uint8_t digest[16]);
void md5_calc(const void *data, size_t size, uint8_t digest[16]);
