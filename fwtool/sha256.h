// sha256.h

#pragma once

#include <stdint.h>
#include <stddef.h>

struct sha256_ctx {
	uint32_t h[8];
	uint8_t buf[64];
	uint64_t len;
	size_t fill;
};

void sha256_init(struct sha256_ctx *ctx);
void sha256_update(struct sha256_ctx *ctx, const void *data, size_t size);
void sha256_final(struct sha256_ctx *ctx, uint8_t digest[32]);
void sha256_calc(const void *data, size_t size, uint8_t digest[32]);
void sha256_hex(const void *data, size_t size, char hex[65]);
