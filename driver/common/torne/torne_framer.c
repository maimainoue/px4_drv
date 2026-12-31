// SPDX-License-Identifier: GPL-2.0-only
/*
 * torne_framer.c - 192-byte units of the Fujitsu MB86 series to TS packets
 *
 * Port of a part of coax's mb86h47 package (Till0196, Apache-2.0 OR GPL-2.0-or-later).
 *
 * Every MB86 device (GV-MVP/FZ, PIX-DT295, GV-MVP/XZ and the CECH-ZD1 J) sends the same units, so all of
 * them share this code.
 */
#include "torne_core.h"

/* ---- framer: 192-byte units (4-byte arrival timestamp + TS packet) to TS packets ---- */

#define TIMESTAMP_SIZE (TORNE_SOURCE_PACKET_SIZE - TORNE_TS_PACKET_SIZE)
#define SYNC_BYTE 0x47

void torne_framer_reset(struct torne_framer *f)
{
	f->len = 0;
}

/* the next offset from which a unit starts: a sync byte where the TS packet begins and, when the data
 * reaches that far, another one a unit later; a lone 0x47 in the payload is too common to trust */
static size_t resync(const u8 *data, size_t len, size_t from)
{
	size_t offset, next, last;

	for (offset = from; offset + TORNE_SOURCE_PACKET_SIZE <= len; offset++) {
		if (data[offset + TIMESTAMP_SIZE] != SYNC_BYTE)
			continue;
		next = offset + TORNE_SOURCE_PACKET_SIZE + TIMESTAMP_SIZE;
		if (next >= len || data[next] == SYNC_BYTE)
			return offset;
	}
	last = len + 1 > TORNE_SOURCE_PACKET_SIZE ? len - TORNE_SOURCE_PACKET_SIZE + 1 : 0;
	return from > last ? from : last;
}

/* takes whole units off data, appends their TS packets to out and returns the offset of the first byte
 * not used (less than a unit remains from there) */
size_t torne_ts_extract(const u8 *data, size_t len, u8 *out, size_t *written)
{
	size_t offset = 0, w = 0;

	while (offset + TORNE_SOURCE_PACKET_SIZE <= len) {
		const u8 *packet = data + offset + TIMESTAMP_SIZE;

		if (packet[0] != SYNC_BYTE) {
			offset = resync(data, len, offset + 1);
			continue;
		}
		memcpy(out + w, packet, TORNE_TS_PACKET_SIZE);
		w += TORNE_TS_PACKET_SIZE;
		offset += TORNE_SOURCE_PACKET_SIZE;
	}
	*written = w;
	return offset;
}

size_t torne_framer_feed(struct torne_framer *f, const u8 *raw, size_t raw_len, u8 *out)
{
	size_t total = 0;

	while (raw_len) {
		size_t room = TORNE_FRAMER_CAP - f->len;
		size_t take = raw_len < room ? raw_len : room;
		size_t written, used;

		memcpy(f->buf + f->len, raw, take);
		f->len += take;
		raw += take;
		raw_len -= take;
		used = torne_ts_extract(f->buf, f->len, out + total, &written);
		total += written;
		f->len -= used;
		if (f->len)
			memmove(f->buf, f->buf + used, f->len);
	}
	return total;
}