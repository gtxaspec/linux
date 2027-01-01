/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The check that stands between a JZLZMA stream and an engine that writes as
 * much as the stream says. Plain C on its own, so that it can be fuzzed on a
 * host: the includer provides u8, u32, u64, bool, bitrev8(), bitrev32() and
 * get_unaligned_le32(), and may define ing_lzma_relax() to let others run.
 *
 * Fields are stored from bit 0 up and most numbers highest bit first. A token
 * is a literal (0, 8 bits) or a match: 10 length distance; 110 0 for one byte
 * from the last distance; 110 1 length for more of it; 1110, 11110 and 11111
 * with a length for the three distances before that one.
 */
#ifndef __INGENIC_JZLZMA_STREAM_H
#define __INGENIC_JZLZMA_STREAM_H

#ifndef ing_lzma_relax
#define ing_lzma_relax() do { } while (0)
#endif

/* at least 25 bits from bit @pos on; zeros past the end */
static inline u32 ing_lzma_peek(const u8 *src, size_t len, size_t pos)
{
	size_t at = pos >> 3;
	u32 v = 0;
	unsigned int i;

	if (at + 4 <= len)
		v = get_unaligned_le32(src + at);
	else
		for (i = 0; at + i < len; i++)
			v |= (u32)src[at + i] << (8 * i);

	return v >> (pos & 7);
}

/* the length field at the bottom of @v, and how many bits it takes */
static inline u32 ing_lzma_len(u32 v, unsigned int *bits)
{
	if (!(v & 1)) {
		*bits = 4;
		return (bitrev8(v >> 1 & 7) >> 5) + 2;
	}
	if (!(v & 2)) {
		*bits = 5;
		return (bitrev8(v >> 2 & 7) >> 5) + 10;
	}
	*bits = 10;

	return bitrev8(v >> 2 & 0xff) + 18;
}

/*
 * The distance less one, by LZMA's slot and extra bits, is it below @limit?
 * Mostly the slot alone says so. Moves @pos past the field.
 */
static inline bool ing_lzma_dist_ok(const u8 *src, size_t len, size_t *pos,
				    u32 limit)
{
	u32 slot = bitrev8(ing_lzma_peek(src, len, *pos) & 0x3f) >> 2;
	unsigned int direct;
	u32 dist, high;
	size_t at;

	*pos += 6;
	if (slot < 4)
		return slot < limit;
	direct = (slot >> 1) - 1;
	at = *pos;
	*pos += direct;
	/* the highest distance of the slot; wraps to all ones for the last */
	dist = ((3 + (slot & 1)) << direct) - 1;
	if (dist < limit)
		return true;

	dist = (2 | (slot & 1)) << direct;
	if (slot < 14) {
		dist += ing_lzma_peek(src, len, at) & ((1U << direct) - 1);
	} else {
		/* up to 26 bits, reversed, then 4 as they are */
		direct -= 4;
		high = ing_lzma_peek(src, len, at) & 0xffff;
		high |= ing_lzma_peek(src, len, at + 16) << 16;
		high &= (1U << direct) - 1;
		dist += bitrev32(high) >> (32 - direct) << 4;
		dist += ing_lzma_peek(src, len, at + direct) & 0xf;
	}

	return dist < limit;
}

/*
 * Follow the stream as the engine will, copying nothing: it has to get to
 * exactly @size bytes, and no match may start before the first of them or
 * further back than @window (0: no limit). What comes after that the engine
 * does not read.
 *
 * Only a new distance needs looking at: the repeats are of distances that
 * passed when there was less output, or of the initial zero.
 */
static bool ing_lzma_stream_ok(const u8 *src, size_t len, size_t size,
			       u32 window)
{
	size_t pos = 0, out = 0, pause = 0;

	if (!window)
		window = ~0U;

	while (out < size) {
		u32 v = ing_lzma_peek(src, len, pos), n;
		unsigned int skip, bits;

		if (out >= pause) {
			ing_lzma_relax();
			pause = out + 0x10000;
		}

		if (!(v & 1)) {
			/* literals come in runs */
			if (!(v & 0x40200) && size - out >= 3) {
				pos += 27;
				out += 3;
			} else {
				pos += 9;
				out++;
			}
			continue;
		}

		if (!(v & 2)) {
			n = ing_lzma_len(v >> 2, &bits);
			pos += 2 + bits;
			if (!ing_lzma_dist_ok(src, len, &pos,
					      out < window ? out : window))
				return false;
		} else {
			if (!out)
				return false;
			if (!(v & 4)) {
				if (!(v & 8)) {
					pos += 4;
					out++;
					continue;
				}
				skip = 4;
			} else {
				skip = v & 8 ? 5 : 4;
			}
			n = ing_lzma_len(v >> skip, &bits);
			pos += skip + bits;
		}
		if (n > size - out)
			return false;
		out += n;
	}

	/* the last token must not be a truncated one */
	return pos <= (u64)len * 8;
}

#endif
