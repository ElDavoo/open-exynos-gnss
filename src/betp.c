/* SPDX-License-Identifier: MIT */
#include "kgnss.h"
#include <string.h>

uint32_t kg_crc32(const uint8_t *p, size_t n)
{
	uint32_t c = 0xffffffff;

	while (n--) {
		c ^= *p++;
		for (int i = 0; i < 8; i++)
			c = c >> 1 ^ (0xedb88320 & -(c & 1));
	}
	return ~c;
}

static void put16(uint8_t *p, unsigned v) { p[0] = v; p[1] = v >> 8; }
static unsigned get16(const uint8_t *p) { return p[0] | p[1] << 8; }

size_t kg_frame(uint8_t *out, size_t cap, uint16_t mid, const void *data, size_t len)
{
	uint32_t c;

	if (len > 0xffff || len + 14 > cap)
		return 0;
	out[0] = 0xa0; out[1] = 0xa3;
	put16(out + 2, len);
	put16(out + 4, 0x8005);
	put16(out + 6, mid);
	memcpy(out + 8, data, len);
	c = kg_crc32(out + 2, len + 6);
	put16(out + 8 + len, c); put16(out + 10 + len, c >> 16);
	out[12 + len] = 0xb0; out[13 + len] = 0xb3;
	return len + 14;
}

void kg_push(struct kg_parser *p, const uint8_t *d, size_t n)
{
	if (n > sizeof(p->buf))
		d += n - sizeof(p->buf), n = sizeof(p->buf);
	if (p->len + n > sizeof(p->buf)) {      /* somebody did not read: drop the oldest */
		size_t drop = p->len + n - sizeof(p->buf);

		p->done = drop < p->done ? p->done - drop : 0;
		memmove(p->buf, p->buf + drop, p->len - drop);
		p->len -= drop;
	}
	memcpy(p->buf + p->len, d, n);
	p->len += n;
}

bool kg_next(struct kg_parser *p, struct kg_msg *m)
{
	static const uint8_t none;
	size_t i = 0;

	if (p->done) {
		memmove(p->buf, p->buf + p->done, p->len - p->done);
		p->len -= p->done;
		p->done = 0;
	}
	for (; i + 8 <= p->len; i++) {
		size_t n, tail;

		if (p->buf[i] != 0xa0 || p->buf[i + 1] != 0xa3)
			continue;
		n = get16(p->buf + i + 2);
		tail = (get16(p->buf + i + 4) >> 15) * 4;
		if (n > 8192)
			continue;
		if (i + 10 + n + tail > p->len)
			break;
		if (p->buf[i + 8 + n + tail] != 0xb0 || p->buf[i + 9 + n + tail] != 0xb3)
			continue;
		memmove(p->buf, p->buf + i, p->len - i);
		p->len -= i;
		m->proto = get16(p->buf + 4) & 0x7fff;
		m->mid = get16(p->buf + 6);
		m->len = n;
		m->data = n ? p->buf + 8 : &none;
		p->done = n + 10 + tail;
		return true;
	}
	memmove(p->buf, p->buf + i, p->len - i);
	p->len -= i;
	return false;
}
