/* SPDX-License-Identifier: MIT */
/* Written from the interface document "Galileo OSNMA SIS ICD 1.1"; the numbers in brackets are its sections. The keys of the chain only with SHA-256 and HMAC: SHA3 and AES are in the document but not in use. */
#include "osnma.h"
#include "uECC.h"
#include "p521.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { SATS = 36, PAGES = 15, KEEP = 16, CED = 549, TIMES = 141 };
struct half {                           /* what one satellite sent in a half minute */
	int64_t when;
	uint16_t have;                  /* pages with the field of OSNMA */
	uint8_t head, root[PAGES], mack[60];
	uint16_t words;                 /* words 1-6 and 10 */
	uint8_t word[11][16];
};
struct chain {
	bool on;
	uint8_t key[32], alpha[6], root[32];
	int64_t when;                   /* half minute of key */
	int size, tag, table;
	int64_t kept[KEEP];
	uint8_t keep[KEEP][32];
};
struct kg_osnma {
	void (*event)(void *, const struct kg_osnma_event *);
	void *arg;
	struct half h[SATS][KEEP];
	struct chain c[4];
	uint16_t blocks[16];
	uint8_t dsm[16][16 * 13];
	uint16_t parts[16][16];         /* which of the 13 bytes of a block are there: each comes on a page of its own */
	uint8_t seen[32];               /* the last signed message that was right */
	bool key_on[16], tree_on;
	int curve[16];                  /* 256 or 521 */
	uint8_t key[16][64], tree[32];
	struct kg_p521 long_key[16];
	int status;
	struct kg_osnma_count n;
};
/* SHA-256 (FIPS 180-4) */
static const uint32_t K[64] = {
	0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
	0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
	0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
	0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2 };
#define R(x, n) ((x) >> (n) | (x) << (32 - (n)))
static void block(uint32_t h[8], const uint8_t *p)
{
	uint32_t w[64], s[8];

	for (int i = 0; i < 16; i++)
		w[i] = (uint32_t)p[4 * i] << 24 | p[4 * i + 1] << 16 | p[4 * i + 2] << 8 | p[4 * i + 3];
	for (int i = 16; i < 64; i++)
		w[i] = w[i - 16] + (R(w[i - 15], 7) ^ R(w[i - 15], 18) ^ w[i - 15] >> 3) + w[i - 7] + (R(w[i - 2], 17) ^ R(w[i - 2], 19) ^ w[i - 2] >> 10);
	memcpy(s, h, sizeof(s));
	for (int i = 0; i < 64; i++) {
		uint32_t a = s[7] + (R(s[4], 6) ^ R(s[4], 11) ^ R(s[4], 25)) + ((s[4] & s[5]) ^ (~s[4] & s[6])) + K[i] + w[i];
		uint32_t b = (R(s[0], 2) ^ R(s[0], 13) ^ R(s[0], 22)) + ((s[0] & s[1]) ^ (s[0] & s[2]) ^ (s[1] & s[2]));

		memmove(s + 1, s, 28);
		s[4] += a;
		s[0] = a + b;
	}
	for (int i = 0; i < 8; i++)
		h[i] += s[i];
}
void kg_sha256(const uint8_t *d, size_t n, uint8_t out[32])
{
	uint32_t h[8] = { 0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19 };
	uint8_t e[128] = { 0 };
	size_t k = n % 64, m = k < 56 ? 64 : 128;

	for (size_t i = 0; i + 64 <= n; i += 64)
		block(h, d + i);
	if (k)
		memcpy(e, d + n - k, k);
	e[k] = 0x80;
	for (int i = 0; i < 8; i++)
		e[m - 1 - i] = (uint64_t)n * 8 >> 8 * i;
	for (size_t i = 0; i < m; i += 64)
		block(h, e + i);
	for (int i = 0; i < 32; i++)
		out[i] = h[i / 4] >> (24 - 8 * (i % 4));
}
static void hmac(const uint8_t *key, int size, const uint8_t *m, size_t n, uint8_t out[32])     /* size <= 32, n <= 128 */
{
	uint8_t a[64 + 128], b[64 + 32];

	memset(a, 0x36, 64);
	memset(b, 0x5c, 64);
	for (int i = 0; i < size; i++) {
		a[i] ^= key[i];
		b[i] ^= key[i];
	}
	memcpy(a + 64, m, n);
	kg_sha256(a, 64 + n, b + 64);
	kg_sha256(b, sizeof(b), out);
}
static uint64_t bits(const uint8_t *d, int at, int n)
{
	uint64_t r = 0;

	for (int i = 0; i < n; i++, at++)
		r = r << 1 | (d[at >> 3] >> (7 - (at & 7)) & 1);
	return r;
}
static int put(uint8_t *d, int at, int n, uint64_t v)
{
	for (int i = n - 1; i >= 0; i--, at++) {
		if (v >> i & 1)
			d[at >> 3] |= 0x80 >> (at & 7);
		else
			d[at >> 3] &= ~(0x80 >> (at & 7));
	}
	return at;
}
static int copy(uint8_t *d, int at, const uint8_t *s, int from, int n)
{
	for (int i = 0; i < n; i++)
		at = put(d, at, 1, bits(s, from + i, 1));
	return at;
}
static int stamp(uint8_t *d, int at, int64_t when)      /* week and second of a half minute */
{
	at = put(d, at, 12, when / 20160 & 0xfff);
	return put(d, at, 20, when % 20160 * 30);
}
struct kg_osnma *kg_osnma_new(void (*event)(void *, const struct kg_osnma_event *), void *arg)
{
	struct kg_osnma *o = calloc(1, sizeof(*o));

	if (!o)
		return NULL;
	o->event = event;
	o->arg = arg;
	for (int i = 0; i < SATS; i++)
		for (int j = 0; j < KEEP; j++)
			o->h[i][j].when = -1;
	return o;
}
void kg_osnma_free(struct kg_osnma *o) { free(o); }
int kg_osnma_status(const struct kg_osnma *o) { return o->status; }
const struct kg_osnma_count *kg_osnma_counts(const struct kg_osnma *o) { return &o->n; }
void kg_osnma_tree(struct kg_osnma *o, const uint8_t root[32]) { memcpy(o->tree, root, 32); o->tree_on = true; }
bool kg_osnma_key(struct kg_osnma *o, int id, const uint8_t *point, int len)
{
	uint8_t p[64];

	if (id < 1 || id > 15 || (point[0] & 0xfe) != 2 || (len != 33 && len != 67))
		return false;
	if (len == 67) {
		if (!kg_p521_key(point, &o->long_key[id]))
			return false;
		o->curve[id] = 521;
		return o->key_on[id] = true;
	}
	uECC_decompress(point, p, uECC_secp256r1());
	if (!uECC_valid_public_key(p, uECC_secp256r1()))
		return false;
	memcpy(o->key[id], p, 64);
	o->curve[id] = 256;
	return o->key_on[id] = true;
}
/* [6.4] the key of the half minute before */
static void before(const struct chain *c, uint8_t *key, int64_t when)
{
	uint8_t m[42], h[32];

	memcpy(m, key, c->size);
	stamp(m + c->size, 0, when - 1);
	memcpy(m + c->size + 4, c->alpha, 6);
	kg_sha256(m, c->size + 10, h);
	memcpy(key, h, c->size);
}
static const uint8_t *kept(const struct chain *c, int64_t when) { return when >= 0 && c->kept[when % KEEP] == when ? c->keep[when % KEEP] : NULL; }
static bool new_key(struct kg_osnma *o, struct chain *c, const uint8_t *key, int64_t when)
{
	uint8_t k[32];

	if (!c->on || when <= c->when)
		return false;
	if (when - c->when > 366 * 2880)
		return false;
	memcpy(k, key, c->size);
	for (int64_t t = when; t > c->when; t--)
		before(c, k, t);
	if (memcmp(k, c->key, c->size)) {
		o->n.bad_keys++;
		return false;
	}
	/* those between, too: a tag may wait for one that did not arrive */
	memcpy(k, key, c->size);
	for (int64_t t = when; t > c->when && t > when - KEEP; t--) {
		memcpy(c->keep[t % KEEP], k, c->size);
		c->kept[t % KEEP] = t;
		before(c, k, t);
	}
	memcpy(c->key, key, c->size);
	c->when = when;
	o->n.keys++;
	return true;
}
/* [3.2.3] the root of a chain of keys with its parameters, signed */
static void dsm_root(struct kg_osnma *o, const uint8_t *d, int len, uint8_t head)
{
	static const int sizes[9] = { 96, 104, 112, 120, 128, 160, 192, 224, 256 }, tags[10] = { 0, 0, 0, 0, 0, 20, 24, 28, 32, 40 };
	uint8_t m[45 + 132], h[32];
	int id = d[0] & 15, ks = d[2] >> 4, ts = d[2] & 15, size, n, sig = o->curve[id] == 521 ? 132 : 64;
	struct chain *c, new = { .on = true };

	if (ks > 8 || ts > 9 || !tags[ts] || (d[1] >> 2 & 3) || (d[1] & 3) || !o->key_on[id])
		return;
	size = sizes[ks] / 8;
	n = 13 + size;
	if (len < n + sig || len > n + sig + 12)
		return;
	memcpy(m, d, n);
	m[0] = head;
	memcpy(m + n, d + n, sig);
	kg_sha256(m, n + sig, h);
	if (memcmp(h, d + n + sig, len - n - sig)) {      /* the rest of the last block */
		o->n.bad_roots++;
		return;
	}
	kg_sha256(m, n, h);
	if (memcmp(h, o->seen, 32)) {
		if (sig == 132 ? !kg_p521_check(&o->long_key[id], m, n, d + n) : !uECC_verify(o->key[id], h, 32, d + n, uECC_secp256r1())) {
			o->n.bad_roots++;
			return;
		}
		memcpy(o->seen, h, 32);
	}
	o->n.roots++;
	o->status = head >> 6;
	if ((head >> 1 & 7) == 5)                       /* older public keys are revoked */
		for (int i = 0; i < id; i++)
			o->key_on[i] = false;
	c = &o->c[d[1] >> 6];
	if ((head >> 1 & 7) == 3)                       /* another chain is revoked, this one is in force */
		for (int i = 0; i < 4; i++)
			if (&o->c[i] != c)
				o->c[i].on = false;
	if (c->on && !memcmp(c->root, d + 13, size) && !memcmp(c->alpha, d + 7, 6))
		return;
	new.when = (int64_t)bits(d, 36, 12) * 20160 + d[6] * 120 - 1;
	if (c->on && c->size == size && c->tag == tags[ts] && c->table == d[3] && !memcmp(c->alpha, d + 7, 6) && c->when > new.when && c->when - new.when < 366 * 2880) {
		uint8_t k[32];                  /* only a later root of the same chain? Then our keys lead back to it */

		memcpy(k, c->key, size);
		for (int64_t t = c->when; t > new.when; t--)
			before(c, k, t);
		if (!memcmp(k, d + 13, size)) {
			memcpy(c->root, k, size);
			return;
		}
	}
	new.size = size;
	new.tag = tags[ts];
	new.table = d[3];
	memcpy(new.alpha, d + 7, 6);
	memcpy(new.key, d + 13, size);
	memcpy(new.root, d + 13, size);
	for (int i = 0; i < KEEP; i++)
		new.kept[i] = -1;
	*c = new;
}
/* [3.2.2] a new public key, or the message that the service must not be used, proven with the tree */
static void dsm_public(struct kg_osnma *o, const uint8_t *d, int len)
{
	uint8_t m[65], h[32], leaf = 0;
	int id = d[0] & 15, type = d[129] >> 4, n = type == 1 ? 34 : type == 3 ? 68 : type == 4 ? len - 129 : 0;

	if (!o->tree_on || !n || len < 129 + n)
		return;
	kg_sha256(d + 129, n, h);
	leaf = id;
	for (int i = 0; i < 4; i++, leaf >>= 1) {
		memcpy(m + (leaf & 1 ? 32 : 0), h, 32);
		memcpy(m + (leaf & 1 ? 0 : 32), d + 1 + 32 * i, 32);
		kg_sha256(m, 64, h);
	}
	if (memcmp(h, o->tree, 32))
		return;
	if (type == 4)
		o->status = 3;
	else if (!o->key_on[d[129] & 15] && kg_osnma_key(o, d[129] & 15, d + 130, n - 1))
		o->n.publics++;
}
/* [3.2] Pages 2 to 14 carry a block of a longer message, one byte each, page 1 says which. They may come from several satellites. page: the one that has just come */
static void hkroot(struct kg_osnma *o, const struct half *h, int head, int page)
{
	int id = h->root[1] >> 4, k = h->root[1] & 15, n;
	uint8_t *b = o->dsm[id] + 13 * k;
	bool more = page == PAGES - 1;

	if (!(h->have & 2))
		return;
	for (int i = 0; i < 13; i++) {
		if (!(h->have >> (i + 2) & 1))
			continue;
		if (o->parts[id][k] >> i & 1 && b[i] != h->root[i + 2]) {       /* another message with the same number */
			memset(o->parts[id], 0, sizeof(o->parts[id]));
			o->blocks[id] = 0;
		}
		b[i] = h->root[i + 2];
		o->parts[id][k] |= 1 << i;
	}
	if (o->parts[id][k] != 0x1fff || head < 0)
		return;
	more |= !(o->blocks[id] >> k & 1);
	o->blocks[id] |= 1 << k;
	if (!more)
		return;
	if (!(o->blocks[id] & 1))
		return;
	n = o->dsm[id][0] >> 4;
	n = id < 12 ? (n >= 1 && n <= 8 ? n + 6 : 0) : n >= 7 && n <= 10 ? n + 6 : 0;
	if (!n || (o->blocks[id] & ((1 << n) - 1)) != (1 << n) - 1)
		return;
	if (id < 12)
		dsm_root(o, o->dsm[id], 13 * n, head);
	else
		dsm_public(o, o->dsm[id], 13 * n);
}
/* [annex C] what each tag of a message is for. 1: orbit of itself, 2: of another one, 3: times, 4: late key, itself, 5: late key, another one, 6: free, protected by MACSEQ */
static int slot(int table, int odd, int i)
{
	static const struct { uint8_t id; const char *s[2]; } t[] = {
		{ 27, { "122242", "122342" } }, { 28, { "1222122422", "1221223422" } }, { 31, { "12242", "12243" } }, { 33, { "123242", "122425" } },
		{ 34, { "163642", "162425" } }, { 35, { "163646", "166466" } }, { 36, { "16364", "16245" } }, { 37, { "12324", "12245" } },
		{ 38, { "16364", "16646" } }, { 39, { "1636", "1624" } }, { 40, { "1234", "1225" } }, { 41, { "1636", "1664" } } };

	for (size_t k = 0; k < sizeof(t) / sizeof(*t); k++)
		if (t[k].id == table)
			return i < (int)strlen(t[k].s[odd]) ? t[k].s[odd][i] - '0' : 0;
	return 0;
}
static const struct half *find(const struct kg_osnma *o, int prn, int64_t when)
{
	const struct half *h;

	if (prn < 1 || prn > SATS || when < 0)
		return NULL;
	h = &o->h[prn - 1][when % KEEP];
	return h->when == when ? h : NULL;
}
/* The signed bits of a satellite as they were in the half minute 'when', or in one of the cop - 1 before it: they did not change since then. 1: whole, 2: put together, 0: not all there */
static int data(const struct kg_osnma *o, int prn, int64_t when, int cop, bool times, uint8_t out[69])
{
	static const struct { uint8_t word, from, n; } ced[5] = { { 1, 6, 120 }, { 2, 6, 120 }, { 3, 6, 122 }, { 4, 6, 120 }, { 5, 6, 67 } }, tim[2] = { { 6, 6, 99 }, { 10, 86, 42 } };
	int at = 0, issue = -1, r = 1;

	memset(out, 0, 69);
	for (int i = 0; i < (times ? 2 : 5); i++) {
		int w = times ? tim[i].word : ced[i].word, k;
		const struct half *h = NULL;

		for (k = 0; k < cop && k < KEEP - 1; k++) {
			h = find(o, prn, when - k);
			if (h && h->words >> w & 1)
				break;
			h = NULL;
		}
		if (!h)
			return 0;
		if (k)
			r = 2;
		if (w <= 4) {
			int q = bits(h->word[w], 6, 10);

			if (issue >= 0 && q != issue)
				return 0;
			issue = q;
		}
		at = copy(out, at, h->word[w], times ? tim[i].from : ced[i].from, times ? tim[i].n : ced[i].n);
	}
	return r;
}
/* are these bits of the tags there? */
static bool got(const struct half *h, int from, int n)
{
	for (int p = from / 32; p <= (from + n - 1) / 32; p++)
		if (!(h->have >> p & 1))
			return false;
	return true;
}
/* the first byte of the half minute, the same from all satellites: from this one if possible. -1: nobody has it */
static int head(const struct kg_osnma *o, const struct half *h, int64_t when)
{
	if (h->have & 1)
		return h->head;
	for (int s = 1; s <= SATS; s++) {
		const struct half *g = find(o, s, when);

		if (g && g->have & 1)
			return g->head;
	}
	return -1;
}
/* [6.7] the tags that satellite a sent in the half minute 'when', of those kinds that this key is for */
static void check(struct kg_osnma *o, int a, int64_t when, bool late)
{
	const struct half *h = find(o, a, when);
	const struct chain *c;
	const uint8_t *key;
	uint8_t m[96], out[32];
	int nt, at, hd;
	bool order = true;

	if (!h || (hd = head(o, h, when)) < 0 || o->status == 3 || hd >> 6 == 3)        /* 3: not to be used */
		return;
	c = &o->c[hd >> 4 & 3];
	if (!c->on || !(key = kept(c, when + (late ? 11 : 1))))
		return;
	nt = (480 - 8 * c->size) / (c->tag + 16);
	{                                       /* [6.6] the kinds of the free tags; its key is the next one */
		const uint8_t *next = kept(c, when + 1);

		if (!next)
			return;
		at = stamp(m, put(m, 0, 8, a), when);
		for (int i = 1; i < nt; i++)
			if (slot(c->table, when & 1, i) == 6) {
				order &= got(h, i * (c->tag + 16) + c->tag, 16);
				at = copy(m, at, h->mack, i * (c->tag + 16) + c->tag, 16);
			}
		order &= got(h, c->tag, 12);
		if (order) {
			hmac(next, c->size, m, at / 8, out);
			order = bits(out, 0, 12) == bits(h->mack, c->tag, 12);
			if (!order && !late)
				o->n.macseq_bad++;
		}
	}
	for (int i = 0; i < nt; i++) {
		int t = i * (c->tag + 16), info = bits(h->mack, t + c->tag, 16), d = i ? info >> 8 : a, kind = i ? info >> 4 & 15 : 0, cop = info & 15, s = slot(c->table, when & 1, i), n, full = 1;
		uint8_t bytes[69] = { 0 };

		if (!s || (s == 6 && !order) || !got(h, t, c->tag + 16))
			continue;
		if (s != 6 && ((s == 1 || s == 2 ? 0 : s == 3 ? 4 : 12) != kind || ((s == 1 || s == 3 || s == 4) && d != a && !(s == 3 && d == 255))))
			continue;
		if ((kind != 0 && kind != 4 && kind != 12) || (kind == 12) != late)
			continue;
		if (kind == 4 && d == 255)
			d = a;
		if (d < 1 || d > SATS)
			continue;
		n = kind == 4 ? TIMES : CED;
		if (cop && !(full = data(o, d, when - 1, cop, kind == 4, bytes)))
			continue;
		at = i ? put(m, 0, 8, info >> 8) : 0;
		at = stamp(m, put(m, at, 8, a), when);
		at = put(m, at, 8, i + 1);
		at = put(m, at, 2, hd >> 6);
		at = copy(m, at, bytes, 0, n);
		while (at & 7)
			at = put(m, at, 1, 0);
		hmac(key, c->size, m, at / 8, out);
		{
			bool good = bits(out, 0, c->tag) == bits(h->mack, t, c->tag);
			struct kg_osnma_event e = { d, kind, good, full == 1, when, c->tag, bytes };

			if (!cop) {
				o->n.dummies += good;
				continue;
			}
			if (good)
				o->n.tags++;
			else
				o->n.bad_tags++;
			if (o->event)
				o->event(o->arg, &e);
		}
	}
}
/* the key at the end of the half minute, the same from all satellites: from this one, or from several if none has all its pages */
static bool last_key(const struct kg_osnma *o, const struct chain *c, const struct half *h, int64_t when, uint8_t key[32])
{
	int from = (480 - 8 * c->size) / (c->tag + 16) * (c->tag + 16), n = 8 * c->size;
	uint8_t all[60];

	memcpy(all, h->mack, sizeof(all));
	for (int p = from / 32; p <= (from + n - 1) / 32; p++) {
		bool there = h->have >> p & 1;

		for (int s = 1; s <= SATS && !there; s++) {
			const struct half *g = find(o, s, when);

			if (g && g->have >> p & 1) {
				memcpy(all + 4 * p, g->mack + 4 * p, 4);
				there = true;
			}
		}
		if (!there)
			return false;
	}
	memset(key, 0, 32);
	copy(key, 0, all, from, n);
	return true;
}
/* a page has come: does something become whole? */
static void look(struct kg_osnma *o, int a, int64_t when, int page)
{
	const struct half *h = find(o, a, when);
	struct chain *c;
	uint8_t key[32];
	int hd = head(o, h, when);

	hkroot(o, h, hd, page);
	if (hd < 0)
		return;
	c = &o->c[hd >> 4 & 3];
	if (c->on && page >= (480 - 8 * c->size) / (c->tag + 16) * (c->tag + 16) / 32 && !kept(c, when) && last_key(o, c, h, when, key) && new_key(o, c, key, when))
		for (int s = 1; s <= SATS; s++) {
			check(o, s, when - 1, false);
			check(o, s, when - 11, true);
		}
}
static uint32_t crc24q(const uint8_t *d, int n)
{
	uint32_t c = 0;

	for (int i = 0; i < n; i++) {
		c ^= (uint32_t)bits(d, i, 1) << 23;
		c = c & 0x800000 ? (c << 1 ^ 0x1864cfb) & 0xffffff : c << 1;
	}
	return c;
}
void kg_osnma_page(struct kg_osnma *o, int prn, int week, int tow, const uint8_t page[29])
{
	int64_t when = (int64_t)week * 20160 + tow / 30;
	int i = tow % 30 / 2, type = bits(page, 2, 6);
	struct half *h;

	if (prn < 1 || prn > SATS || bits(page, 0, 2) || bits(page, 114, 2) != 2)       /* even, odd; alert pages have neither words nor this field */
		return;
	if (crc24q(page, 196) != bits(page, 196, 24)) {
		o->n.bad_pages++;
		return;
	}
	o->n.pages++;
	h = &o->h[prn - 1][when % KEEP];
	if (h->when != when) {
		memset(h, 0, sizeof(*h));
		h->when = when;
	}
	if ((type >= 1 && type <= 6) || type == 10) {
		memset(h->word[type], 0, 16);
		copy(h->word[type], copy(h->word[type], 0, page, 2, 112), page, 116, 16);
		h->words |= 1 << type;
	}
	if (h->have >> i & 1 || !bits(page, 132, 40))
		return;
	h->root[i] = bits(page, 132, 8);
	if (!i)
		h->head = h->root[0];
	put(h->mack, 32 * i, 32, bits(page, 140, 32));
	h->have |= 1 << i;
	look(o, prn, when, i);
}

/* "KGO1", for each chain: on, size, tag, table, half minute, alpha, key, root; SHA-256 against damage */
enum { ONE = 4 + 8 + 6 + 64, SAVED = 4 + 4 * ONE + 32 };
size_t kg_osnma_save(const struct kg_osnma *o, uint8_t *b, size_t cap)
{
	bool any = false;

	if (cap < SAVED)
		return 0;
	memcpy(b, "KGO1", 4);
	for (int i = 0; i < 4; i++) {
		const struct chain *c = &o->c[i];
		uint8_t *q = b + 4 + i * ONE;

		any |= c->on;
		q[0] = c->on; q[1] = c->size; q[2] = c->tag; q[3] = c->table;
		for (int k = 0; k < 8; k++)
			q[4 + k] = (uint64_t)c->when >> 8 * k;
		memcpy(q + 12, c->alpha, 6);
		memcpy(q + 18, c->key, 32);
		memcpy(q + 50, c->root, 32);
	}
	kg_sha256(b, SAVED - 32, b + SAVED - 32);
	return any ? SAVED : 0;
}
bool kg_osnma_load(struct kg_osnma *o, const uint8_t *b, size_t n)
{
	uint8_t h[32];

	if (n != SAVED || memcmp(b, "KGO1", 4))
		return false;
	kg_sha256(b, SAVED - 32, h);
	if (memcmp(h, b + SAVED - 32, 32))
		return false;
	for (int i = 0; i < 4; i++) {
		struct chain c = { 0 };
		const uint8_t *q = b + 4 + i * ONE;

		c.on = q[0] == 1; c.size = q[1]; c.tag = q[2]; c.table = q[3];
		for (int k = 0; k < 8; k++)
			c.when |= (int64_t)((uint64_t)q[4 + k] << 8 * k);
		if (!c.on || c.size < 12 || c.size > 32 || c.tag < 20 || c.tag > 40 || c.when < 0)
			continue;
		memcpy(c.alpha, q + 12, 6);
		memcpy(c.key, q + 18, 32);
		memcpy(c.root, q + 50, 32);
		for (int k = 0; k < KEEP; k++)
			c.kept[k] = -1;
		o->c[i] = c;
	}
	return true;
}
int kg_osnma_text(const struct kg_osnma *o, char *b, size_t n)
{
	int at = 0;

	b[0] = 0;
	for (int i = 0; i < 16 && at < (int)n - 60; i++)
		if (o->blocks[i])
			at += snprintf(b + at, n - at, " %s %d: pieces %#x of %d, key %d", i < 12 ? "root" : "public", i, o->blocks[i], o->blocks[i] & 1 ? (o->dsm[i][0] >> 4) + 6 : 0,
				       o->blocks[i] & 1 ? o->dsm[i][0] & 15 : -1);
	for (int i = 0; i < 4 && at < (int)n - 60; i++)
		if (o->c[i].on)
			at += snprintf(b + at, n - at, " chain %d, key of %lld", i, (long long)o->c[i].when * 30);
	return at;
}
void kg_osnma_forge(uint8_t page[29])
{
	int type = bits(page, 2, 6);
	uint32_t c;

	if (type < 1 || type > 4)
		return;
	page[8] ^= 4;
	c = crc24q(page, 196);
	for (int i = 0; i < 24; i++) {
		page[(196 + i) >> 3] &= ~(0x80 >> ((196 + i) & 7));
		if (c >> (23 - i) & 1)
			page[(196 + i) >> 3] |= 0x80 >> ((196 + i) & 7);
	}
}
