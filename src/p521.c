/* SPDX-License-Identifier: MIT */
/* ECDSA with the curve P-521 and SHA-512, only the check of a signature: nothing here is secret, so it may take different times. Small rather than fast. */
#include "p521.h"
#include "p521_const.h"
#include <string.h>
enum { L = 17 };
typedef uint32_t num[L];
struct mod { num m, one, r2; uint32_t inv; };
static struct mod P, N;
static num B, X0, Y0;                   /* in Montgomery's form */
static int cmp(const num a, const num b) { for (int i = L - 1; i >= 0; i--) if (a[i] != b[i]) return a[i] > b[i] ? 1 : -1; return 0; }
static uint32_t plus(num r, const num a, const num b) { uint64_t c = 0; for (int i = 0; i < L; i++) { c += (uint64_t)a[i] + b[i]; r[i] = c; c >>= 32; } return c; }
static uint32_t minus(num r, const num a, const num b) { int64_t c = 0; for (int i = 0; i < L; i++) { c += (int64_t)a[i] - b[i]; r[i] = c; c >>= 32; } return c != 0; }
static void add(num r, const num a, const num b, const struct mod *m) { if (plus(r, a, b) || cmp(r, m->m) >= 0) minus(r, r, m->m); }
static void sub(num r, const num a, const num b, const struct mod *m) { if (minus(r, a, b)) plus(r, r, m->m); }
static void mul(num r, const num a, const num b, const struct mod *m)
{
	uint32_t t[L + 2] = { 0 };

	for (int i = 0; i < L; i++) {
		uint64_t c = 0;
		uint32_t q;

		for (int j = 0; j < L; j++) { c += (uint64_t)a[i] * b[j] + t[j]; t[j] = c; c >>= 32; }
		c += t[L]; t[L] = c; t[L + 1] = c >> 32;
		q = t[0] * m->inv;
		c = ((uint64_t)q * m->m[0] + t[0]) >> 32;
		for (int j = 1; j < L; j++) { c += (uint64_t)q * m->m[j] + t[j]; t[j - 1] = c; c >>= 32; }
		c += t[L]; t[L - 1] = c; t[L] = t[L + 1] + (uint32_t)(c >> 32);
	}
	if (t[L] || cmp(t, m->m) >= 0) minus(t, t, m->m);
	memcpy(r, t, sizeof(num));
}
static void setup(struct mod *m)
{
	num x = { 1 };
	uint32_t v = 1;

	for (int i = 0; i < 5; i++) v *= 2 - m->m[0] * v;
	m->inv = -v;
	for (int i = 0; i < 2 * 32 * L; i++) { add(x, x, x, m); if (i == 32 * L - 1) memcpy(m->one, x, sizeof(num)); }
	memcpy(m->r2, x, sizeof(num));
}
static void power(num r, const num a, const num e, const struct mod *m)
{
	num x, b;

	memcpy(b, a, sizeof(num)); memcpy(x, m->one, sizeof(num));
	for (int i = 32 * L - 1; i >= 0; i--) { mul(x, x, x, m); if (e[i / 32] >> (i % 32) & 1) mul(x, x, b, m); }
	memcpy(r, x, sizeof(num));
}
static bool zero(const num a) { uint32_t v = 0; for (int i = 0; i < L; i++) v |= a[i]; return !v; }
struct point { num x, y, z; };          /* x / z^2, y / z^3; z = 0: infinity */
static void twice(struct point *r, const struct point *p)
{
	num d, g, b, a, t, u, x, y, z;

	mul(d, p->z, p->z, &P); mul(g, p->y, p->y, &P); mul(b, p->x, g, &P);
	sub(t, p->x, d, &P); add(u, p->x, d, &P); mul(a, t, u, &P); add(t, a, a, &P); add(a, a, t, &P);
	add(t, b, b, &P); add(t, t, t, &P); add(u, t, t, &P);                  /* 4b, 8b */
	mul(x, a, a, &P); sub(x, x, u, &P);
	add(z, p->y, p->z, &P); mul(z, z, z, &P); sub(z, z, g, &P); sub(z, z, d, &P);
	sub(t, t, x, &P); mul(y, a, t, &P); mul(g, g, g, &P); add(g, g, g, &P); add(g, g, g, &P); add(g, g, g, &P); sub(y, y, g, &P);
	memcpy(r->x, x, sizeof(num)); memcpy(r->y, y, sizeof(num)); memcpy(r->z, z, sizeof(num));
}
static void sum(struct point *r, const struct point *p, const struct point *q)
{
	num a, b, u1, u2, s1, s2, h, i, j, w, v, t;

	if (zero(p->z)) { if (r != q) *r = *q; return; }
	if (zero(q->z)) { if (r != p) *r = *p; return; }
	mul(a, p->z, p->z, &P); mul(b, q->z, q->z, &P); mul(u1, p->x, b, &P); mul(u2, q->x, a, &P);
	mul(s1, p->y, q->z, &P); mul(s1, s1, b, &P); mul(s2, q->y, p->z, &P); mul(s2, s2, a, &P);
	sub(h, u2, u1, &P); sub(w, s2, s1, &P);
	if (zero(h)) { if (zero(w)) { twice(r, p); return; } memset(r, 0, sizeof(*r)); return; }
	mul(t, p->z, q->z, &P); mul(r->z, t, h, &P);
	mul(i, h, h, &P); mul(j, h, i, &P); mul(v, u1, i, &P);
	mul(t, w, w, &P); sub(t, t, j, &P); sub(t, t, v, &P); sub(t, t, v, &P); memcpy(r->x, t, sizeof(num));
	sub(v, v, t, &P); mul(v, w, v, &P); mul(s1, s1, j, &P); sub(r->y, v, s1, &P);
}
static void load(num r, const uint8_t *d) { memset(r, 0, sizeof(num)); for (int i = 0; i < 66; i++) r[i / 4] |= (uint32_t)d[65 - i] << 8 * (i % 4); }
static void begin(void)
{
	static bool done;

	if (done) return;
	for (int i = 0; i < L; i++) P.m[i] = 0xffffffff;
	P.m[16] = 0x1ff; memcpy(N.m, CN, sizeof(num)); setup(&P); setup(&N);
	mul(B, CB, P.r2, &P); mul(X0, GX, P.r2, &P); mul(Y0, GY, P.r2, &P); done = true;
}
bool kg_p521_key(const uint8_t point[67], struct kg_p521 *k)
{
	num x, y, t, e = { 0 }, one = { 1 };

	begin(); load(x, point + 1);
	if ((point[0] & 0xfe) != 2 || cmp(x, P.m) >= 0) return false;
	mul(x, x, P.r2, &P); mul(t, x, x, &P); mul(t, t, x, &P); sub(t, t, x, &P); sub(t, t, x, &P); sub(t, t, x, &P); add(t, t, B, &P);
	e[519 / 32] = 1u << 519 % 32; power(y, t, e, &P); mul(e, y, y, &P);
	if (cmp(e, t)) return false;
	mul(e, y, one, &P);
	if ((e[0] & 1) != (point[0] & 1)) sub(y, P.m, y, &P);
	memcpy(k->x, x, sizeof(num)); memcpy(k->y, y, sizeof(num));
	return true;
}
bool kg_p521_check(const struct kg_p521 *k, const uint8_t *m, size_t n, const uint8_t sig[132])
{
	num r, s, e, u, v, t, one = { 1 }, two = { 2 };
	uint8_t h[66] = { 0 };
	struct point g, q, gq, z = { 0 };

	begin(); load(r, sig); load(s, sig + 66);
	if (zero(r) || zero(s) || cmp(r, N.m) >= 0 || cmp(s, N.m) >= 0) return false;
	kg_sha512(m, n, h + 2); load(e, h);
	mul(s, s, N.r2, &N); minus(t, N.m, two); power(s, s, t, &N);           /* 1 / s */
	mul(u, e, s, &N); mul(v, r, s, &N);                                    /* out of Montgomery's form again: only one factor has it */
	memcpy(g.x, X0, sizeof(num)); memcpy(g.y, Y0, sizeof(num)); memcpy(g.z, P.one, sizeof(num));
	memcpy(q.x, k->x, sizeof(num)); memcpy(q.y, k->y, sizeof(num)); memcpy(q.z, P.one, sizeof(num));
	sum(&gq, &g, &q);
	for (int i = 520; i >= 0; i--) {
		int a = u[i / 32] >> (i % 32) & 1, b = v[i / 32] >> (i % 32) & 1;
		struct point o;

		twice(&z, &z);
		if (a | b) { sum(&o, &z, a & b ? &gq : a ? &g : &q); z = o; }
	}
	if (zero(z.z)) return false;
	/* x = r, or r + n, mod p, without a division: r z^2 */
	mul(t, z.z, z.z, &P); mul(e, r, P.r2, &P); mul(e, e, t, &P);
	if (!cmp(e, z.x)) return true;
	if (plus(u, r, N.m) || cmp(u, P.m) >= 0) return false;
	mul(e, u, P.r2, &P); mul(e, e, t, &P); (void)one;
	return !cmp(e, z.x);
}
#define R(x, n) ((x) >> (n) | (x) << (64 - (n)))
void kg_sha512(const uint8_t *d, size_t n, uint8_t out[64])
{
	uint64_t h[8];
	size_t all = (n + 17 + 127) / 128 * 128;

	memcpy(h, H5, sizeof(h));
	for (size_t a = 0; a < all; a += 128) {
		uint64_t w[80] = { 0 }, s[8];

		for (int i = 0; i < 128; i++) {
			size_t p = a + i;
			uint8_t c = p < n ? d[p] : p == n ? 0x80 : p >= all - 8 ? (uint8_t)((uint64_t)n * 8 >> 8 * (all - 1 - p)) : 0;
			w[i / 8] = w[i / 8] << 8 | c;
		}
		for (int i = 16; i < 80; i++)
			w[i] = w[i - 16] + (R(w[i - 15], 1) ^ R(w[i - 15], 8) ^ w[i - 15] >> 7) + w[i - 7] + (R(w[i - 2], 19) ^ R(w[i - 2], 61) ^ w[i - 2] >> 6);
		memcpy(s, h, sizeof(s));
		for (int i = 0; i < 80; i++) {
			uint64_t x = s[7] + (R(s[4], 14) ^ R(s[4], 18) ^ R(s[4], 41)) + ((s[4] & s[5]) ^ (~s[4] & s[6])) + K5[i] + w[i];
			uint64_t y = (R(s[0], 28) ^ R(s[0], 34) ^ R(s[0], 39)) + ((s[0] & s[1]) ^ (s[0] & s[2]) ^ (s[1] & s[2]));

			memmove(s + 1, s, 56); s[4] += x; s[0] = x + y;
		}
		for (int i = 0; i < 8; i++) h[i] += s[i];
	}
	for (int i = 0; i < 64; i++) out[i] = h[i / 8] >> (56 - 8 * (i % 8));
}
