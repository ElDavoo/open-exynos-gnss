/* SPDX-License-Identifier: MIT */
/* A frame of NavIC L1 as the satellite would make it: 1800 symbols, 0 or 1. For tests */
#define sdr_decode_LDPC test_decode_LDPC
#include "../third_party/PocketSDR/sdr_ldpc.c"
#undef sdr_decode_LDPC
#include "../src/navic.h"
#include "../src/kgnss.h"
/* the second half of the word is what makes every line of the matrix even */
static void irn_ldpc(const ldpc_graph_t *H, const uint8_t *data, uint8_t *word)
{
	enum { W = 10 };
	static uint64_t a[600][W];
	int m = H->m;

	memset(a, 0, sizeof(a));
	memcpy(word, data, m);
	for (int e = 0; e < H->ne; e++) {
		int r = H->edge_rows[e], c = H->edge_cols[e];

		if (c >= m)
			a[r][(c - m) >> 6] ^= 1ull << ((c - m) & 63);
		else if (data[c])
			a[r][W - 1] ^= 1ull << 63;      /* 600 = 9 * 64 + 24: there is room */
	}
	for (int c = 0; c < m; c++) {
		int p = c;

		while (p < m && !(a[p][c >> 6] >> (c & 63) & 1))
			p++;
		if (p == m)
			abort();
		for (int k = 0; k < W; k++) {
			uint64_t t = a[p][k];

			a[p][k] = a[c][k];
			a[c][k] = t;
		}
		for (int r = 0; r < m; r++)
			if (r != c && a[r][c >> 6] >> (c & 63) & 1)
				for (int k = 0; k < W; k++)
					a[r][k] ^= a[c][k];
	}
	for (int c = 0; c < m; c++)
		word[m + c] = a[c][W - 1] >> 63;
}
/* sf2: 576 bits, sf3: 250 bits; the checksums are added */
static void irn_encode(int toi, const uint8_t *sf2, const uint8_t *sf3, uint8_t sym[1800])
{
	uint8_t b[76], bits[600], w[1748], sum[36] = { 0 };
	int8_t head[52];

	if (!H_IRNV1_SF2) {                     /* the library makes its tables when it needs them */
		static uint8_t s[1200], d[1200];

		test_decode_LDPC("IRNV1_SF2", s, 1200, d);
		test_decode_LDPC("IRNV1_SF3", s, 548, d);
	}
	memcpy(b, sf2, 72);
	setbitu(b, 576, 24, rtk_crc24q(b, 72));
	for (int i = 0; i < 600; i++)
		bits[i] = getbitu(b, i, 1);
	irn_ldpc(H_IRNV1_SF2, bits, w);
	for (int i = 0; i < 250; i++)
		setbitu(sum, i + 6, 1, getbitu(sf3, i, 1));
	setbitu(sum, 256, 24, rtk_crc24q(sum, 32));
	for (int i = 0; i < 274; i++)
		bits[i] = getbitu(sum, i + 6, 1);
	irn_ldpc(H_IRNV1_SF3, bits, w + 1200);
	kg_irn_head(toi, head);
	for (int i = 0; i < 52; i++)
		sym[i] = head[i] < 0;
	for (int r = 0; r < 38; r++)
		for (int c = 0; c < 46; c++)
			sym[52 + c * 38 + r] = w[r * 46 + c];
}
/* subframe 2 of an orbit. a: the axis changes by so many m/s */
static void irn_orbit(const eph_t *e, int prn, double tow, int week, uint8_t b[76])
{
	int at = 0;
	double v;
	struct { int n; double v, lsb; } f[] = { { 13, week - 1024, 1 }, { 8, floor(tow / 7200), 1 }, { 1, 0, 1 }, { 1, 0, 1 }, { 4, e->iode, 1 }, { 5, 0, 1 }, { 11, e->toes / 300, 1 }, { 26, e->A - 42164200.0, 0.001953125 },
		{ 26, 0, 1 }, { 19, e->deln / SC2RAD, ldexp(1, -44) }, { 23, 0, 1 }, { 33, e->M0 / SC2RAD, ldexp(1, -32) }, { 33, e->e, ldexp(1, -34) }, { 33, e->omg / SC2RAD, ldexp(1, -32) }, { 33, e->OMG0 / SC2RAD, ldexp(1, -32) },
		{ 25, e->OMGd / SC2RAD, ldexp(1, -44) }, { 33, e->i0 / SC2RAD, ldexp(1, -32) }, { 15, e->idot / SC2RAD, ldexp(1, -44) }, { 16, e->cis, ldexp(1, -30) }, { 16, e->cic, ldexp(1, -30) }, { 24, e->crs, ldexp(1, -8) },
		{ 24, e->crc, ldexp(1, -8) }, { 21, e->cus, ldexp(1, -30) }, { 21, e->cuc, ldexp(1, -30) }, { 29, e->f0, ldexp(1, -35) }, { 22, e->f1, ldexp(1, -50) }, { 15, e->f2, ldexp(1, -66) }, { 12, e->tgd[0], ldexp(1, -35) },
		{ 12, 0, 1 }, { 12, 0, 1 }, { 1, 0, 1 }, { 3, 0, 1 }, { 6, prn, 1 } };

	memset(b, 0, 76);
	for (size_t i = 0; i < sizeof(f) / sizeof(*f); i++) {
		int64_t x;

		v = f[i].v / f[i].lsb;
		x = llround(v);
		for (int k = 0; k < f[i].n; k++)
			setbitu(b, at + k, 1, x >> (f[i].n - 1 - k) & 1);
		at += f[i].n;
	}
	if (at != 576)
		abort();
}
