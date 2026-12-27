/* SPDX-License-Identifier: MIT */
/*
 * The messages of Galileo. The pilot E1-C has no data, only its known second code: a loop follows its phase, without the doubt of half a turn that data bring. The data on E1-B are then just the
 * sign of the other sum. Because the time is known, it is also known where each second of 250 symbols begins.
 */
#include "galnav.h"
#include "kgnss.h"
#include "e1b.h"
#include "e1c.h"
#include <math.h>
#include <string.h>

enum { HALF = 8184, B = 64, ROOM = 2 * HALF + 2 + 2 * B };
#define FS (KG_TICK / 4)
#define PERIOD (KG_TICK * 4e-3)
#define CS25 0x380ad90u                /* the first sign in the highest of 28 bits */

static void fill(int8_t *c, const uint8_t *hex)
{
	for (int i = 0; i < 4092; i++) {
		c[2 * i] = hex[i >> 3] >> (7 - (i & 7)) & 1 ? -1 : 1;
		c[2 * i + 1] = -c[2 * i];
	}
}
/*
 * The sums of one period: the pilot a quarter of a chip early, in its place and late, and the data in its place. 8 samples for each chip; the place is right to 1/16 chip.
 * Two neighbours are always added first. Which two, changes: half a chip is a little longer than 4 samples, so a few times in the period it all moves on by one.
 */
static void sums(const uint8_t *raw, uint64_t mask, int prn, double at, double len, double ph, double f, float out[4][2])
{
	static _Thread_local float yr[ROOM], yi[ROOM], pr[3][HALF + 4], pi[3][HALF + 4], rep[2][HALF], re[256], im[256];
	static _Thread_local int have;
	static const float lev[4] = { 1, 3, -1, -3 };
	uint64_t from = (uint64_t)floor(at / 4) - 1;            /* a byte: samples 2 from, 2 from + 1 */
	double step = f / FS, x = (at - 4.0 * (double)from) / 2, each = len / 2 / HALF;         /* turns for a byte; where it begins, in samples; samples for half a chip */
	float tc[B], ts[B];

	if (have != prn) {
		int8_t c[HALF];

		for (int q = 0; q < 2; q++) {
			fill(c, q ? e1c[prn - 1] : e1b[prn - 1]);
			for (int i = 0; i < HALF; i++)
				rep[q][i] = c[i];
		}
		for (int v = 0; v < 256; v++) {
			re[v] = lev[v & 3] + lev[v >> 4 & 3];
			im[v] = lev[v >> 2 & 3] + lev[v >> 6];
		}
		have = prn;
	}
	for (int i = 0; i < B; i++) {
		tc[i] = cos(2 * M_PI * step * i);
		ts[i] = -sin(2 * M_PI * step * i);
	}
	memset(out, 0, 8 * sizeof(float));
	for (int j = 0; j < HALF;) {
		int o = (int)floor(x + j * each + 0.5) - 4 * j, k = (int)ceil((o + 4.0 * j + 0.5 - x - j * each) / (each - 4)) + j, first, odd, n;
		double p0;

		if (k > HALF || each <= 4)
			k = HALF;
		if (k <= j)
			k = j + 1;
		first = o + 4 * j - 2;          /* sample of the early sum */
		odd = first & 1;
		n = 2 * (k - j) + 2;
		p0 = ph + f / KG_TICK * (4.0 * (double)from + 2 * first + 1 - at);      /* phase between the first two samples */
		for (int i = 0; i < n; i += B) {
			double t = p0 + step * i, w = 2 * M_PI * (t - floor(t));
			float pc = cos(w), ps = -sin(w), xr[B], xi[B];
			uint64_t a = from + (first >> 1) + i;

			if (odd)
				for (int h = 0; h < B; h++) {
					uint8_t v = raw[(a + h) & mask] >> 4 | raw[(a + h + 1) & mask] << 4;

					xr[h] = re[v];
					xi[h] = im[v];
				}
			else
				for (int h = 0; h < B; h++) {
					uint8_t v = raw[(a + h) & mask];

					xr[h] = re[v];
					xi[h] = im[v];
				}
			for (int h = 0; h < B; h++) {
				float wr = pc * tc[h] - ps * ts[h], wi = pc * ts[h] + ps * tc[h];

				yr[i + h] = xr[h] * wr - xi[h] * wi;
				yi[i + h] = xr[h] * wi + xi[h] * wr;
			}
		}
		for (int q = 0; q < 3; q++)
			for (int h = 0; h < k - j; h++) {
				pr[q][h] = yr[2 * h + q] + yr[2 * h + q + 1];
				pi[q][h] = yi[2 * h + q] + yi[2 * h + q + 1];
			}
		for (int q = 0; q < 4; q++) {
			const float *restrict c = rep[q < 3] + j, *restrict qr = pr[q < 3 ? q : 1], *restrict qi = pi[q < 3 ? q : 1];
			float r = 0, i = 0;

			for (int h = 0; h < k - j; h++) {
				r += qr[h] * c[h];
				i += qi[h] * c[h];
			}
			out[q][0] += r;
			out[q][1] += i;
		}
		j = k;
	}
}
/* rate 1/2, constraint length 7, polynomials 171 and 133 (the second one inverted); 240 symbols, positive for 0, in the order of sending: written in columns of 8, sent in rows of 30 */
static void viterbi(const float *y, uint8_t out[15])
{
	static uint8_t from[120][64];
	float m[64], n[64];
	int st = 0;

	for (int i = 0; i < 64; i++)
		m[i] = i ? -1e9f : 0;
	for (int i = 0; i < 120; i++) {
		int a = 2 * i, b = a + 1;
		float sa = y[a % 8 * 30 + a / 8], sb = -y[b % 8 * 30 + b / 8];

		for (int t = 0; t < 64; t++) {
			int u = t >> 5;
			float best = -1e30f;

			for (int k = 0; k < 2; k++) {
				int s = (t << 1 & 63) | k, r = u << 6 | s;
				float v = m[s] + (__builtin_parity(r & 0171) ? -sa : sa) + (__builtin_parity(r & 0133) ? -sb : sb);

				if (v > best) {
					best = v;
					from[i][t] = s;
				}
			}
			n[t] = best;
		}
		memcpy(m, n, sizeof(m));
	}
	memset(out, 0, 15);
	for (int i = 119; i >= 0; i--) {
		if (st >> 5)
			out[i >> 3] |= 0x80 >> (i & 7);
		st = from[i][st];
	}
}
static void second(struct kg_galnav *s, int64_t ms)
{
	uint8_t p[29] = { 0 };
	uint32_t c = 0, w = 0;

	memcpy(s->part[0], s->part[1], 15);
	s->when[0] = s->when[1];
	viterbi(s->sym + 10, s->part[1]);
	s->when[1] = ms;
	if (s->when[0] != ms - 1000 || s->part[0][0] >> 7 || !(s->part[1][0] >> 7))
		return;
	for (int i = 0; i < 228; i++) {
		int k = i < 114 ? i : i - 114;

		if (s->part[i >= 114][k >> 3] >> (7 - (k & 7)) & 1)
			p[i >> 3] |= 0x80 >> (i & 7);
	}
	for (int i = 0; i < 220; i++) {
		uint32_t bit = p[i >> 3] >> (7 - (i & 7)) & 1;

		if (i < 196) {
			c ^= bit << 23;
			c = c & 0x800000 ? (c << 1 ^ 0x1864cfb) & 0xffffff : c << 1;
		} else
			w = w << 1 | bit;
	}
	if (c != w) {
		s->bad++;
		return;
	}
	s->pages++;
	if (s->page)
		s->page(s->arg, s->prn, s->when[0], p);
}
void kg_galnav_start(struct kg_galnav *s, int prn, double tick, double freq, int64_t ms)
{
	void (*page)(void *, int, int64_t, const uint8_t *) = s->page;
	void *arg = s->arg;

	memset(s, 0, sizeof(*s));
	s->page = page;
	s->arg = arg;
	s->prn = prn;
	s->at = tick;
	s->freq = freq;
	s->ms = ms;
	s->when[0] = s->when[1] = -10000;
}
void kg_galnav_feed(struct kg_galnav *s, const uint8_t *raw, uint64_t mask, uint64_t end)
{
	while (!s->lost) {
		double len = PERIOD * (1 + s->freq / FREQL1), f = KG_IF + s->freq;
		float z[4][2];
		int k = s->ms / 4 % 25, sign = CS25 >> (27 - k) & 1 ? -1 : 1, i = s->ms / 4 % 250;
		float cr, ci, br;

		if ((uint64_t)((s->at + len) / 4) + B + 8 > end || s->at < 16)
			return;
		sums(raw, mask, s->prn, s->at, len, s->phase, f, z);
		cr = sign * z[1][0];
		ci = sign * z[1][1];
		br = z[3][0];
		s->early += (sign * z[0][0] - s->early) / 50;
		s->late += (sign * z[2][0] - s->late) / 50;
		s->pilot += (cr - s->pilot) / 50;
		s->noise += (ci * ci - s->noise) / 100;
		if (s->n < 50)
			s->noise = s->n ? s->noise * 100 / 99 : ci * ci;
		s->cn0 = 10 * log10(fmax(s->pilot * s->pilot / (2 * s->noise + 1), 1e-6) * 250);
		s->pi += cr;
		s->pq += ci;
		s->phase += f / KG_TICK * len;
		s->phase -= floor(s->phase);
		s->at += len;
		if (++s->n % 5 == 0) {                  /* every 20 ms */
			double d = atan2(s->pq, s->pi) / (2 * M_PI), T = 0.02, bw = s->n < 100 ? 12 : 6, wn = bw / 0.53;

			s->rate += d * wn * wn * T;     /* second order, damping 0.707; the signs: ph is subtracted, so a phase that is ahead needs a higher one */
			s->freq += d * wn * wn * T;
			s->phase += d * 1.414 * wn * T;
			s->pi = s->pq = 0;
		}
		if (s->n % 25 == 0 && s->n >= 50 && s->pilot > 0) {     /* every 100 ms: the code */
			double x = (s->late - s->early) / (6 * s->pilot);       /* chips: the peak falls by 3 for each chip */

			s->at += fmax(-0.1, fmin(0.1, x)) * 0.1 * PERIOD / 4092;
		}
		s->sym[i] = -br;
		s->nsym = i == s->nsym ? s->nsym + 1 : i == 0 ? 1 : 0;
		s->ms += 4;
		if (s->nsym == 250) {
			second(s, s->ms - 1000);
			s->nsym = 0;
		}
	}
}
