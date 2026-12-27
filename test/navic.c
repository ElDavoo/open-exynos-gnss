/* SPDX-License-Identifier: MIT */
/* NavIC with simulated samples. usage: navic-test [CN0 [SECONDS [PRN]]]. The symbols of the frame are random, except for its head: whole frames are tested with a recording (test/l1-file.c) */
#include "../src/navic.h"
#include "../src/kgnss.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static uint64_t rnd = 88172645463325252ull;
static uint64_t next(void) { rnd ^= rnd << 13; rnd ^= rnd >> 7; rnd ^= rnd << 17; return rnd; }
static float gauss[65536];
int main(int argc, char **argv)
{
	double cn0 = argc > 1 ? atof(argv[1]) : 38;
	int sec = argc > 2 ? atoi(argv[2]) : 5, only = argc > 3 ? atoi(argv[3]) : 0, fail = 0;
	size_t bytes = (size_t)(sec * KG_TICK / 4);
	uint8_t *raw = malloc(bytes);

	for (int i = 0; i < 65536; i += 2) {
		double u = sqrt(-2 * log((next() >> 11) / 9007199254740992.0 + 1e-300)), w = 2 * M_PI * (next() >> 11) / 9007199254740992.0;

		gauss[i] = u * cos(w);
		gauss[i + 1] = u * sin(w);
	}
	for (int prn = 1; prn <= IRN_N; prn++) {
		const int8_t *p = kg_irn_code(prn, true), *d = kg_irn_code(prn, false), *o = kg_irn_over(prn);
		double clock = (int64_t)(next() % 4000) - 2000, dop = (int64_t)(next() % 1200) - 600, F = clock + dop, len = KG_TICK * 0.01 * (1 + F / FREQL1), begin = next() % 163690 + 20.3, sigma = 2,
		       A = sqrt(pow(10, cn0 / 10) * 2 * sigma * sigma / (KG_TICK / 2)), e, ph = 0.2;
		int first = next() % 1800, wrong = 0, n = 0;
		int8_t data[2000];
		struct kg_irn_hit h;
		struct kg_irnnav s = { 0 };
		double worst = 0;

		if (only && prn != only)
			continue;
		for (int i = 0; i < 2000; i++)
			data[i] = next() & 1 ? 1 : -1;
		for (size_t b = 0; b < bytes; b++) {
			raw[b] = 0;
			for (int k = 0; k < 2; k++) {
				double t = 4.0 * b + 2 * k, x = (t - begin) / len + 1, w = 2 * M_PI * fmod(ph + (KG_IF + F) / KG_TICK * t, 1), c;
				int m = (int)x, i;
				uint64_t r = next();
				float v[2];

				c = (x - m) * 10230;
				i = (int)c;
				{
					int sq = c - i < 0.5 ? 1 : -1;
					double a = A * 0.7628 * sq * p[i] * o[(first + m) % 1800], q = A * 0.6467 * sq * d[i] * data[m];

					v[0] = a * cos(w) - q * sin(w) + sigma * gauss[r & 65535];
					v[1] = a * sin(w) + q * cos(w) + sigma * gauss[r >> 16 & 65535];
				}
				for (int q = 0; q < 2; q++)
					raw[b] |= ((v[q] < 0) << 1 | (fabsf(v[q]) > 2)) << (2 * q + 4 * k);
			}
		}
		kg_irn_find(raw, ~0ull, (size_t)(1.2 * KG_TICK / 4), 100, prn, clock, 700, &h);
		e = (h.tick - begin) / len;
		e = (e - floor(e + 0.5)) * 10230;
		printf("I%02d: %.1f sigma, %.1f dB-Hz, %+.0f Hz, %+.2f chips beside", prn, h.sigma, h.cn0, h.freq - F, e);
		if (h.sigma < 8.5 || fabs(e) > 0.35 || fabs(h.freq - F) > 40) {
			printf(": NOT FOUND\n");
			fail++;
			continue;
		}
		kg_irnnav_start(&s, prn, h.tick, h.freq);
		for (size_t end = 0; end < bytes; end += 60000) {
			kg_irnnav_feed(&s, raw, ~0ull, end);
			if (s.locked && s.n > 250) {
				double x = (kg_irnnav_place(&s) - begin) / len, m = floor(x + 0.5);

				worst = fmax(worst, fabs(x - m) * len / KG_TICK * CLIGHT);
				n++;
				wrong += (first + (int)m + 1) % 1800 != s.place;
			}
		}
		/* the message */
		{
			int good = 0, all = 0, at;

			for (int m = 160; m < sec * 100 - 20; m++, all++) {
				at = (first + m) % 1800;
				good += (s.sym[at] > 0) == (data[m] > 0);
			}
			printf("; %s, %.1f dB-Hz, %+.2f Hz, place %s, at most %.1f m beside, symbols %d of %d\n", s.lost ? "LOST" : s.locked ? "followed" : "NOT FOLLOWED", s.cn0, s.freq - F, wrong ? "WRONG" : "right", worst,
			       good > all / 2 ? good : all - good, all);
			fail += s.lost || !s.locked || wrong || !n || worst > 15;
		}
	}
	printf("%.0f dB-Hz: %d wrong\n", cn0, fail);
	return !!fail;
}
