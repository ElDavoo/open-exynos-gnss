/* SPDX-License-Identifier: MIT */
/*
 * SBAS, L1S of QZSS and NavIC in a recording of another receiver around 1575.42 MHz. Makes the samples of the tablet's radio out of it.
 * usage: l1-file FORMAT FILE SECONDS [NUMBER...]; numbers: 120 to 158 SBAS, 183 to 191 L1S, 301 to 314 NavIC
 * FORMAT 16: 16 bit I and Q at 4 MHz, for example 2013_04_04_GNSS_SIGNAL_at_CTTC_SPAIN of GNSS-SDR (EGNOS 120 is in it)
 * FORMAT 2: 2 bit I and Q at 16 MHz, two samples in a byte: the first channel of PocketSDR's L1B1G1L2G2L5E5bL6_20250327_0248_16MHz (the low 4 bits of each 32)
 * The messages go to stdout as lines "number tick hex", for test/sbas-real.c
 */
#include "../src/sbas.h"
#include "../src/navic.h"
#include "../src/kgnss.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void line(int id, double tick, const uint8_t *b, int n)
{
	printf("%d %.5f ", id, tick / KG_TICK);
	for (int i = 0; i < n; i++)
		printf("%02x", b[i]);
	printf("\n");
}
static void on(void *a, int prn, double tick, const uint8_t b[32]) { (void)a; line(prn, tick, b, 32); }
static void frame(void *a, int prn, double tick, const struct kg_irn_frame *f)
{
	uint8_t b[112] = { f->toi >> 8, f->toi };

	(void)a;
	memcpy(b + 2, f->orbit, 75);
	memcpy(b + 77, f->page, 35);
	fprintf(stderr, "  I%02d frame at %.4f s: toi %d, %d symbols corrected, subframe 3 %s (type %d)%s\n", prn, tick / KG_TICK, f->toi, f->errors, f->more ? "right" : "wrong", f->page[0] >> 2, f->turned ? ", other sign" : "");
	line(300 + prn, tick, b, 112);
}
int main(int argc, char **argv)
{
	int bits = argc > 3 ? atoi(argv[1]) : 0;
	const double fs = bits == 16 ? 4e6 : 16e6;
	double sec = argc > 3 ? atof(argv[3]) : 0, p = 0;
	size_t in = (size_t)(sec * fs), bytes, got;
	uint8_t *x = NULL, *raw = NULL;
	FILE *f = sec >= 2 ? fopen(argv[2], "rb") : NULL;

	if (!f || (bits != 16 && bits != 2) || !(x = malloc(bits == 16 ? in * 4 : in / 2 + 1)))
		return 2;
	got = fread(x, 1, bits == 16 ? in * 4 : in / 2, f);
	in = bits == 16 ? got / 4 : got * 2;
	bytes = (size_t)(in / fs * KG_TICK / 4) - 64;
	if (in < 1.2 * fs || !(raw = malloc(bytes)))
		return 2;
	if (bits == 16) {
		for (int i = 0; i < 100000; i++)
			p += (double)((int16_t *)x)[2 * i] * ((int16_t *)x)[2 * i];
		p = sqrt(p / 100000);
	} else {
		p = 2;
	}
	for (size_t b = 0; b < bytes; b++) {
		raw[b] = 0;
		for (int h = 0; h < 2; h++) {
			double t = (4.0 * b + 2 * h) / KG_TICK, w = 2 * M_PI * fmod(KG_IF * t, 1), i = 0, q = 0, s[2];
			size_t k = (size_t)(t * fs);

			if (bits == 16) {
				k = k < in ? k : in - 1;
				i = ((int16_t *)x)[2 * k];
				q = ((int16_t *)x)[2 * k + 1];
			} else {
				static const int8_t l[4] = { 1, 3, -1, -3 };

				for (int m = 0; m < 2 && k + m < in; m++) {
					uint8_t v = x[(k + m) >> 1] >> 4 * ((k + m) & 1);

					i += l[v & 3];
					q -= l[v >> 2 & 3];
				}
				i += 0.01; q += 0.01;
			}
			q = -q;                         /* the spectrum is mirrored in the tablet */
			s[0] = i * cos(w) - q * sin(w);
			s[1] = i * sin(w) + q * cos(w);
			for (int c = 0; c < 2; c++)
				raw[b] |= ((s[c] < 0) << 1 | (fabs(s[c]) > p)) << (2 * c + 4 * h);
		}
	}
	free(x);
	for (int k = 0; k < SBAS_N + IRN_N; k++) {
		int prn = k < SBAS_N ? kg_sbas_prn(k) : 0, irn = k - SBAS_N + 1, id = prn ? prn : 300 + irn;
		bool want = argc <= 4;

		for (int i = 4; i < argc; i++)
			want |= atoi(argv[i]) == id;
		if (!want)
			continue;
		if (prn) {
			struct kg_sbas_hit h, top = { 0 };
			struct kg_sbasnav s = { .message = on };

			for (double F = -9000; F <= 9000; F += 600) {   /* nothing is known about the clock */
				kg_sbas_find(raw, ~0ull, (size_t)(1.1 * KG_TICK / 4), 1000, prn, F, 3, &h);
				if (h.sigma > top.sigma)
					top = h;
			}
			fprintf(stderr, "S%d: %.1f sigma, %.1f dB-Hz, %.0f Hz\n", prn, top.sigma, top.cn0, top.freq);
			if (top.sigma < 7.5)
				continue;
			kg_sbasnav_start(&s, prn, top.tick, top.freq);
			for (size_t e = 0; e < bytes; e += 120000)
				kg_sbasnav_feed(&s, raw, ~0ull, e);
			fprintf(stderr, "  S%d %s, %.1f dB-Hz, %.1f Hz; %u messages right, %u broken\n", prn, s.lost ? "lost" : "followed", s.cn0, s.freq, s.good, s.bad);
		} else {
			struct kg_irn_hit h, top = { 0 };
			struct kg_irnnav s = { .message = frame };

			double mid = getenv("CLOCK") ? atof(getenv("CLOCK")) : 0, wide = getenv("CLOCK") ? 0 : 8000;   /* CLOCK=Hz: the error of the receiver's clock, if it is known from others */

			for (double F = mid - wide; F <= mid + wide; F += 2000) {
				kg_irn_find(raw, ~0ull, (size_t)(1.1 * KG_TICK / 4), 100, irn, F, 1000, &h);
				if (h.sigma > top.sigma)
					top = h;
			}
			fprintf(stderr, "I%02d: %.1f sigma, %.1f dB-Hz, %.0f Hz\n", irn, top.sigma, top.cn0, top.freq);
			if (top.sigma < 8.5)
				continue;
			kg_irnnav_start(&s, irn, top.tick, top.freq);
			for (size_t e = 0; e < bytes; e += 120000)
				kg_irnnav_feed(&s, raw, ~0ull, e);
			fprintf(stderr, "  I%02d %s, %.1f dB-Hz, %.1f Hz, place %d of 1800; %u frames right, %u broken\n", irn, s.lost ? "lost" : s.locked ? "followed" : "not followed", s.cn0, s.freq, s.place, s.good, s.bad);
		}
	}
	return 0;
}
