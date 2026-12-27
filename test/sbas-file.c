/* SPDX-License-Identifier: MIT */
/*
 * SBAS in a recording of another receiver: 16 bit I and Q at 4 MHz around 1575.42 MHz, for example 2013_04_04_GNSS_SIGNAL_at_CTTC_SPAIN of GNSS-SDR (EGNOS 120 is in it).
 * Makes the samples of the tablet's radio out of it. usage: sbas-file FILE SECONDS [PRN]
 */
#include "../src/sbas.h"
#include "../src/kgnss.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
static int types[64];
static void on(void *a, int prn, double tick, const uint8_t b[32])
{
	(void)a;
	types[b[1] >> 2]++;
	printf("  S%d at %.4f s: type %2d ", prn, tick / KG_TICK, b[1] >> 2);
	for (int i = 0; i < 32; i++)
		printf("%02x", b[i]);
	printf("\n");
}
int main(int argc, char **argv)
{
	const double fs = 4e6;
	double sec = argc > 2 ? atof(argv[2]) : 0, p = 0;
	size_t in = (size_t)(sec * fs), bytes = (size_t)(sec * KG_TICK / 4) - 64;
	int16_t *x;
	uint8_t *raw;
	FILE *f = sec >= 2 ? fopen(argv[1], "rb") : NULL;

	if (!f || !(x = malloc(in * 4)) || !(raw = malloc(bytes)) || (in = fread(x, 4, in, f)) < fs)
		return 2;
	for (int i = 0; i < 100000; i++)
		p += (double)x[2 * i] * x[2 * i];
	p = sqrt(p / 100000);
	for (size_t b = 0; b < bytes; b++) {
		raw[b] = 0;
		for (int h = 0; h < 2; h++) {
			double t = (4.0 * b + 2 * h) / KG_TICK, w = 2 * M_PI * fmod(KG_IF * t, 1), i, q, s[2];
			size_t k = (size_t)(t * fs);

			k = k < in ? k : in - 1;
			i = x[2 * k];
			q = -x[2 * k + 1];              /* the spectrum is mirrored in the tablet */
			s[0] = i * cos(w) - q * sin(w);
			s[1] = i * sin(w) + q * cos(w);
			for (int c = 0; c < 2; c++)
				raw[b] |= ((s[c] < 0) << 1 | (fabs(s[c]) > p)) << (2 * c + 4 * h);
		}
	}
	free(x);
	for (int prn = SBAS_MIN; prn <= SBAS_MAX; prn++) {
		struct kg_sbas_hit h, top = { 0 };
		struct kg_sbasnav s = { .message = on };

		if (argc > 3 && atoi(argv[3]) != prn)
			continue;
		for (double F = -9000; F <= 9000; F += 600) {   /* nothing is known about the clock */
			kg_sbas_find(raw, ~0ull, (size_t)(1.1 * KG_TICK / 4), 1000, prn, F, 3, &h);
			if (h.sigma > top.sigma)
				top = h;
		}
		printf("S%d: %.1f sigma, %.1f dB-Hz, %.0f Hz\n", prn, top.sigma, top.cn0, top.freq);
		fflush(stdout);
		if (top.sigma < 7.5)
			continue;
		kg_sbasnav_start(&s, prn, top.tick, top.freq);
		for (size_t e = 0; e < bytes; e += 120000)
			kg_sbasnav_feed(&s, raw, ~0ull, e);
		printf("  %s, %.1f dB-Hz, %.1f Hz; %u messages right, %u broken\n", s.lost ? "lost" : "followed", s.cn0, s.freq, s.good, s.bad);
	}
	return 0;
}
