/* SPDX-License-Identifier: MIT */
/* SBAS with simulated samples: finds each code, follows it and reads the messages back. usage: sbas [CN0 [SECONDS [PRN]]] */
#include "../src/sbas.h"
#include "../src/kgnss.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t rnd = 88172645463325252ull;
static uint64_t next(void) { rnd ^= rnd << 13; rnd ^= rnd >> 7; rnd ^= rnd << 17; return rnd; }
static float gauss[65536];
static uint8_t sent[64][32];
static int nsent, got, wrong, noff;
static double first, t_first, worst, len_, off, off2;
static void on(void *a, int prn, double tick, const uint8_t b[32])
{
	int k = (int)floor((tick - first) / (len_ * 1000) + 0.5);
	double d = (tick - first - k * len_ * 1000) / KG_TICK * CLIGHT;

	(void)a; (void)prn;
	if (k < 0 || k >= nsent || memcmp(b, sent[k], 32))
		wrong++;
	else
		got++;
	if (!t_first)
		t_first = tick / KG_TICK;
	if (tick > 4 * KG_TICK) {               /* the loop has settled */
		off += d;
		off2 += d * d;
		noff++;
		if (fabs(d) > fabs(worst))
			worst = d;
	}
}
/* 'sec' seconds with one satellite; F: its frequency beside KG_IF */
static uint8_t *make(int prn, double cn0, double F, double begin, int sec, size_t *n)
{
	static const uint8_t pre[3] = { 0x53, 0x9a, 0xc6 };
	size_t bytes = (size_t)(sec * KG_TICK / 4);
	uint8_t *raw = malloc(bytes), state = next() & 63, (*sym)[500] = malloc((size_t)500 * (sec + 2));
	int8_t code[1023];
	double len = KG_TICK * 1e-3 * (1 + F / FREQL1), sigma = 2, A = sqrt(pow(10, cn0 / 10) * 2 * sigma * sigma / (KG_TICK / 2)), ph = 0.3;

	kg_sbas_code(prn, code);
	nsent = sec + 1;
	for (int k = 0; k < nsent; k++) {
		uint32_t c;

		for (int i = 0; i < 32; i++)
			sent[k][i] = next();
		sent[k][0] = pre[k % 3];
		sent[k][28] &= 0xc0;
		sent[k][29] = sent[k][30] = sent[k][31] = 0;
		c = kg_sbas_crc(sent[k]);
		for (int i = 0; i < 24; i++)
			sent[k][(226 + i) >> 3] |= (c >> (23 - i) & 1) << (7 - ((226 + i) & 7));
		kg_sbas_encode(&state, sent[k], sym[k]);
	}
	first = begin - 1000 * len;             /* message 0 is not complete */
	len_ = len;
	for (size_t b = 0; b < bytes; b++) {
		uint8_t v = 0;

		for (int h = 0; h < 2; h++) {
			double t = 4.0 * b + 2 * h, p = (t - first) / len, w = 2 * M_PI * fmod(ph + (KG_IF + F) / KG_TICK * t, 1);
			int ms = (int)p, s = sym[ms / 1000][ms % 1000 / 2] ? -1 : 1, c = code[(int)((p - ms) * 1023)];
			uint64_t r = next();
			float x[2] = { A * s * c * cos(w) + sigma * gauss[r & 65535], A * s * c * sin(w) + sigma * gauss[r >> 16 & 65535] };

			for (int q = 0; q < 2; q++)
				v |= ((x[q] < 0) << 1 | (fabsf(x[q]) > 2)) << (2 * q + 4 * h);
		}
		raw[b] = v;
	}
	free(sym);
	*n = bytes;
	return raw;
}
int main(int argc, char **argv)
{
	double cn0 = argc > 1 ? atof(argv[1]) : 32, est = 0, fe = 0;
	int sec = argc > 2 ? atoi(argv[2]) : 6, only = argc > 3 ? atoi(argv[3]) : 0, found = 0, all = 0, fail = 0, mess = 0, bad = 0, n = 0;

	for (int i = 0; i < 65536; i += 2) {
		double u = sqrt(-2 * log((next() >> 11) / 9007199254740992.0 + 1e-300)), w = 2 * M_PI * (next() >> 11) / 9007199254740992.0;

		gauss[i] = u * cos(w);
		gauss[i + 1] = u * sin(w);
	}
	for (int i = 0; i < SBAS_N; i++) {
		int prn = kg_sbas_prn(i);
		struct kg_sbas_hit h, o;
		struct kg_sbasnav s = { .message = on };
		double clock = (int64_t)(next() % 6000) - 3000, dop = (int64_t)(next() % 400) - 200, F = clock + dop, d;
		size_t bytes;
		uint8_t *raw;
		bool ok;

		if (only && prn != only)
			continue;
		raw = make(prn, cn0, F, (next() % 16369000), sec, &bytes);
		got = wrong = 0;
		t_first = worst = 0;
		n++;
		ok = kg_sbas_find(raw, ~0ull, (size_t)(1.1 * KG_TICK / 4), 1000, prn, clock, 3, &h);
		all += kg_sbas_find(raw, ~0ull, (size_t)(1.1 * KG_TICK / 4), 1000, kg_sbas_prn((i + 1) % SBAS_N), clock, 3, &o);      /* the neighbour must not be there */
		d = (h.tick - first) / len_;
		d = (d - floor(d + 0.5)) * 1023;
		if (!ok || fabs(d) > 1) {
			fail++;
			printf("%d: not found (%.1f sigma, %.2f chips beside)\n", prn, h.sigma, d);
			free(raw);
			continue;
		}
		found++;
		est += h.cn0;
		kg_sbasnav_start(&s, prn, h.tick, h.freq);
		for (size_t e = 0; e < bytes; e += 120000)
			kg_sbasnav_feed(&s, raw, ~0ull, e);
		if (only || !got || wrong)
			printf("%d: %.1f sigma %.1f dB-Hz %.2f chips beside; %s after %.0f periods, frequency %.2f Hz wrong, %.1f dB-Hz, %d messages right, %d wrong, %u broken, the first until %.1f s, place at most %.1f m wrong\n",
			       prn, h.sigma, h.cn0, d, s.lost ? "lost" : "followed", (double)s.n, s.freq - F, s.cn0, got, wrong, s.bad, t_first, worst);
		fe = fmax(fe, fabs(s.freq - F));
		mess += got;
		bad += wrong + !got;
		free(raw);
	}
	printf("%.0f dB-Hz: %d of %d found, %d wrong ones, strength %.1f; %d messages right, %d satellites without or with wrong ones, frequency within %.2f Hz, place %.1f m beside, scatter %.1f m\n", cn0, found, n, all, est / fmax(found, 1), mess, bad, fe, off / fmax(noff, 1), sqrt(fmax(off2 / fmax(noff, 1) - pow(off / fmax(noff, 1), 2), 0)));
	return fail || bad || all;
}
