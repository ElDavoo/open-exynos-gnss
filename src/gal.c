/* SPDX-License-Identifier: MIT */
/*
 * Galileo from raw samples. The core cannot make its codes, so this is done here, and only once the engine knows position, time and clock error from the other satellites: then it is known
 * where in the samples the signal of each satellite must be, to a fraction of a chip and a few Hz, and all that is left is to add up there.
 *
 * The pilot signal E1-C repeats a code of 4092 chips every 4 ms and has no data, only a second code of 25 signs that starts with each tenth of a second of the satellite's time. So 100 ms can be
 * added up in phase, which finds signals ten times weaker than those that the core can follow. Between them only the energies are added.
 */
#include "gal.h"
#include "e1c.h"
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define FS (KG_TICK / 4)                /* bytes per second, two samples each: 4 per chip */
#define NTAP 17                         /* a quarter of a chip apart */
#define MID (NTAP / 2)
#define NF 13                           /* steps of 2 Hz */
#define FSTEP 2.0
#define PERIOD (KG_TICK * 4e-3)         /* ticks */
#define CS25 0x380ad90u                 /* the first sign in the highest of 28 bits, the last three are not used */

struct sat {
	double e[NF][NTAP];             /* energies, the newest count more */
	double noise, weight, seen;
	double cn0;
};
static struct sat sats[36];
static float lre[256], lim[256];
static int8_t code[36][8184];           /* with the square wave of BOC(1,1): two halves for each chip */

static void tables(void)
{
	static const int lev[4] = { 1, 3, -1, -3 };

	if (lre[0])
		return;
	for (int b = 0; b < 256; b++) {
		lre[b] = lev[b & 3] + lev[b >> 4 & 3];
		lim[b] = lev[b >> 2 & 3] + lev[b >> 6 & 3];
	}
	for (int p = 0; p < 36; p++)
		for (int i = 0; i < 4092; i++) {
			code[p][2 * i] = e1c[p][i >> 3] >> (7 - (i & 7)) & 1 ? -1 : 1;
			code[p][2 * i + 1] = -code[p][2 * i];
		}
}
void kg_gal_reset(void) { memset(sats, 0, sizeof(sats)); }

/* one period from tick 'at' on: the sums at all places. ph: phase of the carrier there, turns; F: its frequency */
static void period(const uint8_t *raw, uint64_t mask, int prn, double at, double len, double ph, double F, complex float *out)
{
	enum { HALF = 8184, SPAN = 2 * HALF + 16, B = 64 };
	static _Thread_local float yr[SPAN + 2 * B], yi[SPAN + 2 * B], pr[2][HALF + NTAP], pi[2][HALF + NTAP], rep[HALF];
	const int8_t *c = code[prn - 1];
	uint64_t a = (uint64_t)ceil(at / 4), from = a - MID;
	double x0 = (4.0 * (double)a - at) / len * HALF;        /* half chips that are over at the first byte: less than 0.5 */
	int n = 2 * HALF + 2, move;
	double step = F / FS;
	float tc[B], ts[B];

	ph += F / KG_TICK * (4.0 * (double)from - at);
	for (int i = 0; i < B; i++) {
		tc[i] = cos(2 * M_PI * step * i);
		ts[i] = -sin(2 * M_PI * step * i);
	}
	for (int i = 0; i < n + NTAP; i += B) {
		double t = ph + step * i, w = 2 * M_PI * (t - floor(t));
		float pc = cos(w), ps = -sin(w), xr[B], xi[B];

		for (int j = 0; j < B; j++) {
			uint8_t v = raw[(from + i + j) & mask];

			xr[j] = lre[v];
			xi[j] = lim[v];
		}
		for (int j = 0; j < B; j++) {
			float wr = pc * tc[j] - ps * ts[j], wi = pc * ts[j] + ps * tc[j];

			yr[i + j] = xr[j] * wr - xi[j] * wi;
			yi[i + j] = xr[j] * wi + xi[j] * wr;
		}
	}
	/*
	 * Half a chip is 2.0001 bytes long. So the sums of two neighbours are made once for all places, and each half chip needs one multiplication; once in the period it all moves on by one byte.
	 */
	for (int i = 0; i < HALF + NTAP / 2 + 1; i++) {
		pr[0][i] = yr[2 * i] + yr[2 * i + 1];
		pi[0][i] = yi[2 * i] + yi[2 * i + 1];
		pr[1][i] = yr[2 * i + 1] + yr[2 * i + 2];
		pi[1][i] = yi[2 * i + 1] + yi[2 * i + 2];
	}
	for (int i = 0; i < HALF; i++)
		rep[i] = c[i];
	move = (int)ceil(2 * x0 / (len / 4 / HALF - 2));
	if (move > HALF)
		move = HALF;
	for (int t = 0; t < NTAP; t++) {
		float r = 0, i = 0;

		for (int part = 0; part < 2; part++) {
			int tt = t + part;
			const float *restrict qr = pr[tt & 1] + tt / 2, *restrict qi = pi[tt & 1] + tt / 2;

			for (int j = part ? move : 0; j < (part ? HALF : move); j++) {
				r += qr[j] * rep[j];
				i += qi[j] * rep[j];
			}
		}
		out[t] = r + I * i;
	}
}
/* what is left of the signal, as amplitude, d chips beside its place: the triangle of BOC(1,1), rounded by the filter of the radio and two samples per half chip */
static double shape(double d)
{
	double s = 0;

	for (int i = -2; i <= 2; i++) {
		double x = fabs(d + 0.06 * i);

		s += x < 0.5 ? 1 - 3 * x : x < 1 ? x - 1 : 0;
	}
	return s / 5;
}

/*
 * The samples up to 'end' (in bytes; ticks: 4 for each) of the last 'sec' tenths of a second go into the sums of a satellite. t: GPS time of tick 0 of the ring's count as the engine has it.
 * Fills r with a record as the core would send it, and returns true, if the signal is there.
 */
static bool one(const struct kg_engine *e, int prn, const uint8_t *raw, uint64_t mask, uint64_t end, int tenths, uint64_t zero, double need, uint8_t *r)
{
	int sat = satno(SYS_GAL, prn), k0, bf = 0, n = 0;
	struct sat *s = &sats[prn - 1];
	double unc, first = 4.0 * end - (tenths + 0.6) * 0.1 * KG_TICK, F, sent, len, at, sd, best = 0, place = 0, freq, total = 0;
	const double *p = kg_where(e, &unc);
	gtime_t t = kg_time(e, zero + (uint64_t)first);
	struct kg_view v;
	static _Thread_local complex float z[25][NTAP];

	if (!p || !kg_orbit(&e->nav, sat, t) || !kg_look(e, sat, t, p, &v) || v.el < 5)
		return false;
	{
		/* how well is the range known? The search goes 1.5 chips, 440 m, to both sides */
		double pos[3], E[9], enu[3] = { sin(v.az * D2R) * cos(v.el * D2R), cos(v.az * D2R) * cos(v.el * D2R), sin(v.el * D2R) }, h[4], q = 0;

		ecef2pos(p, pos);
		xyz2enu(pos, E);
		matmul("TN", 3, 1, 3, E, enu, h);
		for (int i = 0; i < 3; i++)
			h[i] = -h[i];
		h[3] = 1;
		for (int i = 0; i < 4; i++)
			for (int j = 0; j < 4; j++)
				q += h[i] * h[j] * e->P[i < 3 ? X_P + i : X_B][j < 3 ? X_P + j : X_B];
		if (!(q < 150 * 150))
			return false;
	}
	F = e->x[X_D] / CLIGHT * FREQL1 - v.freq;       /* the spectrum is mirrored */
	len = PERIOD * (1 + F / FREQL1);
	sent = time2gpst(t, NULL) - v.delay;            /* the satellite's time at 'first' */
	k0 = (int)ceil(sent / 0.1);                     /* begins with a tenth of a second */
	at = first + (k0 * 0.1 - sent) / 4e-3 * len;
	s->weight *= 0.9; s->noise *= 0.9;
	for (int f = 0; f < NF; f++)
		for (int i = 0; i < NTAP; i++)
			s->e[f][i] *= 0.9;
	for (int g = 0; g < tenths; g++) {
		double ph = 0, start = at + g * 25 * len;

		for (int k = 0; k < 25; k++) {
			double from = start + k * len;

			ph = (KG_IF + F) / KG_TICK * (from - start);
			period(raw, mask, prn, from, len, ph - floor(ph), KG_IF + F, z[k]);
			if (CS25 >> (27 - k) & 1)
				for (int i = 0; i < NTAP; i++)
					z[k][i] = -z[k][i];
			for (int i = 0; i < NTAP; i++)
				total += crealf(z[k][i]) * crealf(z[k][i]) + cimagf(z[k][i]) * cimagf(z[k][i]);
		}
		for (int f = 0; f < NF; f++) {
			complex float w[25];

			for (int k = 0; k < 25; k++)
				w[k] = cexpf(-2 * (float)M_PI * I * (float)((f - NF / 2) * FSTEP * 4e-3) * k);
			for (int i = 0; i < NTAP; i++) {
				complex float q = 0;

				for (int k = 0; k < 25; k++)
					q += w[k] * z[k][i];
				s->e[f][i] += crealf(q) * crealf(q) + cimagf(q) * cimagf(q);
			}
		}
		n++;
	}
	s->noise += total / NTAP;                       /* of 100 ms, if the signal is weak */
	s->weight += n;
	/* the place where the shape of the signal fits best */
	sd = s->noise / s->weight * sqrt(s->weight);
	for (int f = 0; f < NF; f++)
		for (double d = -1.5; d <= 1.501; d += 1 / 32.0) {
			double a = 0, b = 0;

			for (int i = 0; i < NTAP; i++) {
				double h = shape((i - MID) * 0.25 - d);

				h *= h;
				a += h * (s->e[f][i] - s->noise);
				b += h * h;
			}
			a /= sqrt(b);
			if (a > best) {
				best = a;
				place = d;
				bf = f;
				s->cn0 = 10 * log10(fmax(a / sqrt(b) / s->noise, 1e-3) * 10);
			}
		}
	freq = F + (bf - NF / 2) * FSTEP;
	s->seen = best / sd;
	if (s->weight < 5 || s->seen < need)
		return false;
	{
		/* the last tenth of a second of the satellite in these samples, and the tick when it came */
		double tick = at + (tenths - 1) * 25 * len + place * PERIOD / 4092 + 1, whole;       /* + 1: a byte is the sum of two samples, 2 ticks apart */
		uint64_t c;
		long ms = ((k0 + tenths - 1) * 100L) % 604800000;

		whole = floor(tick);
		c = zero + (uint64_t)whole;
		memset(r, 0, 116);
		r[0] = prn + 83;
		r[2] = 0x29;
		for (int i = 0; i < 4; i++) {
			r[4 + i] = c >> 8 * i;
			r[0x18 + i] = (uint32_t)(int32_t)lround((KG_IF + freq) / KG_NCO) >> 8 * i;
			r[0x20 + i] = (uint32_t)(ms / 20) >> 8 * i;
		}
		r[8] = (uint8_t)((tick - whole) * 128);
		r[0x1e] = ms % 20;
		r[0x42] = (int)(s->cn0 * 10 + 0.5) & 0xff;
		r[0x43] = (int)(s->cn0 * 10 + 0.5) >> 8;
	}
	return true;
}

int kg_gal_measure(const struct kg_engine *e, const uint8_t *raw, uint64_t mask, uint64_t end, int tenths, uint64_t zero, uint8_t *m, size_t cap)
{
	int n = m[12], got = 0;

	tables();
	if (!e->run || !e->verified)
		return 0;
	for (int prn = 1; prn <= 36 && 16 + 116u * (n + 1) <= cap && n < KG_MAXMEAS; prn++)
		if (one(e, prn, raw, mask, end, tenths, zero, 6.0, m + 16 + 116 * n)) {
			n++;
			got++;
		}
	m[12] = n;
	return got;
}
double kg_gal_strength(int prn, double *cn0) { *cn0 = sats[prn - 1].cn0; return sats[prn - 1].seen; }
void kg_gal_show(int prn)
{
	const struct sat *s = &sats[prn - 1];

	for (int f = 0; f < NF; f += 2) {
		printf("   %+3.0f Hz", (f - NF / 2) * FSTEP);
		for (int i = 0; i < NTAP; i++)
			printf(" %4.1f", (s->e[f][i] / s->noise - 1) * sqrt(s->weight));
		printf("\n");
	}
}
