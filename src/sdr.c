/* SPDX-License-Identifier: MIT */
#include "sdr.h"
#include <complex.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HIST (1u << 25)                 /* bytes of samples kept: 8 s */
#define FS (KG_TICK / 4)                /* bytes per second */
#define MS_TICKS 16369.0                /* one code period without Doppler */
#define TAPS 5                          /* -1/2, -1/4, 0, 1/4, 1/2 chip */
#define MID (TAPS / 2)
#define NCH 20
#define WIN 1000                        /* ms per update */
#define SPAN 4096                       /* more than the bytes of a period, a multiple of 64 */
#define SQ(x) ((x) * (x))
#define NBITS 1500                      /* 30 s */
#define NFFT 2048
#define COH 10                          /* ms */
#define FINE 8                          /* steps of 62.5 Hz */

struct chan {
	int prn;
	double S, F;                    /* start of the next period in ticks; frequency above KG_IF, Hz (clock error - Doppler) */
	double phase;                   /* of the carrier at sample n0, turns */
	uint64_t n0;
	float tc[64], ts[64];           /* one block of the carrier */
	long p;                         /* number of the next period */
	int fill;                       /* periods in the window */
	float cr[WIN][TAPS], ci[WIN][TAPS];
	double edge[20];                /* energy for each position of the bit edge */
	int off;                        /* a bit starts where p % 20 == off */
	bool synced;
	double snr;                     /* per ms, smoothed */
	double cn0, var;                /* variance of the code position, ticks^2 */
	double cycles;                  /* carrier wavelengths against the code corrections */
	int windows, weak;
	complex float bit[NBITS];       /* ring, by number of the bit */
	long bits, firstbit;            /* the next one; the first one valid */
	long base;                      /* time of the satellite at p = 0, ms of the week; -1: unknown */
	bool sure;                      /* read from the satellite */
	long told;                      /* bits already given to the navigation part */
};
struct aim { int prn; double f, unc, delay; bool seen; };
struct found { int prn; double at, F, z; };
struct words { uint8_t d[64]; size_t len; };

struct kg_sdr {
	uint8_t *raw;
	_Atomic uint64_t n;             /* bytes so far */
	double power;                   /* of one byte's sample */
	struct chan ch[NCH];
	pthread_mutex_t lock;           /* aims, found, and which satellites are tracked */
	struct aim aim[32];
	int naim;
	struct found found[32];
	int nfound;
	uint32_t tracked;
	struct words words[32];
	unsigned whead, wtail;
	double tnow;                    /* GPS time of the week at tick 0, s; < -1e9: unknown */
	double tunc;
};

static float lre[256], lim[256];
static int8_t code[33][1023];
static float tw_c[NFFT], tw_s[NFFT];
static pthread_once_t once = PTHREAD_ONCE_INIT;

static void tables(void)
{
	static const uint8_t tap[33][2] = { { 0, 0 }, { 2, 6 }, { 3, 7 }, { 4, 8 }, { 5, 9 }, { 1, 9 }, { 2, 10 }, { 1, 8 }, { 2, 9 }, { 3, 10 },
		{ 2, 3 }, { 3, 4 }, { 5, 6 }, { 6, 7 }, { 7, 8 }, { 8, 9 }, { 9, 10 }, { 1, 4 }, { 2, 5 }, { 3, 6 }, { 4, 7 }, { 5, 8 }, { 6, 9 },
		{ 1, 3 }, { 4, 6 }, { 5, 7 }, { 6, 8 }, { 7, 9 }, { 8, 10 }, { 1, 6 }, { 2, 7 }, { 3, 8 }, { 4, 9 } };      /* IS-GPS-200, table 3-Ia */
	static const int lev[4] = { 1, 3, -1, -3 };

	for (int b = 0; b < 256; b++) {
		lre[b] = lev[b & 3] + lev[b >> 4 & 3];
		lim[b] = lev[b >> 2 & 3] + lev[b >> 6 & 3];
	}
	for (int p = 1; p <= 32; p++) {
		unsigned g1 = 0x3ff, g2 = 0x3ff;        /* bit 0 = stage 1 */

		for (int i = 0; i < 1023; i++) {
			int c = (g1 >> 9 ^ g2 >> (tap[p][0] - 1) ^ g2 >> (tap[p][1] - 1)) & 1;

			code[p][i] = c ? -1 : 1;
			g1 = (g1 << 1 | ((g1 >> 2 ^ g1 >> 9) & 1)) & 0x3ff;
			g2 = (g2 << 1 | ((g2 >> 1 ^ g2 >> 2 ^ g2 >> 5 ^ g2 >> 7 ^ g2 >> 8 ^ g2 >> 9) & 1)) & 0x3ff;
		}
	}
	for (int i = 0; i < NFFT; i++) {
		tw_c[i] = cos(2 * M_PI * i / NFFT);
		tw_s[i] = -sin(2 * M_PI * i / NFFT);
	}
}

/* Stockham FFT, NFFT points, not scaled; x and y are both used, the result is in x */
static void fft(float *xr, float *xi, float *yr, float *yi, bool inverse)
{
	float *ar = inverse ? xi : xr, *ai = inverse ? xr : xi, *br = inverse ? yi : yr, *bi = inverse ? yr : yi, *t;

	for (int n = NFFT, s = 1; n > 1; n /= 2, s *= 2) {
		int m = n / 2;

		for (int p = 0; p < m; p++) {
			float c = tw_c[p * s], d = tw_s[p * s];
			const float *restrict pr = ar + s * p, *restrict pi = ai + s * p, *restrict qr = ar + s * (p + m), *restrict qi = ai + s * (p + m);
			float *restrict ur = br + 2 * s * p, *restrict ui = bi + 2 * s * p, *restrict vr = br + s * (2 * p + 1), *restrict vi = bi + s * (2 * p + 1);

			for (int q = 0; q < s; q++) {
				float dr = pr[q] - qr[q], di = pi[q] - qi[q];

				ur[q] = pr[q] + qr[q];
				ui[q] = pi[q] + qi[q];
				vr[q] = dr * c - di * d;
				vi[q] = dr * d + di * c;
			}
		}
		t = ar; ar = br; br = t;
		t = ai; ai = bi; bi = t;
	}
	/* 11 steps: the result is in the other pair */
	memcpy(xr, yr, NFFT * sizeof(float));
	memcpy(xi, yi, NFFT * sizeof(float));
}

struct kg_sdr *kg_sdr_new(void)
{
	struct kg_sdr *s = calloc(1, sizeof(*s));

	pthread_once(&once, tables);
	if (!s || !(s->raw = calloc(1, HIST))) {
		free(s);
		return NULL;
	}
	pthread_mutex_init(&s->lock, NULL);
	s->power = 20;
	s->tnow = -1e10;
	return s;
}
void kg_sdr_free(struct kg_sdr *s)
{
	if (!s)
		return;
	pthread_mutex_destroy(&s->lock);
	free(s->raw);
	free(s);
}
void kg_sdr_reset(struct kg_sdr *s)
{
	pthread_mutex_lock(&s->lock);
	memset(s->ch, 0, sizeof(s->ch));
	s->nfound = s->naim = 0;
	s->tracked = 0;
	s->n = 0;
	s->whead = s->wtail = 0;
	s->tnow = -1e10;
	pthread_mutex_unlock(&s->lock);
}
const uint8_t *kg_sdr_raw(const struct kg_sdr *s, uint64_t *mask, uint64_t *end) { *mask = HIST - 1; *end = s->n; return s->raw; }
uint64_t kg_sdr_clock(const struct kg_sdr *s) { return 4 * s->n; }

/* ---- tracking ---- */
static void set_carrier(struct chan *c)
{
	for (int i = 0; i < 64; i++) {
		double a = 2 * M_PI * (KG_IF + c->F) / FS * i;

		c->tc[i] = cos(a);
		c->ts[i] = -sin(a);
	}
}
static double period(double F) { return MS_TICKS * (1 + F / FREQL1); }

static void correlate(struct kg_sdr *s, struct chan *c)
{
	static _Thread_local float yr[SPAN + 128], yi[SPAN + 128], rep[SPAN + 64];
	double P = period(c->F);
	uint64_t a = (uint64_t)ceil(c->S / 4), b = (uint64_t)ceil((c->S + P) / 4), from = a - MID;
	int n = (int)(b - a), len = n + TAPS - 1;
	double step = (KG_IF + c->F) / FS, ph = c->phase + step * (double)(int64_t)(from - c->n0);
	float *cr = c->cr[c->fill], *ci = c->ci[c->fill];
	uint64_t acc, inc = (uint64_t)(4 / P * 1023 * 1099511627776.0);
	const int8_t *k = code[c->prn];

	for (int i = 0; i < len; i += 64) {
		double t = ph + step * i, w = 2 * M_PI * (t - floor(t));
		float pc = cos(w), ps = -sin(w), xr[64], xi[64];

		for (int j = 0; j < 64; j++) {
			uint8_t v = s->raw[(from + i + j) & (HIST - 1)];

			xr[j] = lre[v];
			xi[j] = lim[v];
		}
		for (int j = 0; j < 64; j++) {
			float wr = pc * c->tc[j] - ps * c->ts[j], wi = pc * c->ts[j] + ps * c->tc[j];

			yr[i + j] = xr[j] * wr - xi[j] * wi;
			yi[i + j] = xr[j] * wi + xi[j] * wr;
		}
	}
	acc = (uint64_t)((4 * (double)a - c->S) / P * 1023 * 1099511627776.0);
	for (int i = 0; i < n; i++, acc += inc) {
		unsigned x = acc >> 40;

		rep[i] = k[x < 1023 ? x : 1022];
	}
	for (int t = 0; t < TAPS; t++) {
		const float *restrict qr = yr + t, *restrict qi = yi + t;
		float r = 0, i = 0;

		for (int j = 0; j < n; j++) {
			r += qr[j] * rep[j];
			i += qi[j] * rep[j];
		}
		cr[t] = r;
		ci[t] = i;
	}
	ph = c->phase + step * (double)(int64_t)(b - c->n0);
	c->phase = ph - floor(ph);
	c->n0 = b;
	c->S += P;
	c->p++;
	c->fill++;
}

/* The known bits of a GPS subframe: -1, 1, or 0 for unknown; bn: number of the bit in the week */
static int known(long bn)
{
	static const char pre[] = "10001011";
	long sf;
	int pos, b;

	bn = (bn % 30240000 + 30240000) % 30240000;
	sf = bn / 300;
	pos = bn % 300;
	if (pos >= 298 || pos == 58 || pos == 59)
		b = 0;
	else if (pos < 8)
		b = pre[pos] - '0';
	else if (pos >= 30 && pos < 47)
		b = (sf + 1) % 100800 >> (46 - pos) & 1;
	else if (pos == 47)
		b = 0;
	else if (pos == 48)
		b = 1;
	else if (pos >= 49 && pos < 52)
		b = (sf % 5 + 1) >> (51 - pos) & 1;
	else
		return 0;
	return b ? -1 : 1;
}

/* Which bit of the week is it? The time is known within seconds, and in every subframe 34 bits only depend on the time. guess: number of
 * the week's bit for bit 0. Bits are compared with the one before, so neither phase nor polarity matter */
static void find_time(struct chan *c, long guess, int range)
{
	long from = c->bits - NBITS + 1 > c->firstbit + 1 ? c->bits - NBITS + 1 : c->firstbit + 1, where = 0;
	double best = -1e9, second = -1e9;
	static _Thread_local float d[NBITS];

	if (c->bits - from < 320)
		return;
	for (long j = from; j < c->bits; j++) {
		complex float z = c->bit[j % NBITS] * conjf(c->bit[(j - 1) % NBITS]);

		d[j - from] = crealf(z);
	}
	for (int h = -range; h <= range; h++) {
		double sum = 0, sq = 0, z;

		for (long j = from; j < c->bits; j++) {
			long bn = guess + h + j;
			int k = known(bn) * known(bn - 1), pos = bn % 300;

			if (!k || pos == 8 || pos == 30 || pos == 52 || pos == 58)
				continue;
			sum += k * d[j - from];
			sq += d[j - from] * d[j - from];
		}
		z = sum / sqrt(sq + 1e-9);
		if (z > best) {
			second = best;
			best = z;
			where = guess + h;
		} else if (z > second) {
			second = z;
		}
	}
	if (best > 5.2 && best - second > 1.5) {
		long base = 20 * where - c->off;        /* bit j starts at p = off + 20 j */

		c->sure = true;
		c->base = base;
	}
}

static void bits_ready(struct kg_sdr *s, struct chan *c)
{
	/* whole subframes for the navigation part */
	if (!c->sure || c->cn0 < 24)
		return;
	for (;;) {
		long bn0 = (c->base + c->off) / 20, j = c->told > c->firstbit + 2 ? c->told : c->firstbit + 2;
		uint32_t w[10], pos;
		struct words *o = &s->words[s->whead % 32];
		int sign = 1;

		if (j < c->bits - NBITS + 400)
			j = c->bits - NBITS + 400;
		pos = ((bn0 + j) % 300 + 300) % 300;
		if (pos)
			j += 300 - pos;
		if (j + 300 > c->bits)
			return;
		memset(w, 0, sizeof(w));
		for (int i = -2; i < 300; i++) {        /* each word with the last two bits of the one before */
			complex float z = c->bit[(j + i) % NBITS] * conjf(c->bit[(j + i - 1) % NBITS]);
			int k = i < 0 ? 0 : i / 30, b;

			sign = crealf(z) < 0 ? -sign : sign;
			b = sign < 0;
			w[k] = w[k] << 1 | b;
			if (i % 30 >= 28 && k < 9)
				w[k + 1] = w[k + 1] << 1 | b;
		}
		if (s->whead - s->wtail < 32) {
			uint32_t t = (uint32_t)(bn0 + j);

			memset(o, 0, sizeof(*o));
			o->len = 56;
			o->d[0] = 56;
			o->d[4] = c->prn;
			o->d[5] = (bn0 + j) / 300 % 5 + 1;
			o->d[6] = 0xff; o->d[7] = 3;
			memcpy(o->d + 12, &t, 4);
			memcpy(o->d + 16, w, 40);
			s->whead++;
		}
		c->told = j + 300;
	}
}

static void drop(struct kg_sdr *s, struct chan *c)
{
	pthread_mutex_lock(&s->lock);
	s->tracked &= ~(1u << (c->prn - 1));
	pthread_mutex_unlock(&s->lock);
	c->prn = 0;
}

#define FSTEP 4.0                       /* Hz */
#define FN 9
/* a window is full: frequency, code position and strength from the energy of whole data bits */
static void window(struct kg_sdr *s, struct chan *c)
{
	double noise = s->power * MS_TICKS / 4 * 20, E[2 * FN + 1] = { 0 }, T[TAPS] = { 0 }, df = 0, snr, err, r, K;
	int n = c->fill, best = FN, first, m = 0, was = c->off;
	long p0 = c->p - n;
	static _Thread_local float qr[WIN / 5][TAPS], qi[WIN / 5][TAPS];

	/* where do the bits begin? */
	for (int o = 0; o < 20; o++) {
		int a = (int)(((o - p0) % 20 + 20) % 20);
		double e = 0;

		for (int i = a; i + 20 <= n; i += 20) {
			float x = 0, y = 0;

			for (int k = 0; k < 20; k++) {
				x += c->cr[i + k][MID];
				y += c->ci[i + k][MID];
			}
			e += x * x + y * y;
		}
		c->edge[o] = 0.98 * c->edge[o] + e / noise * n / (20.0 * ((n - a) / 20));
	}
	best = 0;
	for (int o = 1; o < 20; o++)
		if (c->edge[o] > c->edge[best])
			best = o;
	{
		double second = 0;

		for (int o = 0; o < 20; o++) {
			if (o != best && c->edge[o] > second)
				second = c->edge[o];
		}
		if (best != c->off && (!c->synced || c->edge[best] - c->edge[c->off] > 12)) {
			c->off = best;
			c->synced = false;
		}
		if (!c->synced && c->windows > 1 && best == c->off && c->edge[best] - second > 3.5 + 0.02 * c->edge[best])
			c->synced = true;
	}
	if (was != c->off) {
		c->firstbit = c->bits = 0;
		c->base = -1;
		c->sure = false;
		c->told = 0;
	}
	first = (int)(((c->off - p0) % 20 + 20) % 20);

	/* frequency: 5 ms sums, then whole bits for each step */
	for (int i = first; i + 20 <= n; i += 20)
		for (int k = 0; k < 4; k++, m++)
			for (int t = 0; t < TAPS; t++) {
				qr[m][t] = qi[m][t] = 0;
				for (int l = 0; l < 5; l++) {
					qr[m][t] += c->cr[i + 5 * k + l][t];
					qi[m][t] += c->ci[i + 5 * k + l][t];
				}
			}
	for (int f = -FN; f <= FN; f++) {
		complex float w[4];

		for (int k = 0; k < 4; k++)
			w[k] = cexpf(-2 * (float)M_PI * I * (float)(f * FSTEP) * 0.005f * k);
		for (int i = 0; i + 4 <= m; i += 4) {
			complex float z = 0;

			for (int k = 0; k < 4; k++)
				z += w[k] * (qr[i + k][MID] + I * qi[i + k][MID]);
			E[f + FN] += crealf(z) * crealf(z) + cimagf(z) * cimagf(z);
		}
	}
	best = 0;
	for (int f = 1; f <= 2 * FN; f++)
		if (E[f] > E[best])
			best = f;
	{
		/* fit a parabola through points 12 Hz apart, more robust than neighbours */
		int f = best < 3 ? 3 : best > 2 * FN - 3 ? 2 * FN - 3 : best;
		double a = E[f - 3], b = E[f], d = E[f + 3], q = a - 2 * b + d;

		df = (best - FN) * FSTEP;
		if (f == best && q < 0)
			df = (f - FN + 1.5 * (a - d) / q) * FSTEP;
	}
	for (int i = 0; i + 4 <= m; i += 4) {
		complex float z[TAPS] = { 0 };

		for (int k = 0; k < 4; k++) {
			complex float w = cexpf(-2 * (float)M_PI * I * (float)df * 0.005f * k);

			for (int t = 0; t < TAPS; t++)
				z[t] += w * (qr[i + k][t] + I * qi[i + k][t]);
		}
		for (int t = 0; t < TAPS; t++)
			T[t] += crealf(z[t]) * crealf(z[t]) + cimagf(z[t]) * cimagf(z[t]);
		/* history of the bits, turned to a common frequency within the window */
		{
			long j = (p0 + first + 5 * i - c->off) / 20;
			double a = -2 * M_PI * df * 0.005 * i;

			if (c->bits != j)
				c->firstbit = j;
			c->bit[j % NBITS] = z[MID] * (float)(1 / sqrt(noise)) * cexpf(I * (float)a);
			c->bits = j + 1;
		}
	}
	m /= 4;
	for (int t = 0; t < TAPS; t++)
		T[t] = T[t] / (m * noise) - 1;          /* signal to noise in 20 ms */
	snr = fmax(T[MID], fmax(T[MID - 1], T[MID + 1]));
	{
		double g = c->windows < 3 ? 1.0 / (c->windows + 1) : 0.25;

		c->snr += g * (snr - c->snr);
	}
	c->cn0 = 10 * log10(fmax(c->snr, 0.02) * 50);
	/* significant? The mean of m squares has the error 1 / sqrt(m) */
	c->weak = c->snr * sqrt(m) < 2.2 ? c->weak + 1 : 0;
	c->windows++;

	/* code: with a triangle the difference of the energies is 3 e at 1/4 chip and 2 e at 1/2 chip */
	snr = fmax(c->snr, 0.3);
	err = (T[MID + 1] - T[MID - 1]) / (3 * snr);
	if (fabs(err) > 0.15 || c->windows < 4)
		err = (T[MID + 2] - T[MID - 2]) / (2 * snr);
	err = fmax(-0.4, fmin(0.4, err)) * MS_TICKS / 1023;             /* ticks */
	r = SQ(MS_TICKS / 1023) * (1 + 2 * snr) / (9 * snr * snr * m) + SQ(0.05);
	c->var += SQ(0.02) + (c->windows < 4 ? 4 : 0);
	K = c->var / (c->var + r);
	c->var *= 1 - K;
	/* the position belongs to the middle of the window, and the frequency was wrong by df since its start */
	c->S += K * err + df / FREQL1 * MS_TICKS * n / 2;
	c->cycles -= K * err / KG_TICK * FREQL1;
	{
		double g = c->windows < 4 ? 1 : fmin(1, 0.35 + 0.05 * c->snr);

		c->F += g * df;
	}
	set_carrier(c);
	c->fill = 0;

	if (c->weak >= 8 || (c->weak >= 3 && c->windows < 8)) {
		drop(s, c);
		return;
	}
	if (c->synced && s->tnow > -1e9) {
		double t = s->tnow + (c->S - MS_TICKS * (c->p - c->off)) / KG_TICK - 0.077;     /* roughly the satellite's time at bit 0 */

		if (!c->sure)
			find_time(c, lround(t * 50), (int)(s->tunc * 50) + 605);        /* also two subframes farther: one beside the right one looks nearly the same */
	}
	bits_ready(s, c);
}

/* Once the edges of the bits are known a window ends with one: a bit that lay across the end was lost, and with it the unbroken row that the time is read from */
static int window_length(const struct chan *c)
{
	int lead = (int)(((c->off - (c->p - c->fill)) % 20 + 20) % 20);

	return c->windows < 3 ? WIN / 2 : c->synced && lead ? WIN - 20 + lead : WIN;
}
void kg_sdr_feed(struct kg_sdr *s, const uint8_t *raw, size_t n)
{
	while (n) {
		uint64_t at = s->n;
		size_t k = n < 4096 ? n : 4096;
		float e = 0;

		for (size_t i = 0; i < k; i++) {
			s->raw[(at + i) & (HIST - 1)] = raw[i];
			e += lre[raw[i]] * lre[raw[i]] + lim[raw[i]] * lim[raw[i]];
		}
		s->power += 0.002 * (e / k - s->power);
		s->n = at + k;
		raw += k;
		n -= k;
	}
	if (s->nfound) {
		pthread_mutex_lock(&s->lock);
		for (int i = 0; i < s->nfound; i++) {
			struct chan *c = NULL;
			struct found *f = &s->found[i];
			double go = 4.0 * s->n - 0.1 * KG_TICK, P = period(f->F);

			for (int j = 0; j < NCH; j++)
				if (!s->ch[j].prn)
					c = &s->ch[j];
			if (!c || s->tracked >> (f->prn - 1) & 1)
				continue;
			memset(c, 0, sizeof(*c));
			c->prn = f->prn;
			c->F = f->F;
			c->S = f->at + ceil((go - f->at) / P) * P;
			c->n0 = (uint64_t)ceil(c->S / 4);
			c->base = -1;
			c->var = SQ(MS_TICKS / 1023 / 4);
			set_carrier(c);
			s->tracked |= 1u << (f->prn - 1);
		}
		s->nfound = 0;
		pthread_mutex_unlock(&s->lock);
	}
	for (int j = 0; j < NCH; j++) {
		struct chan *c = &s->ch[j];

		while (c->prn && c->S + 1.01 * MS_TICKS + 1200 < 4.0 * s->n) {
			correlate(s, c);
			if (c->fill == window_length(c))
				window(s, c);
		}
	}
}

/* ---- search ---- */
struct job {
	struct kg_sdr *s;
	const struct aim *a;
	int n, ms, thread, threads;
	uint64_t end;
	double centre;
	struct found out[32];
};
#define SHIFTS 40
static void spectrum(const struct kg_sdr *s, double from, double f, float *xr, float *xi, float *t)
{
	double ph = f * from / KG_TICK, step = f * MS_TICKS / NFFT / KG_TICK;
	float a[64], b[64];

	for (int i = 0; i < 64; i++) {
		a[i] = cos(2 * M_PI * step * i);
		b[i] = -sin(2 * M_PI * step * i);
	}
	for (int i = 0; i < NFFT; i += 64) {
		double p = ph + step * i, w = 2 * M_PI * (p - floor(p));
		float pc = cos(w), ps = -sin(w);
		uint64_t acc = (uint64_t)((from + i * (MS_TICKS / NFFT)) / 4 * 65536), inc = (uint64_t)(MS_TICKS / NFFT / 4 * 65536);

		for (int j = 0; j < 64; j++) {          /* two bytes per point, nearly */
			uint64_t k = (acc + j * inc) >> 16;
			uint8_t u = s->raw[k & (HIST - 1)], v = s->raw[(k + 1) & (HIST - 1)];
			float r = lre[u] + lre[v], q = lim[u] + lim[v], wr = pc * a[j] - ps * b[j], wi = pc * b[j] + ps * a[j];

			xr[i + j] = r * wr - q * wi;
			xi[i + j] = r * wi + q * wr;
		}
	}
	fft(xr, xi, t, t + NFFT, false);
}

static void *search_some(void *arg)
{
	struct job *j = arg;
	float *m = NULL, *sp, *cs, *acc[32] = { 0 }, *br, *bi, *t, *c8, *s8;
	int lo[32], num[32], blocks = j->ms / COH, mine = 0;

	if (posix_memalign((void **)&m, 64, sizeof(float) * NFFT * (2 * 2 * COH + 2 * 32 + 2 * COH + 4 + 2)))
		return NULL;
	sp = m; cs = sp + 4 * COH * NFFT; br = cs + 64 * NFFT; bi = br + COH * NFFT; t = bi + COH * NFFT; c8 = t + 2 * NFFT; s8 = c8 + NFFT;
	for (int a = j->thread; a < j->n; a += j->threads) {
		const struct aim *w = &j->a[a];
		int k = 0;

		lo[a] = (int)floor((w->f - w->unc - j->centre) / 500 + 0.5);
		num[a] = (int)floor((w->f + w->unc - j->centre) / 500 + 0.5) - lo[a] + 1;
		if (num[a] > SHIFTS)
			num[a] = SHIFTS;
		acc[a] = calloc((size_t)num[a] * FINE * NFFT, sizeof(float));
		for (int i = 0; i < NFFT; i++) {
			k = i * 1023 / NFFT;
			cs[2 * a * NFFT + i] = code[w->prn][k];
			cs[(2 * a + 1) * NFFT + i] = 0;
		}
		fft(cs + 2 * a * NFFT, cs + (2 * a + 1) * NFFT, t, t + NFFT, false);
		mine++;
	}
	for (int b = 0; mine && b < blocks; b++) {
		double start = 4.0 * j->end - (blocks - b) * COH * MS_TICKS;

		for (int half = 0; half < 2; half++)
			for (int i = 0; i < COH; i++)
				spectrum(j->s, start + i * MS_TICKS, KG_IF + j->centre + 500 * half, sp + (2 * (i + COH * half)) * NFFT, sp + (2 * (i + COH * half) + 1) * NFFT, t);
		for (int a = j->thread; a < j->n; a += j->threads) {
			const float *restrict kr = cs + 2 * a * NFFT, *restrict ki = kr + NFFT;

			for (int q = 0; acc[a] && q < num[a]; q++) {
				int half = (lo[a] + q) & 1, shift = (lo[a] + q - half) / 2, move;
				double F = j->centre + 500 * (lo[a] + q);

				for (int i = 0; i < COH; i++) {
					const float *restrict xr = sp + (2 * (i + COH * half)) * NFFT, *restrict xi = xr + NFFT;
					float *restrict yr = br + i * NFFT, *restrict yi = bi + i * NFFT;

					for (int part = 0; part < 2; part++) {  /* a shift of the spectrum by whole kHz */
						int at = ((shift % NFFT) + NFFT) % NFFT, x0 = part ? 0 : at, y0 = part ? NFFT - at : 0, len = part ? at : NFFT - at;

						for (int k = 0; k < len; k++) {
							float r = xr[x0 + k], v = xi[x0 + k], cr = kr[y0 + k], ci = ki[y0 + k];

							yr[y0 + k] = r * cr + v * ci;
							yi[y0 + k] = v * cr - r * ci;
						}
					}
					fft(yr, yi, t, t + NFFT, true);
				}
				/* the code moves with the Doppler: add up along it */
				move = (int)lround(F / FREQL1 * NFFT * COH * (b - blocks));
				move = ((move % NFFT) + NFFT) % NFFT;
				for (int f = 0; f < FINE; f++) {
					float *restrict e = acc[a] + ((size_t)q * FINE + f) * NFFT;

					memset(c8, 0, NFFT * sizeof(float));
					memset(s8, 0, NFFT * sizeof(float));
					for (int i = 0; i < COH; i++) {
						double w = -2 * M_PI * (f - FINE / 2 + 0.5) * 62.5 * 1e-3 * i;
						float wc = cos(w), ws = sin(w);
						const float *restrict yr = br + i * NFFT, *restrict yi = bi + i * NFFT;

						for (int k = 0; k < NFFT; k++) {
							c8[k] += yr[k] * wc - yi[k] * ws;
							s8[k] += yr[k] * ws + yi[k] * wc;
						}
					}
					for (int k = 0; k < NFFT - move; k++)
						e[k] += c8[k + move] * c8[k + move] + s8[k + move] * s8[k + move];
					for (int k = NFFT - move; k < NFFT; k++)
						e[k] += c8[k + move - NFFT] * c8[k + move - NFFT] + s8[k + move - NFFT] * s8[k + move - NFFT];
				}
			}
		}
	}
	for (int a = j->thread; a < j->n; a += j->threads) {
		float top = 0;
		size_t where = 0, cells = (size_t)num[a] * FINE * NFFT;
		double sum = 0, sd, z;
		struct found *o = &j->out[a];

		if (!acc[a])
			continue;
		for (size_t i = 0; i < cells; i++) {
			sum += acc[a][i];
			if (acc[a][i] > top) {
				top = acc[a][i];
				where = i;
			}
		}
		sum /= cells;
		sd = sum / sqrt(blocks);
		z = (top - sum) / sd;
		o->prn = j->a[a].prn;
		o->z = z;
		o->F = j->centre + 500 * (lo[a] + (int)(where / NFFT / FINE)) + ((int)(where / NFFT % FINE) - FINE / 2 + 0.5) * 62.5;
		/* the start of a period, at the end of the data */
		o->at = 4.0 * j->end + (where % NFFT) * (MS_TICKS / NFFT);
		free(acc[a]);
	}
	free(m);
	return NULL;
}

int kg_sdr_search(struct kg_sdr *s, int ms, int threads)
{
	struct aim a[32];
	static struct job job[8];
	pthread_t th[8];
	int n = 0, got = 0;
	double lo = 1e9, hi = -1e9;
	uint64_t end = s->n;

	if (threads > 8)
		threads = 8;
	if (end < (ms + 100) * MS_TICKS / 4 || ms > 4000)
		return 0;
	pthread_mutex_lock(&s->lock);
	for (int i = 0; i < s->naim; i++)
		if (!(s->tracked >> (s->aim[i].prn - 1) & 1)) {
			a[n++] = s->aim[i];
			lo = fmin(lo, s->aim[i].f);
			hi = fmax(hi, s->aim[i].f);
		}
	pthread_mutex_unlock(&s->lock);
	if (!n)
		return 0;
	for (int t = 0; t < threads; t++) {
		memset(&job[t], 0, sizeof(job[t]));
		job[t] = (struct job){ .s = s, .a = a, .n = n, .ms = ms, .thread = t, .threads = threads, .end = end, .centre = (lo + hi) / 2 };
		if (threads > 1)
			pthread_create(&th[t], NULL, search_some, &job[t]);
		else
			search_some(&job[t]);
	}
	for (int t = 0; threads > 1 && t < threads; t++)
		pthread_join(th[t], NULL);
	pthread_mutex_lock(&s->lock);
	for (int i = 0; i < n; i++) {
		struct found *f = &job[i % threads].out[i];
		/* the largest of so many cells of noise alone */
		double cells = NFFT * FINE * (2 * a[i].unc / 500 + 1), b = ms / COH, need = sqrt(2 * log(cells)) * (1 + 0.45 * sqrt(2 * log(cells)) / sqrt(b)) + 1.2;

		if (getenv("KG_SEARCH"))
			fprintf(stderr, "search G%02d: %.1f of %.1f at %.0f Hz\n", f->prn, f->z, need, f->F);
		if (f->prn && f->z > need && s->nfound < 32) {
			s->found[s->nfound++] = *f;
			got++;
		}
	}
	pthread_mutex_unlock(&s->lock);
	return got;
}

/* ---- connection to the engine ---- */
void kg_sdr_plan(struct kg_sdr *s, const struct kg_engine *e)
{
	uint64_t clock = kg_sdr_clock(s);
	gtime_t t = kg_time(e, clock);
	double unc = 0, clk = (e->run ? e->x[X_D] / CLIGHT : e->coff) * FREQL1, cunc = e->run ? 60 : e->cunc, ref = 0, best = 0;
	const double *p = kg_where(e, &unc);
	struct aim a[32];
	int n = 0, known = 0;

	for (int i = 1; i <= 32; i++)
		known += !!e->nav.nav.eph[satno(SYS_GPS, i) - 1].sat;
	for (int i = 1; i <= 32; i++) {
		struct kg_view v;
		int sat = satno(SYS_GPS, i);

		a[n] = (struct aim){ .prn = i, .f = clk, .unc = 4500 + cunc, .delay = 0.077 };
		if (t.time && p && kg_orbit(&e->nav, sat, t)) {
			if (!kg_look(e, sat, t, p, &v) || v.el < -unc / 111e3)
				continue;
			a[n] = (struct aim){ i, clk - v.freq, cunc + 30 + unc * 1.1e-3, v.delay, true };
		} else if (known >= 20 && !e->nav.nav.eph[sat - 1].sat) {
			continue;               /* nearly all others have an orbit: this one does not exist */
		}
		n++;
	}
	/* a tracked satellite tells the error of the clock */
	for (int j = 0; j < NCH; j++)
		for (int i = 0; s->ch[j].prn && s->ch[j].windows > 2 && i < n; i++)
			if (a[i].prn == s->ch[j].prn && a[i].seen && s->ch[j].cn0 > best) {
				best = s->ch[j].cn0;
				ref = s->ch[j].F - a[i].f;
			}
	pthread_mutex_lock(&s->lock);
	s->naim = n;
	for (int i = 0; i < n; i++) {
		s->aim[i] = a[i];
		if (best && a[i].seen) {
			s->aim[i].f += ref;
			s->aim[i].unc = 60 + 2 * unc * 1.1e-3;
		} else if (best) {
			s->aim[i].unc = 4500 + cunc;
		}
	}
	pthread_mutex_unlock(&s->lock);
	if (t.time) {
		s->tnow = time2gpst(t, NULL) - (double)clock / KG_TICK;
		s->tunc = fmin(e->tunc, 10) + 0.02;
	}
}

static void le(uint8_t *p, uint64_t v, int n) { while (n--) { *p++ = v; v >>= 8; } }

size_t kg_sdr_measure(struct kg_sdr *s, const struct kg_engine *e, uint8_t *out, size_t cap)
{
	uint64_t clock = kg_sdr_clock(s);
	gtime_t t = kg_time(e, clock);
	double unc;
	const double *p = kg_where(e, &unc);
	int n = 0;

	memset(out, 0, cap);
	le(out, 0x15d0, 2);
	le(out + 4, clock, 8);
	for (int j = 0; j < NCH && 16 + 116u * (n + 1) <= cap; j++) {
		struct chan *c = &s->ch[j];
		uint8_t *r = out + 16 + 116 * n;
		double P, k, at, whole;
		long ms = -1;
		int flags = 1;
		struct kg_view v;

		if (!c->prn || c->windows < 5 || c->snr < 0.15 || (!c->sure && c->cn0 < 18))       /* so weak and without a time of its own: often no satellite at all */
			continue;
		P = period(c->F);
		k = floor((clock - c->S) / P);
		at = c->S + k * P;
		if (c->sure) {
			ms = c->base + c->p + (long)k;
			flags |= 0x28;
		} else if (c->synced && t.time) {       /* the bit edge from the signal, the rest from our time */
			double delay = p && kg_look(e, satno(SYS_GPS, c->prn), t, p, &v) ? v.delay : 0.077;
			double want = (time2gpst(t, NULL) - (clock - at) / KG_TICK - delay) * 1e3;
			long in = ((c->p + (long)k - c->off) % 20 + 20) % 20;

			ms = in + 20 * lround((want - in) / 20);
			flags |= 0x20;
		}
		ms = (ms + 604800000) % 604800000;
		whole = floor(at);
		r[0] = c->prn;
		le(r + 2, flags, 2);
		le(r + 4, (uint32_t)(uint64_t)whole, 4);
		r[8] = (uint8_t)((at - whole) * 128);
		le(r + 0x18, (uint32_t)(int32_t)lround((KG_IF + c->F) / KG_NCO), 4);
		if (flags & 0x20) {
			r[0x1e] = ms % 20;
			le(r + 0x20, ms / 20, 4);
		}
		le(r + 0x24, (uint32_t)(int32_t)floor(c->cycles), 4);
		le(r + 0x28, (uint32_t)(int32_t)lround(c->cycles * 1024), 4);
		le(r + 0x42, (int)(c->cn0 * 10 + 0.5), 2);
		n++;
	}
	out[12] = n;
	return 16 + 116u * n;
}

bool kg_sdr_words(struct kg_sdr *s, uint8_t *out, size_t *len)
{
	if (s->whead == s->wtail)
		return false;
	*len = s->words[s->wtail % 32].len;
	memcpy(out, s->words[s->wtail % 32].d, *len);
	s->wtail++;
	return true;
}

int kg_sdr_state(struct kg_sdr *s, char *out, size_t cap)
{
	int o = 0;

	out[0] = 0;
	for (int j = 0; j < NCH && o < (int)cap - 60; j++) {
		struct chan *c = &s->ch[j];

		if (c->prn)
			o += snprintf(out + o, cap - o, "G%02d %.0f%s %.0fHz ", c->prn, c->cn0, c->sure ? "t" : c->synced ? "b" : "", c->F);
	}
	return o;
}
