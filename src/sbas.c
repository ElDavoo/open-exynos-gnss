/* SPDX-License-Identifier: MIT */
/*
 * Looks for SBAS satellites in raw samples and reads their messages. From RTCA DO-229 (signal, messages) and IS-GPS-200 (codes). No such satellite could be received where this was written: tested
 * with simulated signals (test/sbas.c) and with recordings of others.
 */
#include "sbas.h"
#include "fft.h"
#include "kgnss.h"
#include <math.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

#define PERIOD (KG_TICK * 1e-3)
#define FS (KG_TICK / 4)                /* bytes per second, two samples each: 4 per chip */
#define CHIP (PERIOD / 1023)
enum { BYTES = 4092, B = 64 };
#define FSTEP 200.0             /* 2 ms are added in phase: 0.6 dB less at 100 Hz */
/* The two samples of a byte count for the moment between them (1 tick), and 1023 times 4 bytes are a quarter of a byte less than a period (half of that on average) */
#define BESIDE 1.5

/* IS-GPS-200, table 3-IIa: the delay of G2 for the codes 120 to 158 and 183 to 191 */
static const uint16_t delay[SBAS_N] = { 145, 175, 52, 21, 237, 235, 886, 657, 634, 762, 355, 1012, 176, 603, 130, 359, 595, 68, 386, 797, 456, 499, 883, 307, 127, 211, 121, 118, 163, 628, 853, 484, 289,
	811, 202, 1021, 463, 568, 904, /* 183 to 191 */ 144, 476, 193, 109, 445, 291, 87, 399, 292 };
/* Where they are said to stand (L1 C/A PRN code assignments, gps.gov, January 2026; 999: not said). They are moved now and then: this only decides which ones are looked for first */
static const struct { int prn; float lon; const char *name; } known[] = {
	{ 120, 999, "ANGA" }, { 121, -5, "EGNOS" }, { 122, 143.5, "SouthPAN" }, { 123, 31.5, "EGNOS" }, { 124, 178, "SouthPAN" }, { 125, -16, "SDCM" }, { 127, 55, "GAGAN" },
	{ 128, 83, "GAGAN" }, { 129, 90.5, "MSAS" }, { 130, 140, "BDSBAS" }, { 131, -117, "WAAS" }, { 132, 93.5, "GAGAN" }, { 133, -129, "WAAS" }, { 134, 91.5, "KASS" },
	{ 135, -125, "WAAS" }, { 136, 5, "EGNOS" }, { 137, 127, "MSAS" }, { 138, -117, "WAAS" }, { 139, -175, "MSAS" }, { 140, 95, "SDCM" }, { 141, 167, "SDCM" }, { 142, 116, "KASS" },
	{ 143, 110.5, "BDSBAS" }, { 144, 80, "BDSBAS" }, { 145, 38.2, "Pak-SBAS" }, { 147, 999, "ANGA" }, { 148, -24.8, "A-SBAS" }, { 150, 13, "EGNOS" }, { 158, -53.9, "UK SBAS" },
	/* the others of QZSS move around this longitude, up to 40 degrees north and south */
	{ 184, 135, "QZSS" }, { 185, 135, "QZSS" }, { 186, 135, "QZSS" }, { 187, 135, "QZSS" }, { 188, 135, "QZSS" }, { 189, 127, "QZSS" }, { 190, 90.5, "QZSS" },
};
const char *kg_sbas_name(int prn)
{
	for (size_t i = 0; i < sizeof(known) / sizeof(*known); i++)
		if (known[i].prn == prn)
			return known[i].name;
	return "SBAS";
}
double kg_sbas_longitude(int prn)
{
	for (size_t i = 0; i < sizeof(known) / sizeof(*known); i++)
		if (known[i].prn == prn)
			return known[i].lon;
	return 999;
}
double kg_sbas_elevation(int prn, const double *pos, double *az)
{
	double lon = kg_sbas_longitude(prn) * D2R, s[3] = { 42164e3 * cos(lon), 42164e3 * sin(lon), 0 }, los[3], llh[3], azel[2];

	if (lon > 2 * PI)
		return 90;
	geodist(s, pos, los);
	ecef2pos(pos, llh);
	satazel(llh, los, azel);
	if (az)
		*az = azel[0] * R2D;
	return azel[1] * R2D;
}

static int8_t code[SBAS_N][1023];
static float lre[256], lim[256], spec[SBAS_N][2][NFFT];
static pthread_once_t once = PTHREAD_ONCE_INIT;
static void tables(void)
{
	static const float lev[4] = { 1, 3, -1, -3 };
	uint8_t g1[1023], g2[1023];
	unsigned a = 0x3ff, b = 0x3ff;          /* bit 0: stage 1 */

	for (int i = 0; i < 1023; i++) {
		g1[i] = a >> 9;
		g2[i] = b >> 9;
		a = (a << 1 | ((a >> 2 ^ a >> 9) & 1)) & 0x3ff;
		b = (b << 1 | ((b >> 1 ^ b >> 2 ^ b >> 5 ^ b >> 7 ^ b >> 8 ^ b >> 9) & 1)) & 0x3ff;
	}
	for (int v = 0; v < 256; v++) {
		lre[v] = lev[v & 3] + lev[v >> 4 & 3];
		lim[v] = lev[v >> 2 & 3] + lev[v >> 6];
	}
	kg_fft_init();
	for (int p = 0; p < SBAS_N; p++) {
		float yr[NFFT], yi[NFFT];

		for (int i = 0; i < 1023; i++)
			code[p][i] = g1[i] ^ g2[(i + 1023 - delay[p]) % 1023] ? -1 : 1;
		for (int i = 0; i < NFFT; i++) {
			spec[p][0][i] = code[p][i * 1023 / NFFT];
			spec[p][1][i] = 0;
		}
		kg_fft(spec[p][0], spec[p][1], yr, yi, false);
	}
}
void kg_sbas_code(int prn, int8_t c[1023])
{
	pthread_once(&once, tables);
	memcpy(c, code[kg_sbas_index(prn)], 1023);
}

/* ---- search ---- */
/* the spectrum of a millisecond from tick 'at' on; the phase of the carrier counts from tick t0 */
static void spectrum(const uint8_t *raw, uint64_t mask, double at, double len, double t0, double f, float *xr, float *xi)
{
	float yr[NFFT], yi[NFFT];
	double each = len / 4 / NFFT, x = at / 4;
	uint32_t ph = (uint32_t)(int64_t)llrint(fmod(f / KG_TICK * (at - t0), 1.0) * 4294967296.0), step = (uint32_t)(int32_t)lrint(f / KG_TICK * len / NFFT * 4294967296.0);

	for (int i = 0; i < NFFT; i++, ph += step) {
		uint64_t a = (uint64_t)(x + i * each);
		uint8_t u = raw[a & mask], v = raw[(a + 1) & mask];
		float r = lre[u] + lre[v], q = lim[u] + lim[v], c = kg_fft_cos[ph >> 21], s = kg_fft_sin[ph >> 21];     /* sin: negative */

		xr[i] = r * c - q * s;
		xi[i] = r * s + q * c;
	}
	kg_fft(xr, xi, yr, yi, false);
}
bool kg_sbas_find(const uint8_t *raw, uint64_t mask, uint64_t end, int ms, int prn, double freq, int steps, struct kg_sbas_hit *h)
{
	/* Two periods are added up in phase, then the energies. A symbol has two periods: two sets, one for each possible beginning. Where in the period it begins is not known, so in the worst case a
	 * quarter of the time belongs to the neighbour and 2 dB are lost */
	float (*e)[NFFT] = malloc(2 * sizeof(*e)), (*x)[2][NFFT] = malloc(2 * sizeof(*x)), *zr = malloc(4 * NFFT * sizeof(float)), *zi = zr + NFFT, *t = zi + NFFT;
	const float *cr, *ci;
	double best = 0;

	pthread_once(&once, tables);
	memset(h, 0, sizeof(*h));
	if (!e || !x || !zr || kg_sbas_index(prn) < 0 || 4.0 * end < (ms + 2) * PERIOD)
		goto out;
	cr = spec[kg_sbas_index(prn)][0];
	ci = spec[kg_sbas_index(prn)][1];
	for (int k = 0; k < steps; k++) {
		double F = freq + (k - steps / 2) * FSTEP, len = PERIOD * (1 + F / FREQL1), t0 = 4.0 * end - (ms + 1) * len;

		memset(e, 0, 2 * sizeof(*e));
		for (int m = 0; m < ms; m++) {
			float (*n)[NFFT] = x[m & 1], (*o)[NFFT] = x[~m & 1];

			spectrum(raw, mask, t0 + m * len, len, t0, KG_IF + F, n[0], n[1]);
			if (!m)
				continue;
			for (int i = 0; i < NFFT; i++) {
				float r = n[0][i] + o[0][i], q = n[1][i] + o[1][i];

				zr[i] = r * cr[i] + q * ci[i];
				zi[i] = q * cr[i] - r * ci[i];
			}
			kg_fft(zr, zi, t, t + NFFT, true);
			for (int i = 0; i < NFFT; i++)
				e[m & 1][i] += zr[i] * zr[i] + zi[i] * zi[i];
		}
		for (int q = 0; q < 2; q++) {
			double sum = 0, sq = 0, sd, z;
			int top = 0;

			for (int i = 0; i < NFFT; i++) {
				sum += e[q][i];
				sq += (double)e[q][i] * e[q][i];
				if (e[q][i] > e[q][top])
					top = i;
			}
			sum /= NFFT;
			sd = fmax(sqrt(fmax(sq / NFFT - sum * sum, 0)), sum / sqrt(ms / 2));
			z = (e[q][top] - sum) / sd;
			if (z > best) {
				float l = e[q][(top + NFFT - 1) % NFFT] - sum, r = e[q][(top + 1) % NFFT] - sum, c = e[q][top] - sum;
				double d = l > r ? -0.5 * (l / c) / (1 + l / c) : 0.5 * (r / c) / (1 + r / c);

				best = z;
				h->sigma = z;
				h->cn0 = 10 * log10(fmax((e[q][top] - sum) / sum, 1e-3) / 0.002);
				h->freq = F;
				/* the correlation says by how much the code is late. The last whole period that began before the end */
				h->tick = t0 + (top + d) / NFFT * len + (ms - 1) * len;
			}
		}
	}
out:
	free(e); free(x); free(zr);
	return h->sigma > 7.5;
}

/* ---- messages ---- */
uint32_t kg_sbas_crc(const uint8_t bits[32])
{
	uint32_t c = 0;

	for (int i = 0; i < 226; i++) {
		c ^= (uint32_t)(bits[i >> 3] >> (7 - (i & 7)) & 1) << 23;
		c = c & 0x800000 ? (c << 1 ^ 0x1864cfb) & 0xffffff : c << 1;
	}
	return c;
}
/* rate 1/2, constraint length 7, polynomials 171 and 133; the newest bit is the highest of the seven */
void kg_sbas_encode(uint8_t *state, const uint8_t bits[32], uint8_t sym[500])
{
	for (int i = 0; i < 250; i++) {
		int r = (bits[i >> 3] >> (7 - (i & 7)) & 1) << 6 | *state;

		sym[2 * i] = __builtin_parity(r & 0171);
		sym[2 * i + 1] = __builtin_parity(r & 0133);
		*state = r >> 1;
	}
}
enum { LEAD = 40, TAIL = 40, BITS = 2 * 250 + LEAD + TAIL };    /* neighbours, so that the ends are right, too */
/* n bits from symbol 'from' on; the state before and after is not known */
static void viterbi(const struct kg_sbasnav *s, int64_t from, int n, uint8_t *out)
{
	uint8_t way[BITS][64];
	float m[64] = { 0 }, o[64];
	int st = 0;

	for (int i = 0; i < n; i++) {
		float a = s->sym[(from + 2 * i) % SBAS_SYM], b = s->sym[(from + 2 * i + 1) % SBAS_SYM];

		for (int t = 0; t < 64; t++) {
			int r = (t >> 5) << 6 | (t << 1 & 63);
			float v0 = m[r & 63] + (__builtin_parity(r & 0171) ? -a : a) + (__builtin_parity(r & 0133) ? -b : b), v1;

			r |= 1;
			v1 = m[r & 63] + (__builtin_parity(r & 0171) ? -a : a) + (__builtin_parity(r & 0133) ? -b : b);
			way[i][t] = (t << 1 & 63) | (v1 > v0);
			o[t] = v1 > v0 ? v1 : v0;
		}
		memcpy(m, o, sizeof(m));
	}
	for (int t = 1; t < 64; t++)
		if (m[t] > m[st])
			st = t;
	for (int i = n - 1; i >= 0; i--) {
		out[i] = st >> 5;
		st = way[i][st];
	}
}
/* 250 bits: does a message begin here? The sign of all bits is not known */
static bool message(const uint8_t *b, uint8_t out[32])
{
	unsigned p = 0, w = 0;
	int inv;

	for (int i = 0; i < 8; i++)
		p = p << 1 | b[i];
	if (p == 0x53 || p == 0x9a || p == 0xc6)
		inv = 0;
	else if (p == 0xac || p == 0x65 || p == 0x39)
		inv = 1;
	else
		return false;
	memset(out, 0, 32);
	for (int i = 0; i < 250; i++)
		out[i >> 3] |= (b[i] ^ inv) << (7 - (i & 7));
	for (int i = 226; i < 250; i++)
		w = w << 1 | (b[i] ^ inv);
	return kg_sbas_crc(out) == w;
}
static void take(struct kg_sbasnav *s, int64_t at, const uint8_t m[32])
{
	s->good++;
	s->silent = 0;
	s->next = at + 500;
	s->epoch = s->when[at % SBAS_SYM] - BESIDE;
	s->epoch_n = s->odd + 2 * at;
	if (s->message)
		s->message(s->arg, s->prn, s->epoch, m);
}
static void symbols(struct kg_sbasnav *s)
{
	uint8_t b[BITS], m[32];

	if (s->next >= 0) {
		if (s->nsym < s->next + 500 + 2 * TAIL)
			return;
		if (s->next < 2 * LEAD) {
			s->next += 500;
			return;
		}
		viterbi(s, s->next - 2 * LEAD, 250 + LEAD + TAIL, b);
		if (message(b + LEAD, m)) {
			take(s, s->next, m);
			return;
		}
		s->bad++;
		s->next += 500;
		if (++s->silent >= 10)
			s->next = -1;
	} else if (s->nsym >= 2 * BITS + 2 && s->nsym % 250 == 0) {
		for (int o = 0; o < 2; o++) {
			int64_t from = s->nsym - 2 * BITS - o;

			viterbi(s, from, BITS, b);
			for (int i = LEAD; i < LEAD + 250; i++)
				if (message(b + i, m)) {
					take(s, from + 2 * i, m);
					return;
				}
		}
		if (++s->silent > 40)           /* 20 s without any message */
			s->lost = true;
	}
}

/* ---- tracking ---- */
/* The sums of one period: half a chip early, in its place, late, and the noise six chips beside it. Returns how far the first byte is behind the begin of the period, in chips */
static double sums(const uint8_t *raw, uint64_t mask, const int8_t *c, double at, double ph, double f, float out[4][2])
{
	enum { ROOM = BYTES + 40 + B };
	static const int8_t shift[4] = { -2, 0, 2, 26 };
	float yr[ROOM], yi[ROOM], tc[B], ts[B];
	uint64_t a = (uint64_t)floor(at / 4 + 0.5), from = a - 2;
	double step = f / FS;

	ph += f / KG_TICK * (4.0 * (double)from + 1 - at);      /* the middle of the two samples of a byte */
	for (int i = 0; i < B; i++) {
		tc[i] = cos(2 * M_PI * step * i);
		ts[i] = -sin(2 * M_PI * step * i);
	}
	for (int i = 0; i < BYTES + 40; i += B) {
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
	for (int q = 0; q < 4; q++) {
		const float *restrict r = yr + 2 + shift[q], *restrict i = yi + 2 + shift[q];
		float x = 0, y = 0;

		for (int k = 0; k < 1023; k++) {
			x += c[k] * (r[4 * k] + r[4 * k + 1] + r[4 * k + 2] + r[4 * k + 3]);
			y += c[k] * (i[4 * k] + i[4 * k + 1] + i[4 * k + 2] + i[4 * k + 3]);
		}
		out[q][0] = x;
		out[q][1] = y;
	}
	return (4.0 * (double)a - at) / CHIP;
}
void kg_sbasnav_start(struct kg_sbasnav *s, int prn, double tick, double freq)
{
	void (*m)(void *, int, double, const uint8_t *) = s->message;
	void *arg = s->arg;

	pthread_once(&once, tables);
	memset(s, 0, sizeof(*s));
	s->message = m;
	s->arg = arg;
	s->prn = prn;
	s->at = s->start = tick;
	s->freq = freq;
	s->next = -1;
}
/*
 * The first second: its symbols times themselves have no sign any more and turn with twice what the frequency is wrong. The strongest line with both possible beginnings of
 * the symbols, tells everything the loop needs. Then the second is done again with that.
 */
static bool pull_in(struct kg_sbasnav *s)
{
	enum { STEPS = 1000 };                  /* a quarter of a Hz */
	double best = 0, f = 0, ph = 0, mean = 0;

	for (int o = 0; o < 2; o++) {
		float sq[SBAS_FIRST][2];
		double cr = 0, ci = 0, rough, c1, d1;

		/* The line comes again every 250 Hz. How far the signal turns between the two halves of its symbols tells which one it is */
		for (int i = 0; i < SBAS_FIRST; i++) {
			const float *a = s->first[2 * i + o], *b = s->first[2 * i + 1 + o];

			cr += a[0] * b[0] + a[1] * b[1];
			ci += a[0] * b[1] - a[1] * b[0];
		}
		rough = atan2(ci, cr) / (2 * M_PI) * 1000;
		c1 = cos(2 * M_PI * rough * 0.001);
		d1 = -sin(2 * M_PI * rough * 0.001);
		for (int i = 0; i < SBAS_FIRST; i++) {
			const float *a = s->first[2 * i + o], *b = s->first[2 * i + 1 + o];
			double r = a[0] + b[0] * c1 - b[1] * d1, q = a[1] + b[0] * d1 + b[1] * c1, w = 2 * M_PI * 2 * rough * 0.002 * i, x = r * r - q * q, y = 2 * r * q;

			sq[i][0] = x * cos(w) + y * sin(w);
			sq[i][1] = y * cos(w) - x * sin(w);
			mean += r * r + q * q;
		}
		for (int k = -STEPS / 2; k < STEPS / 2; k++) {
			double w = 2 * M_PI * 2 * k * 0.25 * 0.002, c = cos(w), d = -sin(w), x = 1, y = 0, sr = 0, si = 0, p, t;

			for (int i = 0; i < SBAS_FIRST; i++) {
				sr += sq[i][0] * x - sq[i][1] * y;
				si += sq[i][0] * y + sq[i][1] * x;
				t = x * c - y * d;
				y = x * d + y * c;
				x = t;
			}
			p = hypot(sr, si);
			if (p > best) {
				best = p;
				f = rough + k * 0.25;
				ph = atan2(si, sr) / (4 * M_PI);
				s->odd = o;
			}
		}
	}
	/* noise alone gives about 4.5 times mean / (2 sqrt(N)) somewhere */
	if (best < 6 * mean / 2 / sqrt(SBAS_FIRST))
		return false;
	{
		double len = PERIOD * (1 + s->freq / FREQL1);

		/* 'ph' belongs to the middle of the first period of the first symbol */
		s->phase = ph - f * (s->odd + 0.5) * len / KG_TICK;
		s->phase -= floor(s->phase);
		s->freq += f;
		s->at = s->start;
		s->n = 0;
		s->early = s->late = s->side = s->noise = s->power = 0;
	}
	return true;
}
double kg_sbasnav_place(const struct kg_sbasnav *s) { return s->at - BESIDE; }
void kg_sbasnav_feed(struct kg_sbasnav *s, const uint8_t *raw, uint64_t mask, uint64_t end)
{
	while (!s->lost) {
		double len = PERIOD * (1 + s->freq / FREQL1), f = KG_IF + s->freq, x;
		float z[4][2];

		if ((uint64_t)((s->at + len) / 4) + B + 40 > end || s->at < 16)
			return;
		x = sums(raw, mask, code[kg_sbas_index(s->prn)], s->at, s->phase, f, z);
		if (!s->locked) {
			s->first[s->n][0] = z[1][0];
			s->first[s->n][1] = z[1][1];
			s->phase += f / KG_TICK * len;
			s->phase -= floor(s->phase);
			s->at += len;
			if (++s->n == 2 * SBAS_FIRST + 1) {
				if (pull_in(s))
					s->locked = true;
				else
					s->lost = true;
			}
			continue;
		}
		{
			double pr = z[1][0], pi = z[1][1], w = s->n < 500 ? 0.01 : 0.002, p = hypot(pr, pi) + 1e-9;

			/* along the signal, so that the noise beside it does not count */
			s->early += ((z[0][0] * pr + z[0][1] * pi) / p - s->early) * w;
			s->late += ((z[2][0] * pr + z[2][1] * pi) / p - s->late) * w;
			s->side += (x - s->side) * w;
			s->noise += ((z[3][0] * z[3][0] + z[3][1] * z[3][1]) / 2 - s->noise) * (s->n < 200 ? 1.0 / (s->n + 1) : 0.005);
		}
		if ((s->n & 1) == s->odd && s->n >= s->odd) {
			s->when[s->nsym % SBAS_SYM] = s->at;
			s->si = z[1][0];
			s->sq = z[1][1];
		} else if (s->n > s->odd) {
			double r = s->si + z[1][0], q = s->sq + z[1][1], d = atan2(r < 0 ? -q : q, fabs(r)) / (2 * M_PI), T = 0.002,
			       /* Hz: real oscillators wander, so as fast as the noise allows */
			       bw = s->nsym < 250 ? 10 : fmax(6, fmin(20, 6 + (s->cn0 - 29) * 1.6)), wn = bw / 0.53;

			s->freq += d * wn * wn * T;     /* second order, damping 0.707 */
			s->phase += d * 1.414 * wn * T;
			s->power += ((r * r - q * q) / 4 - s->power) * (s->nsym < 250 ? 1.0 / (s->nsym + 1) : 0.004);  /* the amplitude of a period, squared */
			s->sym[s->nsym % SBAS_SYM] = r;
			s->nsym++;
			s->cn0 = 10 * log10(fmax(s->power / (2 * s->noise + 1e-9), 1e-3) * 1000);
			symbols(s);
			if (s->nsym > 1000 && s->cn0 < 18)
				s->lost = true;
		}
		s->phase += f / KG_TICK * len;
		s->phase -= floor(s->phase);
		s->at += len;
		s->n++;
		if (s->n % 100 == 0 && s->n >= 200) {   /* the code: at half a chip half of the signal is left on both sides */
			double top = sqrt(fmax(s->power, s->noise / 8)), e = (s->late - s->early) / (2 * top) + s->side;

			s->at += fmax(-0.1, fmin(0.1, e * (s->n < 2000 ? 0.4 : 0.1))) * CHIP;
		}
	}
}
