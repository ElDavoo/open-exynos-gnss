/* SPDX-License-Identifier: MIT */
/*
 * NavIC on L1 in raw samples, after ISRO-NAVIC-ICD-SPS-L1-1.0 (August 2023). Two signals on the same carrier, each with a code of 10230 chips in 10 ms and the square wave of BOC(1,1): a pilot
 * with a second code of 1800 signs in 18 s, and a quarter of a turn beside it the message with 100 symbols per second. The BOC(6,1) part lies outside of what the radio lets through.
 */
#include "navic.h"
#include "fft.h"
#include "kgnss.h"
#include "../third_party/PocketSDR/pocket_sdr.h"
#include <math.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

#define PERIOD (KG_TICK * 1e-2)
#define FS (KG_TICK / 4)
#define CHIP (KG_TICK / 1.023e6)
enum { CHIPS = 10230, BIG = 32768, BYTES = 4092, B = 64, OVER = 1800 };
#define BESIDE 1.5                      /* ticks, see sbas.c */

/* tables 7, 8 and 9: what the shift registers begin with */
static const uint64_t reg[2][2][IRN_N] = { { {   /* the message */
	00061727026503255544, 01660130752435362260, 00676457016477551225, 01763467705267605701,
	01614265052776007236, 01446113457553463523, 01467417471470124574, 00022513456555401603,
	00004420115402210365, 00072276243316574510, 01632356715721616750, 01670164755420300763,
	01752127524253360255, 00262220014044243135, }, {
	00377627103341647600, 00047555332635133703, 00570574070736102152, 00511013576745450615,
	01216243446624447775, 00176452272675511054, 00151055342317137706, 01127720116046071664,
	00514407436155575524, 00253070462740453542, 00573371306324706336, 01315135317732077306,
	01170303027726635012, 01637171270537414673, } }, { { /* the pilot */
	00227743641272102303, 00603070242564637717, 00746325144437416120, 00023763714573206044,
	00155575663373106723, 00022277536552741033, 00137757627072411730, 00413034001670700216,
	00501123675324707024, 00013727517464264567, 00663351450332761127, 01450710073416110356,
	01716542347100366110, 00743601273016301212, }, {
	01667217344450257245, 00300642746017221737, 00474006332201753645, 00613606702460402137,
	01465531713404064713, 01063646422557130427, 01066060465055002004, 00225574416605070652,
	01733560674073230405, 01116277147142260461, 00152604753526345370, 01110300535412261305,
	01046105227571557243, 01020346561064461527, } } };
static const uint8_t reg_c[2][IRN_N] = { { 20, 20, 6, 20, 20, 6, 20, 6, 6, 6, 20, 6, 20, 6 }, { 8, 0, 8, 0, 8, 8, 0, 8, 0, 0, 0, 8, 8, 0 } };
static const uint16_t reg_o[2][IRN_N] = { { 443, 488, 769, 438, 280, 252, 101, 965, 204, 538, 73, 427, 368, 179 }, { 304, 386, 913, 371, 710, 687, 904, 80, 764, 277, 772, 478, 627, 618 } };

static int8_t code[IRN_N][2][CHIPS], over[IRN_N][OVER], head[400][52];
static float lre[256], lim[256], big_c[BIG], big_s[BIG];
static pthread_once_t once = PTHREAD_ONCE_INIT;

static void tables(void)
{
	static const float lev[4] = { 1, 3, -1, -3 };

	for (int v = 0; v < 256; v++) {
		lre[v] = lev[v & 3] + lev[v >> 4 & 3];
		lim[v] = lev[v >> 2 & 3] + lev[v >> 6];
	}
	for (int i = 0; i < BIG; i++) {
		big_c[i] = cos(2 * M_PI * i / BIG);
		big_s[i] = -sin(2 * M_PI * i / BIG);
	}
	for (int p = 0; p < IRN_N; p++) {
		uint32_t a, b;

		for (int k = 0; k < 2; k++) {
			uint64_t r = reg[k][0][p], s = reg[k][1][p];    /* tap 0 is the highest of 55 bits */
			unsigned c = reg_c[k][p];
#define T(x, i) ((unsigned)((x) >> (54 - (i))) & 1)

			for (int i = 0; i < CHIPS; i++) {
				unsigned u = T(r, 50), v = T(r, 45), w = T(r, 40), x = T(r, 20), y = T(r, 10), z = T(r, 5), o = T(r, 0),
					 f = u ^ v ^ w ^ x ^ y ^ z ^ o,
					 g = ((u ^ v ^ w) & (x ^ y ^ z ^ o)) ^ ((u ^ v) & w) ^ ((x ^ y) & (z ^ o)) ^ (u & v) ^ (x & y) ^ (z & o) ^
					     w ^ T(r, 35) ^ T(r, 30) ^ T(r, 25) ^ T(r, 15) ^ o ^
					     T(s, 50) ^ T(s, 45) ^ T(s, 40) ^ T(s, 20) ^ T(s, 10) ^ T(s, 5) ^ T(s, 0);

				code[p][k][i] = (T(s, 0) ^ (c >> 4 & 1)) ? -1 : 1;
				r = (r << 1 | f) & ((1ull << 55) - 1);
				s = (s << 1 | g) & ((1ull << 55) - 1);
				c = (c << 1 | c >> 4) & 31;
			}
		}
		a = reg_o[0][p];
		b = reg_o[1][p];
#define U(x, i) ((x) >> (9 - (i)) & 1)
		for (int i = 0; i < OVER; i++) {
			unsigned u = U(a, 5), v = U(a, 2), w = U(a, 1), x = U(a, 0),
				 g = ((u ^ v) & (w ^ x)) ^ (u & v) ^ (w & x) ^ U(a, 6) ^ U(a, 3) ^ v ^ x ^ U(b, 5) ^ U(b, 2) ^ U(b, 1) ^ U(b, 0);

			over[p][i] = U(b, 0) ? -1 : 1;
			a = (a << 1 | (u ^ v ^ w ^ x)) & 0x3ff;
			b = (b << 1 | g) & 0x3ff;
		}
	}
	for (int t = 0; t < 400; t++)
		kg_irn_head(t + 1, head[t]);
}
/* BCH(52,9), generator 1767 octal: the 9 bits themselves, then each bit from the nine before it */
void kg_irn_head(int toi, int8_t s[52])
{
	uint8_t b[52];

	for (int i = 0; i < 52; i++) {
		if (i < 9)
			b[i] = toi >> (8 - i) & 1;
		else
			b[i] = b[i - 9] ^ b[i - 8] ^ b[i - 7] ^ b[i - 6] ^ b[i - 5] ^ b[i - 4] ^ b[i - 2] ^ b[i - 1];
		s[i] = b[i] ? -1 : 1;
	}
}
const int8_t *kg_irn_code(int prn, bool pilot) { pthread_once(&once, tables); return code[prn - 1][pilot]; }
const int8_t *kg_irn_over(int prn) { pthread_once(&once, tables); return over[prn - 1]; }

/* ---- search ---- */
bool kg_irn_find(const uint8_t *raw, uint64_t mask, uint64_t end, int periods, int prn, double freq, double span, struct kg_irn_hit *h)
{
	/* A period has one sign, but where it begins is not known: in the worst case two of them lie half in each other, and 3 dB are lost */
	int side = (int)ceil(span / 100), nf = 2 * side + 1;
	float *room = malloc((size_t)(8 + nf) * BIG * sizeof(float)), *xr = room, *xi = xr + BIG, *yr = xi + BIG, *yi = yr + BIG, *zr = yi + BIG, *zi = zr + BIG, *cr = zi + BIG, *ci = cr + BIG, *e = ci + BIG;
	double len = PERIOD * (1 + freq / FREQL1), t0 = 4.0 * end - (periods + 0.1) * len, each = len / 4 / BIG;

	memset(h, 0, sizeof(*h));
	if (!room || prn < 1 || prn > IRN_N || t0 < 0) {
		free(room);
		return false;
	}
	pthread_once(&once, tables);
	for (int i = 0; i < BIG; i++) {
		double c = (i + 0.5) * CHIPS / BIG;

		cr[i] = code[prn - 1][1][(int)c] * (c - floor(c) < 0.5 ? 1 : -1);
		ci[i] = 0;
	}
	kg_fft_big(BIG, big_c, big_s, cr, ci, yr, yi, false);
	for (int half = 0; half < 2; half++) {
		double F = freq + 50 * half, f = KG_IF + F;

		memset(e, 0, (size_t)nf * BIG * sizeof(float));
		for (int m = 0; m < periods; m++) {
			double at = (t0 + m * len) / 4;
			uint32_t ph = 0, step = (uint32_t)(int32_t)lrint(f / KG_TICK * len / BIG * 4294967296.0);

			for (int i = 0; i < BIG; i++, ph += step) {
				uint64_t a = (uint64_t)(at + i * each);
				uint8_t u = raw[a & mask], v = raw[(a + 1) & mask];
				float r = lre[u] + lre[v], q = lim[u] + lim[v], c = big_c[ph >> 17], s = big_s[ph >> 17];

				xr[i] = r * c - q * s;
				xi[i] = r * s + q * c;
			}
			kg_fft_big(BIG, big_c, big_s, xr, xi, yr, yi, false);
			for (int k = 0; k < nf; k++) {
				float *w = e + (size_t)k * BIG;
				/* a satellite that moves has a longer or shorter period, too */
				int move = (int)lrint((k - side) * 100 / FREQL1 * m * BIG);

				for (int i = 0; i < BIG; i++) {
					int j = (i + k - side) & (BIG - 1);

					zr[i] = xr[j] * cr[i] + xi[j] * ci[i];
					zi[i] = xi[j] * cr[i] - xr[j] * ci[i];
				}
				kg_fft_big(BIG, big_c, big_s, zr, zi, yr, yi, true);
				for (int i = 0; i < BIG; i++) {
					int j = (i + move) & (BIG - 1);

					w[i] += zr[j] * zr[j] + zi[j] * zi[j];
				}
			}
		}
		for (int k = 0; k < nf; k++) {
			const float *w = e + (size_t)k * BIG;
			double sum = 0, sq = 0, sd, z;
			int top = 0;

			for (int i = 0; i < BIG; i++) {
				sum += w[i];
				sq += (double)w[i] * w[i];
				if (w[i] > w[top])
					top = i;
			}
			sum /= BIG;
			sd = fmax(sqrt(fmax(sq / BIG - sum * sum, 0)), sum / sqrt(periods));
			z = (w[top] - sum) / sd;
			if (z > h->sigma) {
				double Ff = F + (k - side) * 100, l2 = PERIOD * (1 + Ff / FREQL1);

				h->sigma = z;
				h->freq = Ff;
				h->cn0 = 10 * log10(fmax((w[top] - sum) / sum, 1e-3) / 0.01 / 0.5818);  /* of both signals together */
				h->tick = t0 + (double)top / BIG * len - BESIDE + (periods - 1) * l2;
			}
		}
	}
	free(room);
	return h->sigma > 8.5;
}

/* ---- messages ---- */
static int pack(const uint8_t *bits, int n, int zeros, uint8_t *out)
{
	memset(out, 0, (n + zeros + 7) / 8);
	for (int i = 0; i < n; i++)
		out[(i + zeros) >> 3] |= bits[i] << (7 - ((i + zeros) & 7));
	return (n + zeros + 7) / 8;
}
/* 1800 symbols, positive for 0: false if the checksum of the orbit is wrong */
bool kg_irn_frame(const float *sym, struct kg_irn_frame *f)
{
	uint8_t s[1748], b[600], sum[76];
	double scale = 0, best = -1e30;

	pthread_once(&once, tables);
	memset(f, 0, sizeof(*f));
	for (int i = 0; i < 1800; i++)
		scale += fabsf(sym[i]) / 1800;
	for (int t = 0; t < 400; t++) {
		double c = 0;

		for (int i = 0; i < 52; i++)
			c += head[t][i] * sym[i];
		if (c > best) {
			best = c;
			f->toi = t + 1;
		}
	}
	/* 38 rows of 46 were filled one after the other, and sent column by column */
	for (int c = 0; c < 46; c++)
		for (int r = 0; r < 38; r++)
			s[r * 46 + c] = (uint8_t)fmin(255, fmax(0, 128 + 48 * sym[52 + c * 38 + r] / (scale + 1e-9)));
	if ((f->errors = sdr_decode_LDPC("IRNV1_SF2", s, 1200, b)) < 0)
		return false;
	pack(b, 600, 0, f->orbit);
	if (rtk_crc24q(f->orbit, 72) != getbitu(f->orbit, 576, 24))
		return false;
	if (sdr_decode_LDPC("IRNV1_SF3", s + 1200, 548, b) >= 0) {
		pack(b, 274, 6, sum);
		f->more = rtk_crc24q(sum, 32) == getbitu(sum, 256, 24);
		pack(b, 274, 0, f->page);
	}
	return true;
}

/* ---- tracking ---- */
/* The sums of one period. out: pilot a quarter of a chip early, in its place, late; the message; noise six and a half chips beside; the halves of the pilot */
static void sums(const uint8_t *raw, uint64_t mask, int prn, double at, double len, double ph0, double f, float out[7][2])
{
	enum { ROOM = BYTES + 40 + B };
	static const int8_t shift[5] = { -1, 0, 1, 0, 26 };
	float yr[ROOM], yi[ROOM], tc[B], ts[B];
	double step = f / FS;

	memset(out, 0, 14 * sizeof(float));
	for (int i = 0; i < B; i++) {
		tc[i] = cos(2 * M_PI * step * i);
		ts[i] = -sin(2 * M_PI * step * i);
	}
	for (int m = 0; m < 10; m++) {
		uint64_t a = (uint64_t)floor((at + m * len / 10) / 4 + 0.5), from = a - 2;
		double ph = ph0 + f / KG_TICK * (4.0 * (double)from + 1 - at);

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
		for (int q = 0; q < 5; q++) {
			const float *restrict r = yr + 2 + shift[q], *restrict i = yi + 2 + shift[q];
			const int8_t *restrict c = code[prn - 1][q != 3] + 1023 * m;
			float x = 0, y = 0;

			for (int k = 0; k < 1023; k++) {
				x += c[k] * (r[4 * k] + r[4 * k + 1] - r[4 * k + 2] - r[4 * k + 3]);
				y += c[k] * (i[4 * k] + i[4 * k + 1] - i[4 * k + 2] - i[4 * k + 3]);
			}
			out[q][0] += x;
			out[q][1] += y;
			if (q == 1) {
				out[5 + (m > 4)][0] += x;
				out[5 + (m > 4)][1] += y;
			}
		}
	}
}
void kg_irnnav_start(struct kg_irnnav *s, int prn, double tick, double freq)
{
	void (*m)(void *, int, double, const struct kg_irn_frame *) = s->message;
	void *arg = s->arg;

	pthread_once(&once, tables);
	memset(s, 0, sizeof(*s));
	s->message = m;
	s->arg = arg;
	s->prn = prn;
	s->at = s->start = tick + BESIDE;
	s->freq = freq;
}
/* From the halves of the first periods: frequency, phase, and where in the 18 s they were. Then they are done again */
static bool pull_in(struct kg_irnnav *s)
{
	const int n = IRN_FIRST;
	double cr = 0, ci = 0, rough, best = 0, f = 0, top = 0, next = 0, len = PERIOD * (1 + s->freq / FREQL1);
	float x[IRN_FIRST][2];

	for (int i = 0; i < n; i++) {
		const float *a = s->first[i][0], *b = s->first[i][1];

		cr += a[0] * b[0] + a[1] * b[1];
		ci += a[0] * b[1] - a[1] * b[0];
	}
	rough = atan2(ci, cr) / (2 * M_PI) * 200;
	for (int i = 0; i < n; i++) {
		const float *a = s->first[i][0], *b = s->first[i][1];
		double c = cos(2 * M_PI * rough * 0.005), d = -sin(2 * M_PI * rough * 0.005);

		x[i][0] = a[0] + b[0] * c - b[1] * d;
		x[i][1] = a[1] + b[0] * d + b[1] * c;
	}
	/* the signs of the second code are known, but not which of the 1800 is the first. So: squares for the frequency, and then the signs */
	for (int k = -200; k <= 200; k++) {
		double F = rough + k * 0.1, sr = 0, si = 0;

		for (int i = 0; i < n; i++) {
			double r = x[i][0] * x[i][0] - x[i][1] * x[i][1], q = 2.0 * x[i][0] * x[i][1], w = -2 * M_PI * 2 * F * 0.01 * i;

			sr += r * cos(w) - q * sin(w);
			si += r * sin(w) + q * cos(w);
		}
		if (hypot(sr, si) > best) {
			best = hypot(sr, si);
			f = F;
		}
	}
	/* the line comes again every 50 Hz: all three that are possible */
	for (int line = -1; line <= 1; line++) {
		double F = f + 50 * line, all = 0;
		float y[IRN_FIRST][2];

		if (fabs(F - rough) > 45)
			continue;
		for (int i = 0; i < n; i++) {
			double w = -2 * M_PI * F * 0.01 * i;

			y[i][0] = x[i][0] * cos(w) - x[i][1] * sin(w);
			y[i][1] = x[i][0] * sin(w) + x[i][1] * cos(w);
			all += hypot(x[i][0], x[i][1]);
		}
		for (int o = 0; o < OVER; o++) {
			double r = 0, q = 0, p;

			for (int i = 0; i < n; i++) {
				int c = over[s->prn - 1][(o + i) % OVER];

				r += c * y[i][0];
				q += c * y[i][1];
			}
			p = hypot(r, q) / all;
			if (p > top) {
				next = top;
				top = p;
				s->place = o;
				s->phase = atan2(q, r) / (2 * M_PI) - F * 0.0025;
				s->pull = F;
			} else if (p > next) {
				next = p;
			}
		}
	}
	if (top < 0.55 || top < 1.4 * next)
		return false;
	s->freq += s->pull;
	s->phase -= floor(s->phase);
	s->at = s->start;
	s->n = 0;
	(void)len;
	return true;
}
double kg_irnnav_place(const struct kg_irnnav *s) { return s->at - BESIDE; }
void kg_irnnav_feed(struct kg_irnnav *s, const uint8_t *raw, uint64_t mask, uint64_t end)
{
	while (!s->lost) {
		double len = PERIOD * (1 + s->freq / FREQL1), f = KG_IF + s->freq;
		float z[7][2];

		if ((uint64_t)((s->at + len) / 4) + B + 40 > end || s->at < 16)
			return;
		sums(raw, mask, s->prn, s->at, len, s->phase, f, z);
		if (!s->locked) {
			memcpy(s->first[s->n], z[5], sizeof(s->first[0]));
			s->phase += f / KG_TICK * len;
			s->phase -= floor(s->phase);
			s->at += len;
			if (++s->n == IRN_FIRST) {
				if (pull_in(s))
					s->locked = true;
				else
					s->lost = true;
			}
			continue;
		}
		{
			int o = over[s->prn - 1][s->place];
			double r = o * z[1][0], q = o * z[1][1], d = atan2(q, r) / (2 * M_PI), T = 0.01, bw = s->n < 100 ? 8 : fmax(4, fmin(12, 4 + (s->cn0 - 28) * 0.8)), wn = bw / 0.53,
			       w = s->n < 100 ? 1.0 / (s->n + 1) : 0.01, e;

			s->power += (r - s->power) * w;
			s->noise += ((z[4][0] * z[4][0] + z[4][1] * z[4][1]) / 2 - s->noise) * w;
			s->cn0 = 10 * log10(fmax(s->power * fabs(s->power) / (2 * s->noise + 1e-9), 1e-3) * 100 / 0.5818);
			if (s->place == 0)
				s->begin = s->at - BESIDE;
			s->sym[s->place] = z[3][1];
			s->have = s->place == 0 ? 1 : s->have ? s->have + 1 : 0;
			/* the code: a quarter of a chip on each side, where the correlation of BOC(1,1) falls by three times as much */
			e = o * (z[2][0] - z[0][0]) / (6 * fmax(s->power, sqrt(s->noise)));
			s->at += fmax(-0.1, fmin(0.1, e * (s->n < 200 ? 0.1 : 0.02))) * CHIP;
			s->freq += d * wn * wn * T;
			s->phase += d * 1.414 * wn * T + f / KG_TICK * len;
			s->phase -= floor(s->phase);
			s->at += len;
			s->n++;
			if (++s->place == OVER) {
				struct kg_irn_frame fr;

				s->place = 0;
				if (s->have == OVER) {
					bool ok = kg_irn_frame(s->sym, &fr);

					/* whether the message lies before or behind the pilot is a matter of signs */
					if (!ok && !s->good) {
						for (int i = 0; i < OVER; i++)
							s->sym[i] = -s->sym[i];
						ok = kg_irn_frame(s->sym, &fr);
						fr.turned = ok;
					}
					if (ok) {
						s->good++;
						if (s->message)
							s->message(s->arg, s->prn, s->begin, &fr);
					} else {
						s->bad++;
					}
				}
			}
			if (s->n > 200 && s->cn0 < 20)
				s->lost = true;
		}
	}
}
