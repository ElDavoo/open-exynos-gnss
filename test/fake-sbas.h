/* SPDX-License-Identifier: MIT */
/*
 * Only for tests (make DEFS=-DKG_FAKE_SBAS=123): mixes an SBAS satellite into the live samples of the receiver before anybody looks at them, 36 dB-Hz strong. So everything from the search to
 * Android is tried where no such satellite can be received. Its messages say: GPS 1 to 32 are right as they are (all corrections 0), and the ionosphere is unknown.
 * -DKG_FAKE_SBAS=306: NavIC 6 instead, 38 dB-Hz, with whole frames and an orbit that stands above 32.5 degrees east, so that it even fits into the position.
 * Included by session.c. Never in a release.
 */
#include "../src/sbas.h"
#if KG_FAKE_SBAS > 300
#include "irn-encode.h"
static struct { double begin, len, F, next, s0; int64_t n; uint8_t sym[1800]; bool on; int week; eph_t o; } fi;
#endif
static struct { double begin, len, F, next; int64_t n; uint8_t state, sym[500]; int8_t code[1023]; uint64_t rnd; bool on; } fk = { .rnd = 88172645463325252ull };
static double fake_random(void)
{
	fk.rnd ^= fk.rnd << 13; fk.rnd ^= fk.rnd >> 7; fk.rnd ^= fk.rnd << 17;
	return ((fk.rnd >> 11) + 1) / 9007199254740993.0;
}
static void fake_message(struct kg_session *s, int64_t n, uint8_t sym[500])
{
	static const uint8_t pre[3] = { 0x53, 0x9a, 0xc6 };
	uint8_t m[32] = { pre[n % 3] };
	int k = n % 12;

	if (k == 0) {
		setbitu(m, 8, 6, 1);
		for (int i = 1; i <= 32; i++)
			setbitu(m, 13 + i, 1, 1);
	} else if (k < 4) {
		setbitu(m, 8, 6, 1 + k);
		for (int i = 0; i < 13; i++)
			setbitu(m, 174 + 4 * i, 4, 13 * (k - 1) + i < 32 ? 5 : 15);
	} else {
		setbitu(m, 8, 6, 25);
		for (int i = 0; i < 4; i++) {
			int prn = (k - 4) * 4 + i + 1, at = 14 + i / 2 * 106 + 1 + i % 2 * 51;

			setbitu(m, at, 6, prn);
			setbitu(m, at + 6, 8, s->eng.nav.nav.eph[satno(SYS_GPS, prn) - 1].iode);
		}
	}
	setbitu(m, 226, 24, kg_sbas_crc(m));
	kg_sbas_encode(&fk.state, m, sym);
}
#if KG_FAKE_SBAS > 300
static void fake_sbas(void *arg, uint8_t *ring, uint64_t mask, uint64_t from, uint64_t to, uint64_t first)
{
	enum { PRN = KG_FAKE_SBAS - 300 };
	struct kg_session *s = arg;
	const double p = 0.8 * sqrt(2 * pow(10, 3.8) / (KG_TICK / 2));
	const int8_t *pi = kg_irn_code(PRN, true), *da = kg_irn_code(PRN, false), *ov = kg_irn_over(PRN);

	if (!fk.on) {
		gtime_t t = kg_time(&s->eng, first + 4 * to);
		int sat = satno(SYS_IRN, PRN);
		struct kg_view v;
		double at, unc;

		if (!t.time || !s->eng.run || !s->eng.verified)
			return;
		at = time2gpst(t, &fi.week);
		fi.o = (eph_t){ .sat = sat, .iode = 3, .iodc = 3, .A = 42164200.0, .i0 = 0.02, .week = fi.week, .fit = 2 };
		fi.o.toes = floor(at / 7200) * 7200;
		fi.o.toe = fi.o.toc = gpst2time(fi.week, fi.o.toes);
		fi.o.OMG0 = remainder(32.5 * D2R + OMGE * fi.o.toes, 2 * PI);
		{
			static struct kg_engine e;      /* a copy, so that the receiver learns the orbit only from the frame */

			memcpy(&e, &s->eng, sizeof(e));
			e.nav.nav.eph = calloc(MAXSAT, sizeof(eph_t));
			e.nav.nav.eph[sat - 1] = fi.o;
			if (!kg_look(&e, sat, t, kg_where(&s->eng, &unc), &v)) {
				free(e.nav.nav.eph);
				return;
			}
			free(e.nav.nav.eph);
		}
		fi.F = s->eng.x[X_D] / CLIGHT * FREQL1 - v.freq;
		fi.len = KG_TICK * 1e-2 * (1 + fi.F / FREQL1);
		fi.s0 = floor((at - v.delay) / 18) * 18 + 18;
		fi.begin = 4.0 * to + (fi.s0 + v.delay - at) * 100 * fi.len;
		fi.next = 2.0 * to;
		fi.n = -1;
		fk.on = true;
	}
	for (; fi.next < 2.0 * to; fi.next += 1 - log(fake_random()) / p) {
		uint64_t i = (uint64_t)fi.next;
		double t = 2.0 * i - fi.begin, x = t / fi.len, w = 2 * M_PI * fmod((KG_IF + fi.F) / KG_TICK * (2.0 * i), 1), c[2], a, q;
		int64_t n = (int64_t)(x / 1800);
		int m = (int)(x - 1800.0 * n), k;

		if (t < 0 || i < 2 * from)
			continue;
		if (n != fi.n) {
			double tow = fi.s0 + 18.0 * (fi.n = n);
			uint8_t f2[76], f3[32] = { 17 << 2 };

			irn_orbit(&fi.o, PRN, tow, fi.week, f2);
			irn_encode((int)(fmod(tow, 7200) / 18) + 1, f2, f3, fi.sym);
		}
		x = (x - floor(x)) * 10230;
		k = (int)x;
		a = 0.7628 * (x - k < 0.5 ? 1 : -1) * pi[k] * ov[m];
		q = 0.6467 * (x - k < 0.5 ? 1 : -1) * da[k] * (fi.sym[m] ? -1 : 1);
		c[0] = a * cos(w) - q * sin(w);
		c[1] = a * sin(w) + q * cos(w);
		for (int h = 0; h < 2; h++)
			if (fake_random() < fabs(c[h])) {
				uint8_t bit = 2 << (2 * h + 4 * (i & 1)), *b = &ring[(i >> 1) & mask];

				*b = c[h] < 0 ? *b | bit : *b & ~bit;
			}
	}
}
#else
static void fake_sbas(void *arg, uint8_t *ring, uint64_t mask, uint64_t from, uint64_t to, uint64_t first)
{
	struct kg_session *s = arg;
	const double p = 0.8 * sqrt(2 * pow(10, 3.6) / (KG_TICK / 2));

	if (!fk.on) {
		gtime_t t = kg_time(&s->eng, first + 4 * to);
		double at = t.time ? time2gpst(t, NULL) : 0;

		if (!t.time || !s->eng.run || !s->eng.verified)
			return;
		fk.F = s->eng.x[X_D] / CLIGHT * FREQL1 + 20;
		fk.len = KG_TICK * 1e-3 * (1 + fk.F / FREQL1);
		fk.begin = 4.0 * to + (1 - (at - floor(at)) + 0.13) * 1000 * fk.len;
		fk.next = 2.0 * to;
		fk.n = -1;
		kg_sbas_code(KG_FAKE_SBAS, fk.code);
		fk.on = true;
	}
	for (; fk.next < 2.0 * to; fk.next += 1 - log(fake_random()) / p) {
		uint64_t i = (uint64_t)fk.next;
		double t = 2.0 * i - fk.begin, ms = t / fk.len, w = 2 * M_PI * fmod((KG_IF + fk.F) / KG_TICK * (2.0 * i), 1), c[2];
		int64_t n = (int64_t)(ms / 1000);
		int k = (int)(ms - 1000.0 * n);

		if (t < 0 || i < 2 * from)
			continue;
		if (n != fk.n)
			fake_message(s, fk.n = n, fk.sym);
		k = k > 999 ? 999 : k;
		c[0] = c[1] = (fk.sym[k / 2] ? -1 : 1) * fk.code[(int)((ms - floor(ms)) * 1023)];
		c[0] *= cos(w);
		c[1] *= sin(w);
		for (int q = 0; q < 2; q++)
			if (fake_random() < fabs(c[q])) {
				uint8_t bit = 2 << (2 * q + 4 * (i & 1)), *b = &ring[(i >> 1) & mask];

				*b = c[q] < 0 ? *b | bit : *b & ~bit;
			}
	}
}
#endif
