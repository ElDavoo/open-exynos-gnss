/* SPDX-License-Identifier: MIT */
/*
 * Only for tests (make DEFS=-DKG_FAKE_SBAS=123): mixes an SBAS satellite into the live samples of the receiver before anybody looks at them, 36 dB-Hz strong. So everything from the search to
 * Android is tried where no such satellite can be received. Its messages say: GPS 1 to 32 are right as they are (all corrections 0), and the ionosphere is unknown.
 * Included by session.c. Never in a release.
 */
#include "../src/sbas.h"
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
