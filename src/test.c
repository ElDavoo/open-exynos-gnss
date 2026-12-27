/* SPDX-License-Identifier: MIT */
/* Tests without hardware: frames, navigation words, and whole sessions with simulated satellites over a made-up place.
 * usage: test ORBITS.rnx 'Y M D H M S' */
#include "session.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static int bad;
#define CHECK(c, ...) do { if (!(c)) { printf("FAILED line %d: ", __LINE__); printf(__VA_ARGS__); puts(""); bad++; } } while (0)

static double gauss(void)
{
	double a = (rand() + 1.0) / (RAND_MAX + 2.0), b = rand() / (double)RAND_MAX;

	return sqrt(-2 * log(a)) * cos(2 * PI * b);
}

static void frames(void)
{
	static struct kg_parser p;
	uint8_t b[200], junk[] = { 1, 2, 0xa0, 0xa3, 0xff };
	struct kg_msg m;
	size_t n = kg_frame(b, sizeof(b), 0x2b, "\3\0\0\0\1\0\1", 7);

	/* as recorded from the vendor's program */
	CHECK(n == 21 && !memcmp(b, "\xa0\xa3\7\0\5\x80\x2b\0\3\0\0\0\1\0\1", 15), "frame");
	CHECK(!kg_frame(b, 20, 1, junk, 7), "frame without room");
	n = kg_frame(b, sizeof(b), 0x2b, "\3\0\0\0\1\0\1", 7);
	kg_push(&p, junk, sizeof(junk));
	for (size_t i = 0; i < n; i++) {
		CHECK(!kg_next(&p, &m), "message too early at %zu", i);
		kg_push(&p, b + i, 1);
	}
	kg_push(&p, b, n);
	CHECK(kg_next(&p, &m) && m.mid == 0x2b && m.len == 7 && m.data[4] == 1, "message after noise");
	CHECK(kg_next(&p, &m) && m.mid == 0x2b, "second message");
	CHECK(!kg_next(&p, &m), "nothing left");
	for (int i = 0; i < 200000; i++) {      /* no input may break it */
		uint8_t r = rand() % 5 ? rand() : "\xa0\xa3\xb0\xb3"[rand() % 4];

		kg_push(&p, &r, 1);
		while (kg_next(&p, &m))
			CHECK(m.len <= 8192, "length %zu", m.len);
	}
}

static void put(uint8_t *p, uint64_t v, int n) { while (n--) { *p++ = v; v >>= 8; } }

/* An orbit packed into subframes 1 to 3 as GPS and QZSS send them (IS-GPS-200, 20.3.3), read again by nav.c: does it give the same positions? */
static void bits(uint8_t *b, int *at, int n, double v, double unit) { setbits(b, *at, n, (int32_t)(uint32_t)llround(v / unit)); *at += n; }
static void ubits(uint8_t *b, int *at, int n, double v, double unit) { setbitu(b, *at, n, (uint32_t)llround(v / unit)); *at += n; }
static void message(const char *rnx, int sat, int core, bool ours, gtime_t t)
{
	static struct kg_nav from, to;
	static const uint32_t mask[6] = { 0xec7cd2, 0x763e69, 0xbb1f34, 0x5d8f9a, 0xaec7cd, 0x2dea27 };
	const eph_t *e;
	uint8_t f[3][30] = { { 0 } }, m[56];
	double tow, rs[6], rt[6], dts[2], dtt[2], var, d[3];
	int week, got = 0, at;
	char id[16];

	kg_nav_init(&from);
	kg_nav_init(&to);
	to.ours = ours;
	kg_orbits_load(&from, rnx, t);
	e = &from.nav.eph[sat - 1];
	satno2id(sat, id);
	CHECK(e->sat == sat, "no orbit of %s", id);
	tow = time2gpst(t, &week);
	for (int s = 0; s < 3; s++) {
		at = 0; ubits(f[s], &at, 8, 0x8b, 1); at = 24; ubits(f[s], &at, 17, floor(tow / 6) + s, 1); at += 2; ubits(f[s], &at, 3, s + 1, 1);
	}
	at = 48; ubits(f[0], &at, 10, week % 1024, 1); at += 2; ubits(f[0], &at, 4, e->sva, 1); ubits(f[0], &at, 6, e->svh, 1); ubits(f[0], &at, 2, e->iodc >> 8, 1); at += 88;
	bits(f[0], &at, 8, e->tgd[0], P2_31); ubits(f[0], &at, 8, e->iodc & 255, 1); ubits(f[0], &at, 16, time2gpst(e->toc, NULL), 16); bits(f[0], &at, 8, e->f2, P2_55);
	bits(f[0], &at, 16, e->f1, P2_43); bits(f[0], &at, 22, e->f0, P2_31);
	at = 48; ubits(f[1], &at, 8, e->iodc & 255, 1); bits(f[1], &at, 16, e->crs, P2_5); bits(f[1], &at, 16, e->deln, P2_43 * SC2RAD); bits(f[1], &at, 32, e->M0, P2_31 * SC2RAD);
	bits(f[1], &at, 16, e->cuc, P2_29); ubits(f[1], &at, 32, e->e, P2_33); bits(f[1], &at, 16, e->cus, P2_29); ubits(f[1], &at, 32, sqrt(e->A), P2_19); ubits(f[1], &at, 16, e->toes, 16);
	at = 48; bits(f[2], &at, 16, e->cic, P2_29); bits(f[2], &at, 32, e->OMG0, P2_31 * SC2RAD); bits(f[2], &at, 16, e->cis, P2_29); bits(f[2], &at, 32, e->i0, P2_31 * SC2RAD);
	bits(f[2], &at, 16, e->crc, P2_5); bits(f[2], &at, 32, e->omg, P2_31 * SC2RAD); bits(f[2], &at, 24, e->OMGd, P2_43 * SC2RAD); ubits(f[2], &at, 8, e->iodc & 255, 1);
	bits(f[2], &at, 14, e->idot, P2_43 * SC2RAD);
	for (int s = 0; s < 3; s++) {
		uint32_t last = 0;

		memset(m, 0, sizeof(m));
		m[4] = core; m[5] = s + 1; m[6] = 0xff; m[7] = 3;
		for (int w = 0; w < 10; w++) {
			uint32_t v = getbitu(f[s], 24 * w, 24), d29 = last >> 1 & 1, d30 = last & 1, par = 0;

			for (int i = 0; i < 6; i++)
				par = par << 1 | ((i == 0 || i == 2 || i == 5 ? d29 : d30) ^ (__builtin_popcount(v & mask[i]) & 1));
			put(m + 16 + 4 * w, d29 << 31 | d30 << 30 | (d30 ? v ^ 0xffffff : v) << 6 | par, 4);
			last = par;
		}
		if (!s && sat <= NSATGPS)
			CHECK(kg_week(m, sizeof(m), 2400) == week, "week of %s", id);
		{
			struct kg_page page;

			CHECK(kg_page(&to, m, sizeof(m), &page) && page.num == kg_from_core(&to, core) && page.len == 40 && page.sub == s + 1 && page.frame == -1, "page of %s", id);
			for (int w = 0; w < 10; w++)
				CHECK(getbitu(page.data, 32 * w, 32) == ((uint32_t)m[16 + 4 * w] | m[17 + 4 * w] << 8 | m[18 + 4 * w] << 16 | (uint32_t)(m[19 + 4 * w] & 0x3f) << 24), "word %d of %s", w, id);
			m[20] ^= 4;
			CHECK(!kg_page(&to, m, sizeof(m), &page), "a wrong word of %s passes", id);
			m[20] ^= 4;
		}
		got = kg_nav_message(&to, m, sizeof(m), t);
	}
	CHECK(got == sat && !to.bad, "message of %s: %d, %u words bad", id, got, to.bad);
	eph2pos(t, e, rs, dts, &var);
	eph2pos(t, &to.nav.eph[sat - 1], rt, dtt, &var);
	for (int i = 0; i < 3; i++)
		d[i] = rs[i] - rt[i];
	CHECK(norm(d, 3) < 0.5 && fabs(dts[0] - dtt[0]) < 1e-9, "orbit of %s is %.1f m wrong", id, norm(d, 3));
	printf("message of %s as number %d: orbit %.2f m, clock %.2f ns\n", id, core, norm(d, 3), fabs(dts[0] - dtt[0]) * 1e9);
	kg_nav_free(&from);
	kg_nav_free(&to);
}
/* the measurement message that the core would send at a place and time */
static size_t measure(const struct kg_engine *orbits, gtime_t t, const double *p, const double *vel, uint64_t clock, double ppm, double noise, int wrong, double assumed, uint8_t *b)
{
	int n = 0;

	memset(b, 0, 0x15d4);
	put(b, 0x15d0, 2);
	put(b + 4, clock, 8);
	for (int sat = 1; sat <= MAXSAT && n < 24; sat++) {
		uint8_t *r = b + 16 + 116 * n;
		struct kg_view v;
		int sys = satsys(sat, NULL);
		double s, ms, r1, p2[3], f;
		struct kg_view v2;

		if (!(sys & (SYS_GPS | SYS_GLO | SYS_CMP | SYS_QZS)) || !kg_look(orbits, sat, t, p, &v) || v.el < 10)
			continue;
		if (!kg_to_core(&orbits->nav, v.num))
			continue;
		for (int k = 0; k < 3; k++)
			p2[k] = p[k] + vel[k];
		f = sys == SYS_GLO ? FREQ1_GLO + DFRQ1_GLO * (v.num - 77) : sys == SYS_CMP ? FREQ1_CMP : FREQL1;
		kg_look(orbits, sat, t, p2, &v2);
		r1 = -(v2.delay - v.delay) * f;                 /* Doppler by the own movement */
		s = time2gpst(t, NULL) - v.delay - (gauss() * noise + (sys == SYS_GLO ? 52 : sys == SYS_CMP ? -12 : 0)) / CLIGHT;
		if (n == wrong)
			s += 0.02;
		s += assumed;
		s += sys == SYS_GLO ? 10800 - 18 - 4 * 86400 : sys == SYS_CMP ? -14 : 0;
		s = fmod(s + 7 * 86400, sys == SYS_GLO ? 86400 : 604800);
		/* the core measures at the edge of a millisecond */
		ms = floor(s * 1000);
		{
			double back = (s - ms / 1000) * KG_TICK * (1 + ppm * 1e-6), whole = floor(back) + 1, frac = whole - back;

			r[0] = kg_to_core(&orbits->nav, v.num);
			put(r + 2, assumed ? 0x25 : 0x2d, 2);
			put(r + 4, clock - (uint64_t)whole, 4);
			put(r + 8, (uint32_t)(frac * 128), 4);
		}
		put(r + 0x18, (uint32_t)(int32_t)((KG_IF - (v.freq + r1 - ppm * 1e-6 * f)) / KG_NCO), 4);
		r[0x1e] = (int)fmod(ms, 20);
		put(r + 0x20, (uint32_t)floor(ms / 20), 4);
		put(r + 0x42, 380, 2);
		n++;
	}
	b[12] = n;
	return 16 + 116 * n;
}

static bool ours = true;                 /* which firmware is simulated */
static void session(const char *name, const char *rnx, gtime_t t, double lat, double lon, double alt, double speed, double noise, int wrong, bool hint, double assumed)
{
	static struct kg_engine e, truth;
	double p[3], v[3], E[9], pos[3] = { lat * D2R, lon * D2R, alt }, ve[3] = { speed, 0, 0 }, err = 0, worst = 0, early = 0;
	uint8_t b[0x15d4], list[3200];
	int first = -1, still = 0, qzs = 0;

	kg_engine_init(&e);
	kg_engine_init(&truth);
	e.nav.ours = truth.nav.ours = ours;
	CHECK(kg_orbits_load(&e.nav, rnx, t) > 60 && kg_orbits_load(&truth.nav, rnx, t) > 60, "orbits");
	pos2ecef(pos, p);
	xyz2enu(pos, E);
	matmul("TN", 3, 1, 3, E, ve, v);
	if (hint)
		kg_set_position(&e, lat + 4, lon - 5, 0, 800e3);
	kg_set_time(&e, 1000, timeadd(t, assumed ? assumed : 0.7));     /* the system clock is wrong */
	for (int i = 0; i < 120; i++) {
		uint64_t clock = 1000 + (uint64_t)(i * KG_TICK * (1 - 0.4e-6));
		size_t n = measure(&truth, timeadd(t, i), p, v, clock, -0.4, noise, wrong, i < 15 ? assumed : 0, b), l = kg_list(&e, clock, i, list, sizeof(list));

		CHECK(l > 100 && l < 3000, "list of %zu bytes", l);
		if (kg_engine_epoch(&e, b, n)) {
			double d[3], u[3];

			for (int k = 0; k < 3; k++)
				d[k] = e.x[k] - p[k];
			matmul("NN", 3, 1, 3, E, d, u);
			err = hypot(u[0], u[1]);
			if (first < 0)
				first = i;
			if (i < 40)
				early = fmax(early, err);
			if (i > 40)
				worst = fmax(worst, err);
			still += e.still;
			for (int k = 0; k < e.nmeas; k++)
				qzs += kg_is_qzs(e.meas[k].num) && e.meas[k].used;
		}
		for (int k = 0; k < 3; k++)
			p[k] += v[k];
	}
	printf("%-28s first position after %d s, worst error after 40 s %.1f m, at the end %.1f m, speed %.2f m/s, clock %.3f ppm, accuracy %.1f m, still %d, QZSS %.1f\n", name, first, worst, err,
	       hypot(e.fix.ve, e.fix.vn), e.fix.drift * 1e6, e.fix.hacc, still, qzs / 120.0);
	CHECK(!strstr(name, "Tokyo") || !ours || qzs > 120, "QZSS not used");
	CHECK(first >= 0 && first < (assumed ? 16 : 5), "no quick first position");
	CHECK(early < 60, "first positions %.0f m wrong", early);
	CHECK(worst < 6 + 2 * noise, "position wrong");
	CHECK(fabs(hypot(e.fix.ve, e.fix.vn) - speed) < 0.5, "speed wrong");
	CHECK(speed ? still < 5 : still > 80, "standing still not seen correctly");
	CHECK(fabs(e.fix.drift * 1e6 + 0.4) < 0.01, "clock wrong");
	kg_engine_free(&e);
	kg_engine_free(&truth);
}

/* ---- SBAS: the clocks and heights of the GPS satellites are not where their orbits say, and only the messages know it ---- */
static void field(uint8_t *b, int at, int n, int v) { setbitu(b, at, n, (uint32_t)v & ((n < 32 ? 1u << n : 0) - 1)); }
static double sbas(const char *rnx, gtime_t t, bool with)
{
	static struct kg_engine e, truth;
	double p[3], pos[3] = { 45 * D2R, 9 * D2R, 100 }, v[3] = { 0 }, off[33], err = 0;
	uint8_t b[0x15d4], m[32];
	int used = 0;

	kg_engine_init(&e);
	kg_engine_init(&truth);
	e.nav.ours = truth.nav.ours = true;
	kg_orbits_load(&e.nav, rnx, t);
	kg_orbits_load(&truth.nav, rnx, t);
	memset(e.nav.sigma, 0, sizeof(e.nav.sigma));    /* as if the satellites had sent them */
	pos2ecef(pos, p);
	for (int i = 1; i <= 32; i++) {
		eph_t *o = &truth.nav.nav.eph[satno(SYS_GPS, i) - 1];

		off[i] = 0.125 * (rand() % 200 - 100);  /* m, up to 12.5 */
		o->f0 += off[i] / CLIGHT;
	}
	kg_set_position(&e, 45, 9, 0, 100e3);
	kg_set_time(&e, 1000, t);
	for (int i = 0; i < 300; i++) {
		uint64_t clock = 1000 + (uint64_t)(i * KG_TICK);
		gtime_t now = timeadd(t, i);
		size_t n = measure(&truth, now, p, v, clock, 0, 0.5, -1, 0, b);

		if (with) {
			memset(m, 0, 32);
			if (i % 10 == 0) {              /* type 1: for GPS 1 to 32 */
				field(m, 8, 6, 1);
				for (int k = 1; k <= 32; k++)
					field(m, 13 + k, 1, 1);
				field(m, 224, 2, 2);
			} else if (i % 10 < 4) {        /* types 2 to 4: fast. The system's clock is 5 m beside GPS time */
				int k0 = 13 * (i % 10 - 1);

				field(m, 8, 6, 1 + i % 10);
				field(m, 16, 2, 2);
				for (int k = 0; k < 13; k++) {
					int prn = k0 + k + 1;

					field(m, 18 + 12 * k, 12, prn <= 32 ? (int)round((off[prn] + 5) / 0.125) : 0);
					field(m, 174 + 4 * k, 4, prn <= 32 ? 5 : 15);
				}
			} else {                        /* type 25: long term, four satellites each. Here only which orbit is meant */
				field(m, 8, 6, 25);
				for (int k = 0; k < 4; k++) {
					int prn = ((i / 10 * 6 + i % 10 - 4) * 4 + k) % 32 + 1, at = 14 + k / 2 * 106 + 1 + k % 2 * 51;

					field(m, at, 6, prn);
					field(m, at + 6, 8, e.nav.nav.eph[satno(SYS_GPS, prn) - 1].iode);
				}
				field(m, 14 + 103, 2, 2);
				field(m, 120 + 103, 2, 2);
			}
			kg_sbas_message(&e.nav, 123, now, m);
		}
		if (kg_engine_epoch(&e, b, n) && i > 240) {
			double d[3];

			for (int k = 0; k < 3; k++)
				d[k] = e.x[k] - p[k];
			err = fmax(err, norm(d, 3));
			used = fmax(used, e.fix.sbas);
		}
	}
	printf("orbits of GPS wrong, %-13s worst error %.1f m, %d satellites corrected\n", with ? "with SBAS:" : "without SBAS:", err, used);
	CHECK(with ? used >= 5 : !used, "corrections not used");
	kg_engine_free(&e);
	kg_engine_free(&truth);
	return err;
}

int main(int argc, char **argv)
{
	gtime_t t;

	if (argc < 3 || str2time(argv[2], 0, 40, &t))
		return 2;
	srand(1);
	frames();
	session("standing in the open", argv[1], t, 51.4779, -0.0015, 60, 0, 3, -1, false, 0);
	session("weak signals", argv[1], t, -33.8568, 151.2153, 30, 0, 10, -1, false, 0);
	session("driving at 90 km/h", argv[1], t, 40.6892, -74.0445, 20, 25, 3, -1, true, 0);
	session("one satellite 20 ms wrong", argv[1], t, 0.001, 0.001, 0, 0, 3, 3, true, 0);
	/* until a satellite is read, the core repeats the time of the host */
	session("clock of the host 160 ms off", argv[1], t, 41.9, 12.5, 50, 0, 3, -1, true, 0.16);
	session("clock of the host 1.3 s off", argv[1], t, 35.7, 139.7, 50, 0, 3, -1, true, -1.3);
	session("Tokyo", argv[1], t, 35.7, 139.7, 50, 0, 3, -1, true, 0);
	ours = false;
	session("Tokyo, vendor's firmware", argv[1], t, 35.7, 139.7, 50, 0, 3, -1, true, 0);
	message(argv[1], satno(SYS_GPS, 10), 10, true, t);
	message(argv[1], satno(SYS_QZS, 199), 217, true, t);
	message(argv[1], satno(SYS_QZS, 194), 194, false, t);
	{
		double pos[3] = { 45 * D2R, 13 * D2R, 0 }, p[3], az, el;

		pos2ecef(pos, p);
		el = kg_sbas_elevation(121, p, &az);    /* 5 degrees west: south-west, as every table for dishes says */
		CHECK(el > 34 && el < 38 && az > 200 && az < 210, "SBAS 121 stands at %.0f, %.0f degrees", el, az);
		CHECK(kg_sbas_elevation(131, p, NULL) < 0, "WAAS above Italy");
	}
	{                                       /* the ionosphere of SBAS: 6 m everywhere */
		static struct kg_nav nav;
		uint8_t m[32];
		double pos[3] = { 45 * D2R, 9 * D2R, 0 }, azel[2] = { 1, 90 * D2R }, high = 0, low = 0;

		kg_nav_init(&nav);
		CHECK(!kg_sbas_delay(&nav, t, pos, azel, &high), "ionosphere without messages");
		for (int band = 3; band <= 6; band++) {
			memset(m, 0, 32);
			field(m, 8, 6, 18); field(m, 14, 4, 4); field(m, 18, 4, band); field(m, 22, 2, 1);
			for (int k = 0; k < 201; k++)
				field(m, 24 + k, 1, 1);
			kg_sbas_message(&nav, 136, t, m);
			for (int block = 0; block < 14; block++) {
				memset(m, 0, 32);
				field(m, 8, 6, 26); field(m, 14, 4, band); field(m, 18, 4, block); field(m, 217, 2, 1);
				for (int k = 0; k < 15; k++) {
					field(m, 22 + 13 * k, 9, 48);
					field(m, 31 + 13 * k, 4, 5);
				}
				kg_sbas_message(&nav, 136, t, m);
			}
		}
		CHECK(kg_sbas_delay(&nav, t, pos, azel, &high) && fabs(high - 6) < 0.01, "ionosphere %.2f m instead of 6", high);
		azel[1] = 10 * D2R;
		CHECK(kg_sbas_delay(&nav, t, pos, azel, &low) && low > 14 && low < 18, "ionosphere at 10 degrees %.2f m", low);
		CHECK(!kg_sbas_delay(&nav, timeadd(t, 700), pos, azel, &low), "old ionosphere used");
		printf("ionosphere of SBAS: %.2f m above, %.2f m at 10 degrees\n", high, low);
		kg_nav_free(&nav);
	}
	{
		double a = 0, c = 0;

		for (int i = 0; i < 4; i++) {
			unsigned seed = 7 + i;

			srand(seed);
			a += sbas(argv[1], t, false);
			srand(seed);
			c += sbas(argv[1], t, true);
		}
		CHECK(c < a / 2, "SBAS does not help: %.1f m, %.1f m without", c / 4, a / 4);
	}
	{                                       /* garbage must not crash the engine */
		static struct kg_engine e;
		uint8_t b[2300];

		kg_engine_init(&e);
		kg_set_time(&e, 0, t);
		for (int i = 0; i < 20000; i++) {
			for (size_t k = 0; k < sizeof(b); k++)
				b[k] = rand();
			kg_engine_epoch(&e, b, rand() % sizeof(b));
			b[4] = rand() % 200;
			kg_nav_message(&e.nav, b, rand() % 70, t);
			kg_page(&e.nav, b, rand() % 70, &(struct kg_page){ 0 });
			kg_sbas_message(&e.nav, 120 + rand() % 39, timeadd(t, i), b);
		}
		kg_engine_free(&e);
	}
	printf(bad ? "%d checks failed\n" : "all tests passed\n", bad);
	return !!bad;
}
