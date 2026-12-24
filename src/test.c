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

		if (!(sys & (SYS_GPS | SYS_GLO | SYS_CMP)) || !kg_look(orbits, sat, t, p, &v) || v.el < 10)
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

			r[0] = v.num;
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

static void session(const char *name, const char *rnx, gtime_t t, double lat, double lon, double alt, double speed, double noise, int wrong, bool hint, double assumed)
{
	static struct kg_engine e, truth;
	double p[3], v[3], E[9], pos[3] = { lat * D2R, lon * D2R, alt }, ve[3] = { speed, 0, 0 }, err = 0, worst = 0, early = 0;
	uint8_t b[0x15d4], list[3200];
	int first = -1, still = 0;

	kg_engine_init(&e);
	kg_engine_init(&truth);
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
		}
		for (int k = 0; k < 3; k++)
			p[k] += v[k];
	}
	printf("%-28s first position after %d s, worst error after 40 s %.1f m, at the end %.1f m, speed %.2f m/s, clock %.3f ppm, accuracy %.1f m, still %d\n", name, first, worst, err,
	       hypot(e.fix.ve, e.fix.vn), e.fix.drift * 1e6, e.fix.hacc, still);
	CHECK(first >= 0 && first < (assumed ? 16 : 5), "no quick first position");
	CHECK(early < 60, "first positions %.0f m wrong", early);
	CHECK(worst < 6 + 2 * noise, "position wrong");
	CHECK(fabs(hypot(e.fix.ve, e.fix.vn) - speed) < 0.5, "speed wrong");
	CHECK(speed ? still < 5 : still > 80, "standing still not seen correctly");
	CHECK(fabs(e.fix.drift * 1e6 + 0.4) < 0.01, "clock wrong");
	kg_engine_free(&e);
	kg_engine_free(&truth);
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
		}
		kg_engine_free(&e);
	}
	printf(bad ? "%d checks failed\n" : "all tests passed\n", bad);
	return !!bad;
}
