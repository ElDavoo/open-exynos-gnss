/* SPDX-License-Identifier: MIT */
/* The software receiver and the engine on a recording of raw samples.
 * usage: sdr-file SAMPLES -T UNIXTIME [-o ORBITS.rnx] [-z TIMEZONE | -p LAT LON ALT UNCERTAINTY] [-r LAT LON ALT] [-j THREADS] [-g (Galileo)] [-w SAVE.rnx] */
#include "sdr.h"
#include "gal.h"
#include "session.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

double kg_boottime(void);
int main(int argc, char **argv)
{
	FILE *f = argc > 1 ? fopen(argv[1], "rb") : NULL;
	static struct kg_engine e;
	struct kg_sdr *s = kg_sdr_new();
	static uint8_t b[4096 * 25];
	double unix_time = 0, ref[3] = { 0 }, rpos[3], E[9], cpu = 0;
	const char *rnx = NULL, *save = NULL;
	int threads = 8, sec = 0;
	bool gal = false;
	double gtook = 0;
	uint64_t next = 4092250;
	size_t n;
	gtime_t start = { 0 };

	if (!f || !s)
		return 1;
	kg_engine_init(&e);
	for (int i = 2; i < argc; i++) {
		if (!strcmp(argv[i], "-T") && i + 1 < argc) unix_time = atof(argv[++i]);
		else if (!strcmp(argv[i], "-o") && i + 1 < argc) rnx = argv[++i];
		else if (!strcmp(argv[i], "-w") && i + 1 < argc) save = argv[++i];
		else if (!strcmp(argv[i], "-g")) gal = true;
		else if (!strcmp(argv[i], "-j") && i + 1 < argc) threads = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-z") && i + 1 < argc) kg_hint_zone(&e, argv[++i]);
		else if (!strcmp(argv[i], "-p") && i + 4 < argc) kg_set_position(&e, atof(argv[i + 1]), atof(argv[i + 2]), atof(argv[i + 3]), atof(argv[i + 4])), i += 4;
		else if (!strcmp(argv[i], "-r") && i + 3 < argc) {
			rpos[0] = atof(argv[i + 1]) * D2R; rpos[1] = atof(argv[i + 2]) * D2R; rpos[2] = atof(argv[i + 3]); i += 3;
			pos2ecef(rpos, ref);
			xyz2enu(rpos, E);
		}
	}
	if (unix_time) {
		start.time = (time_t)unix_time;
		start.sec = unix_time - floor(unix_time);
		start = utc2gpst(start);
		kg_set_time(&e, 0, start);
	}
	if (rnx)
		printf("%d orbits\n", kg_orbits_load(&e.nav, rnx, start));
	kg_sdr_plan(s, &e);
	while ((n = fread(b, 1, sizeof(b), f)) > 0) {
		double c0 = kg_boottime();
		static uint8_t m[0x15d4];
		char t[600];
		size_t len;

		kg_sdr_feed(s, b, n);
		cpu += kg_boottime() - c0;
		if (kg_sdr_clock(s) / 4 < next)
			continue;
		next += 4092250;
		sec++;
		while (kg_sdr_words(s, m, &len)) {
			int sat = kg_nav_message(&e.nav, m, len, kg_time(&e, kg_sdr_clock(s)));

			if (sat)
				printf("orbit of satellite %d\n", sat);
		}
		len = kg_sdr_measure(s, &e, m, sizeof(m));
		if (gal) {
			uint64_t mask, end;
			const uint8_t *raw = kg_sdr_raw(s, &mask, &end);
			double c1 = kg_boottime();

			kg_gal_measure(&e, raw, mask, end, 10, 0, m, sizeof(m));
			gtook += kg_boottime() - c1;
			len = 16 + 116u * m[12];
		}
		if (!e.run && !e.verified && e.epochs < 1 && unix_time)
			kg_set_time(&e, 0, start);
		kg_engine_epoch(&e, m, len);
		kg_sdr_plan(s, &e);
		kg_sdr_state(s, t, sizeof(t));
		printf("%3d s  %s", sec, t);
		if (e.fix.valid) {
			double p[3], d[3], l[3] = { e.fix.lat * D2R, e.fix.lon * D2R, e.fix.alt };

			pos2ecef(l, p);
			if (norm(ref, 3) > 1) {
				for (int i = 0; i < 3; i++)
					p[i] -= ref[i];
				matmul("NN", 3, 1, 3, E, p, d);
				printf("| FIX used %d, %.1f m off, height %+.1f m, says %.0f m", e.fix.used, hypot(d[0], d[1]), d[2], e.fix.hacc);
			} else {
				printf("| FIX used %d, accuracy %.0f m", e.fix.used, e.fix.hacc);
			}
		}
		printf("\n");
		for (int i = 1; gal && e.run && i <= 36; i++) {
			double cn0, z = kg_gal_strength(i, &cn0);

			if (z > (getenv("KG_DETAIL") ? 0.1 : 4))
				printf("      E%02d %.1f sigma, %.1f dB-Hz\n", i, z, cn0);
			if (z > 0.1 && getenv("KG_GAL") && sec == atoi(getenv("KG_GAL")))
				kg_gal_show(i);
		}
		if (getenv("KG_DETAIL"))
			for (int i = 0; i < e.nmeas; i++)
				printf("      %2d flags %02x cn0 %.1f el %.0f res %.1f (%.1f) rate %.2f (%.2f) %s\n", e.meas[i].num, e.meas[i].flags, e.meas[i].cn0, e.meas[i].el, e.meas[i].res, e.meas[i].sg, e.meas[i].rr, e.meas[i].rs, e.meas[i].used ? "used" : "");
		if (sec == 2 || sec % 4 == 0)
			kg_sdr_search(s, sec == 2 ? 1000 : 3000, threads);
	}
	printf("tracking took %.1f ms per second of signal\n", 1000 * cpu / sec);
	if (gal)
		printf("Galileo took %.1f ms per second of signal\n", 1000 * gtook / sec);
	if (save)
		kg_orbits_save(&e.nav, save);
	return 0;
}
