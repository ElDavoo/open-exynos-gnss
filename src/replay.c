/* SPDX-License-Identifier: MIT */
/* Runs a recording of the core's traffic through the engine. usage: replay CAPTURE [LAT LON ALT] [-T 'Y M D H M S'] [-z TIMEZONE] [-o orbits.rnx] [-v] [-d] */
#include "session.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int cmp(const void *a, const void *b) { double x = *(double *)a - *(double *)b; return x < 0 ? -1 : x > 0; }

int main(int argc, char **argv)
{
	FILE *f = argc > 1 ? fopen(argv[1], "rb") : NULL;
	static struct kg_engine e;
	static struct kg_parser ps;
	static double dist[100000], up[100000];
	double ref[3], rpos[3], E[9], first = -1, t0 = -1;
	bool have = argc > 4 && argv[2][0] != '-', verbose = false, detail = false;
	const char *rnx = NULL, *zone = NULL;
	uint8_t h[16], buf[65536];
	gtime_t start = epoch2time((double[]){ 2026, 12, 24, 17, 5, 0 });
	static double pull[100000];
	int nd = 0, in = 0, orbits = 0;

	if (!f)
		return 1;
	for (int i = 2; i < argc; i++) {
		verbose |= !strcmp(argv[i], "-v");
		detail |= !strcmp(argv[i], "-d");
		if (!strcmp(argv[i], "-z") && i + 1 < argc)
			zone = argv[i + 1];
		if (!strcmp(argv[i], "-T") && i + 1 < argc)
			str2time(argv[i + 1], 0, 40, &start);
		if (!strcmp(argv[i], "-o") && i + 1 < argc)
			rnx = argv[i + 1];
	}
	if (have) {
		rpos[0] = atof(argv[2]) * D2R; rpos[1] = atof(argv[3]) * D2R; rpos[2] = atof(argv[4]);
		pos2ecef(rpos, ref);
		xyz2enu(rpos, E);
	}
	kg_engine_init(&e);
	kg_hint_zone(&e, zone);
	if (rnx)                                /* public orbits instead of those in the recording */
		printf("%d orbits from the file; ", kg_orbits_load(&e.nav, rnx, start));
	while (fread(h, 1, 16, f) == 16) {
		uint32_t n = h[4] | h[5] << 8 | h[6] << 16 | (uint32_t)h[7] << 24;
		uint64_t ns;
		struct kg_msg m;
		double t;

		memcpy(&ns, h + 8, 8);
		t = ns / 1e9;
		if (t0 < 0)
			t0 = t;
		if (n > sizeof(buf) || fread(buf, 1, n, f) != n)
			break;
		if (h[2] == 4)                  /* reset */
			ps.len = ps.done = 0;
		if (h[2] != 0)
			continue;
		kg_push(&ps, buf, n);
		while (kg_next(&ps, &m)) {
			if (m.mid == 0x51) {
				int sat = kg_nav_message(&e.nav, m.data, m.len, e.run ? kg_time(&e, e.clock) : e.g0);
				char id[16];

				if (sat && (orbits++, verbose)) {
					satno2id(sat, id);
					printf("%8.2f orbit of %s\n", t - t0, id);
				}
			} else if (m.mid == 0x49) {
				if (!e.g0.time)         /* stands for the system clock */
					kg_set_time(&e, 0, start);
				bool ok = kg_engine_epoch(&e, m.data, m.len);

				if (detail && e.run)
					for (int i = 0; i < e.nmeas; i++) {
						char id[16] = "-";

						if (e.meas[i].sat)
							satno2id(e.meas[i].sat, id);
						printf("   %3d %s flags %x CN0 %.0f el %.0f residual %.1f sigma %.1f %s Doppler %.0f rate %.3f %.2f epoch %d\n", e.meas[i].num, id, e.meas[i].flags,
						       e.meas[i].cn0, e.meas[i].el, e.meas[i].res, e.meas[i].sg, e.meas[i].used ? "used" : "-", e.meas[i].freq, e.meas[i].rr, e.meas[i].rs, e.epochs);
					}
				if (!ok)
					continue;
				if (first < 0)
					first = t - t0;
				in++;
				if (have) {
					double p[3] = { e.x[0] - ref[0], e.x[1] - ref[1], e.x[2] - ref[2] }, u[3];

					matmul("NN", 3, 1, 3, E, p, u);
					dist[nd] = hypot(u[0], u[1]);
					pull[nd] = dist[nd] / e.fix.hacc;
					up[nd++] = u[2];
					if (verbose)
						printf("%8.2f %5.1f m (%6.1f E %6.1f N %6.1f U) accuracy %.1f speed %.2f satellites %d drift %.3f ppm GLONASS %.0f BeiDou %.0f %s\n", t - t0,
						       dist[nd - 1], u[0], u[1], u[2], e.fix.hacc, hypot(e.fix.ve, e.fix.vn), e.fix.used, e.fix.drift * 1e6, e.x[X_G], e.x[X_C], e.still ? "still" : "");
				}
			}
		}
	}
	printf("%d epochs, %d positions, first after %.0f s, %d orbits, messages %u good %u bad", e.epochs, in, first, orbits, e.nav.good, e.nav.bad);
	if (nd) {
		qsort(dist, nd, sizeof(*dist), cmp);
		qsort(pull, nd, sizeof(*pull), cmp);
		printf("; error/accuracy 68 %%: %.2f", pull[nd * 68 / 100]);
		qsort(up, nd, sizeof(*up), cmp);
		printf("; distance median %.1f m, 68 %% %.1f m, 95 %% %.1f m, worst %.1f m; height %.1f m", dist[nd / 2], dist[nd * 68 / 100], dist[nd * 95 / 100], dist[nd - 1], up[nd / 2]);
	}
	printf("\n");
	kg_engine_free(&e);
	return 0;
}
