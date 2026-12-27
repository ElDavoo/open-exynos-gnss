/* SPDX-License-Identifier: MIT */
/* Runs a recording of the core's traffic through the engine. usage: replay CAPTURE [LAT LON ALT] [-T 'Y M D H M S'] [-z TIMEZONE] [-o orbits.rnx] [-v] [-d] [-a: the position that an app gets from the raw measurements] [-n: prints the navigation messages] [-f: a recording of the open firmware] */
#include "session.h"
#include "raw.h"
#include <math.h>
#define SQR(x) ((x) * (x))
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int cmp(const void *a, const void *b) { double x = *(double *)a - *(double *)b; return x < 0 ? -1 : x > 0; }

/* The range rate from the Doppler and from the phase of the carrier against that at the known place, m/s; the error of the clock is the median of all */
static struct { double turns, before, sum[2], sq[2]; int n; uint8_t slips; } rate[256];
static void rates(struct kg_engine *e, const double *ref)
{
	gtime_t t = kg_time(e, e->clock);
	double r[2][KG_MAXMEAS], order[KG_MAXMEAS];
	int who[KG_MAXMEAS], n = 0;

	for (int i = 0; i < e->nmeas; i++) {
		const struct kg_meas *m = &e->meas[i];
		int q = m->num & 255, sys = satsys(m->sat, NULL);
		struct kg_view v;
		double at = e->clock / KG_TICK + m->trx, lam, dt = at - rate[q].before, turns = rate[q].turns;
		bool good = !isnan(m->turns) && !isnan(turns) && dt < 1.5 && rate[q].slips == m->slips && rate[q].before > 0;

		rate[q].before = at; rate[q].turns = m->turns; rate[q].slips = m->slips;
		if (!m->sat || !good || !kg_orbit(&e->nav, m->sat, t) || !kg_look(e, m->sat, timeadd(t, -dt / 2), ref, &v))
			continue;
		lam = CLIGHT / (sys == SYS_CMP ? FREQ1_CMP : sys == SYS_GLO ? FREQ1_GLO : FREQL1);
		r[1][n] = ((m->turns - turns) / dt + v.freq - kg_offset(&e->nav, sys)) * lam;
		kg_look(e, m->sat, t, ref, &v);
		r[0][n] = (-m->freq + v.freq) * lam;
		who[n++] = q;
	}
	for (int k = 0; k < 2 && n > 4; k++) {
		memcpy(order, r[k], n * sizeof(*order));
		qsort(order, n, sizeof(*order), cmp);
		for (int i = 0; i < n; i++) {
			double x = r[k][i] - order[n / 2];

			if (getenv("RATES") && k) printf("R %d %d %.3f %.3f\n", e->epochs, who[i], r[1][i], r[0][i]);
			rate[who[i]].sum[k] += x;
			rate[who[i]].sq[k] += x * x;
			rate[who[i]].n += k;
		}
	}
}
/* -b: what each satellite's pseudorange deviates at the known place, with all corrections; summed up here */
static double dev[MAXSAT + 1], devn[MAXSAT + 1], dev2[MAXSAT + 1];
static void deviate(struct kg_engine *e, const double *ref, const double *rpos)
{
	obsd_t o[KG_MAXMEAS];
	double rs[6 * KG_MAXMEAS], dts[2 * KG_MAXMEAS], var[KG_MAXMEAS], v[KG_MAXMEAS], base = 0, w = 0;
	int svh[KG_MAXMEAS], n = 0;
	gtime_t t = kg_time(e, e->clock);

	for (int i = 0; i < e->nmeas; i++) {
		struct kg_meas *m = &e->meas[i];
		struct kg_view look;

		if (!m->sat || !(m->flags & 0x20) || m->cn0 < 18 || !kg_orbit(&e->nav, m->sat, t) || !kg_look(e, m->sat, t, ref, &look))
			continue;
		memset(&o[n], 0, sizeof(o[n]));
		o[n].time = t;
		o[n].sat = m->sat;
		o[n].code[0] = satsys(m->sat, NULL) == SYS_CMP ? CODE_L2I : CODE_L1C;
		o[n].P[0] = CLIGHT * (look.delay + remainder(time2gpst(t, NULL) + m->trx - look.delay - m->ttx, 1));
		n++;
	}
	if (!n)
		return;
	satposs(t, o, n, &e->nav.nav, EPHOPT_BRDC, rs, dts, var, svh);
	for (int i = 0; i < n; i++) {
		double los[3], azel[2], r = geodist(rs + 6 * i, ref, los), ion = 0, tro = 0, x, f = sat2freq(o[i].sat, o[i].code[0], &e->nav.nav);
		int sys = satsys(o[i].sat, NULL);

		satazel(rpos, los, azel);
		ionocorr(t, &e->nav.nav, o[i].sat, rpos, azel, IONOOPT_BRDC, &ion, &x);
		tropcorr(t, &e->nav.nav, rpos, azel, TROPOPT_SAAS, &tro, &x);
		v[i] = o[i].P[0] - (r - CLIGHT * dts[2 * i] + ion * SQR(FREQL1 / f) + tro) - (sys == SYS_GLO ? 0 : CLIGHT * e->nav.nav.eph[o[i].sat - 1].tgd[0]);
		if (sys == SYS_GPS)
			base += v[i], w++;
	}
	if (w >= 3 && getenv("CLOCK"))
		printf("CLOCK %.6f %.2f\n", (double)(e->clock) / KG_TICK, base / w);
	for (int i = 0; w >= 3 && i < n; i++) {
		double d = v[i] - base / w;

		dev[o[i].sat] += d;
		dev2[o[i].sat] += d * d;
		devn[o[i].sat]++;
	}
}
/* -a: as an app does it, with nothing but the values for Android's GnssMeasurement (and the orbits) */
static int app_position(const struct kg_engine *e, double *pos, double *drift)
{
	struct kg_raw r[KG_MAXMEAS];
	struct kg_raw_clock c;
	obsd_t o[KG_MAXMEAS];
	prcopt_t opt = prcopt_default;
	sol_t sol = { 0 };
	char msg[128] = "";
	int n = kg_raw(e, &c, r, KG_MAXMEAS), k = 0;
	const int64_t day = 86400LL * 1000000000, week = 7 * day;

	if (!c.full)
		return 0;
	for (int i = 0; i < n; i++) {
		int64_t gps = c.ns - c.full_bias, period = week, at = gps, d;
		bool glo = r[i].state & RAW_TOD_KNOWN;
		int sat = kg_sat(&e->nav, r[i].num);

		if (!sat || r[i].cn0 < 15)
			continue;
		if (glo) { period = day; at = gps - (int64_t)c.leap * 1000000000 + 3 * 3600LL * 1000000000; }
		else if (kg_is_bds(r[i].num)) at = gps - 14LL * 1000000000;
		d = (at - r[i].sent) % period;
		if (d < 0)
			d += period;
		memset(&o[k], 0, sizeof(o[k]));
		o[k].P[0] = (d + r[i].offset * (1 - c.drift * 1e-9) - c.bias) * 1e-9 * CLIGHT;
		if (o[k].P[0] < 1.5e7 || o[k].P[0] > 5e7)
			continue;
		o[k].time = timeadd(timeadd(gpst2time(0, 0), (double)(gps / 1000000000)), (gps % 1000000000 + r[i].offset - c.bias) * 1e-9);
		o[k].sat = sat; o[k].rcv = 1; o[k].SNR[0] = r[i].cn0;
		o[k].code[0] = satsys(sat, NULL) == SYS_CMP ? CODE_L2I : CODE_L1C;
		o[k].D[0] = -r[i].rate * r[i].freq / CLIGHT;
		k++;
	}
	opt.navsys = SYS_GPS | SYS_GLO | SYS_CMP; opt.ionoopt = IONOOPT_BRDC; opt.tropopt = TROPOPT_SAAS; opt.elmin = 5 * D2R;
	if (k < 5 || !pntpos(o, k, &e->nav.nav, &opt, &sol, NULL, NULL, msg))
		return 0;
	matcpy(pos, sol.rr, 3, 1);
	*drift = c.drift;
	return k;
}
static double slot_value(const struct kg_engine *e, int sat, int sigma)
{
	for (int k = 0; k < KG_SLOTS; k++)
		if (sat && e->slot[k].sat == sat)
			return sigma ? sqrt(e->P[X_M + k][X_M + k]) : e->x[X_M + k];
	return 0;
}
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
	static double app[100000], away[100000];
	int nd = 0, in = 0, orbits = 0, apps = 0, tried = 0;
	bool as_app = false, pages = false, ours = false;

	if (!f)
		return 1;
	for (int i = 2; i < argc; i++) {
		verbose |= !strcmp(argv[i], "-v");
		detail |= !strcmp(argv[i], "-d");
		as_app |= !strcmp(argv[i], "-a");
		pages |= !strcmp(argv[i], "-n");
		ours |= !strcmp(argv[i], "-f");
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
	{                                       /* our firmware says its name at the start; or -f */
		static char all[1 << 24];
		size_t n = fread(all, 1, sizeof(all), f);

		e.nav.ours = ours || memmem(all, n, "open-exynos-gnss", 16);
		rewind(f);
	}
	kg_hint_zone(&e, zone);
	if (fread(h, 1, 16, f) == 16 && h[2] == 7) {    /* a recording of kgnss -r: with its start conditions */
		double d[6];

		if (fread(d, 1, sizeof(d), f) != sizeof(d))
			return 1;
		start.time = d[0];
		start.sec = d[1];
		if (d[5] > 0) {
			memcpy(e.hint, d + 2, 3 * sizeof(double));
			e.hint_unc = d[5];
			e.hinted = true;
		}
	} else {
		rewind(f);
	}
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
			if (m.mid == 0x51 && pages) {
				struct kg_page p;

				if (kg_page(&e.nav, m.data, m.len, &p)) {
					printf("page %d %d %d ", p.num, p.sub, p.frame);
					for (int k = 0; k < p.len; k++)
						printf("%02x", p.data[k]);
					puts("");
				}
			}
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

				if (have)
					deviate(&e, ref, rpos), rates(&e, ref);

				if (detail && e.run)
					for (int i = 0; i < e.nmeas; i++) {
						char id[16] = "-";

						if (e.meas[i].sat)
							satno2id(e.meas[i].sat, id);
						printf("   %3d %s flags %x CN0 %.0f el %.0f residual %.1f sigma %.1f %s Doppler %.0f rate %.3f %.2f epoch %d echo %.0f+-%.0f\n", e.meas[i].num, id, e.meas[i].flags,
						       e.meas[i].cn0, e.meas[i].el, e.meas[i].res, e.meas[i].sg, e.meas[i].used ? "used" : "-", e.meas[i].freq, e.meas[i].rr, e.meas[i].rs, e.epochs, slot_value(&e, e.meas[i].sat, 0), slot_value(&e, e.meas[i].sat, 1));
					}
				if (!ok)
					continue;
				if (as_app && have) {
					double q[3], dr, u[3], d[3];

					tried++;
					if (app_position(&e, q, &dr)) {
						for (int i = 0; i < 3; i++) d[i] = q[i] - ref[i];
						matmul("NN", 3, 1, 3, E, d, u);
						app[apps] = hypot(u[0], u[1]);
						for (int i = 0; i < 3; i++) d[i] = q[i] - e.x[i];
						matmul("NN", 3, 1, 3, E, d, u);
						away[apps++] = hypot(u[0], u[1]);
					}
				}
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
	for (int q = 0; q < 256; q++)
		if (rate[q].n > 9)
			printf("satellite %3d, %3d rates against the known place: Doppler %+.3f +- %.3f, phase %+.3f +- %.3f m/s\n", q, rate[q].n, rate[q].sum[0] / rate[q].n,
			       sqrt(fmax(rate[q].sq[0] / rate[q].n - SQR(rate[q].sum[0] / rate[q].n), 0)), rate[q].sum[1] / rate[q].n,
			       sqrt(fmax(rate[q].sq[1] / rate[q].n - SQR(rate[q].sum[1] / rate[q].n), 0)));
	printf("%d epochs, %d positions, first after %.0f s, %d orbits, messages %u good %u bad", e.epochs, in, first, orbits, e.nav.good, e.nav.bad);
	if (nd) {
		qsort(dist, nd, sizeof(*dist), cmp);
		qsort(pull, nd, sizeof(*pull), cmp);
		printf("; error/accuracy 68 %%: %.2f", pull[nd * 68 / 100]);
		qsort(up, nd, sizeof(*up), cmp);
		printf("; distance median %.1f m, 68 %% %.1f m, 95 %% %.1f m, worst %.1f m; height %.1f m", dist[nd / 2], dist[nd * 68 / 100], dist[nd * 95 / 100], dist[nd - 1], up[nd / 2]);
	}
	printf("\n");
	if (apps) {
		qsort(app, apps, sizeof(*app), cmp);
		qsort(away, apps, sizeof(*away), cmp);
		printf("as an app: %d of %d epochs solved, distance median %.1f m, 95 %% %.1f m; from the filter's position median %.1f m\n", apps, tried, app[apps / 2], app[apps * 95 / 100], away[apps / 2]);
	}
	for (int i = 1; have && i <= MAXSAT; i++) {
		char id[16];

		if (devn[i] < 10)
			continue;
		satno2id(i, id);
		printf("%s:%.0f+-%.0f ", id, dev[i] / devn[i], sqrt(dev2[i] / devn[i] - SQR(dev[i] / devn[i])));
	}
	printf("\n");
	kg_engine_free(&e);
	return 0;
}
