/* SPDX-License-Identifier: MIT */
/* Real messages: what the corrections of a recording do to the orbits of that time. usage: sbas-real MESSAGES ORBITS.rnx WEEK PRN LAT LON; MESSAGES: lines "tow prn hex"
 * PRN 183 to 191 (L1S of QZSS): the corrections of each station for its own place, beside what models of the air say; 301 to 314 (NavIC): its orbit beside the published one */
#include "../src/kgnss.h"
#include "../src/sbas.h"
#include "../src/session.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define SQR(x) ((x) * (x))
int main(int argc, char **argv)
{
	static struct kg_nav n;
	char hex[300];
	double tow, last = 0, x[3], pos[3];
	int prn, right = 0, used = 0, week;
	FILE *f = argc > 6 ? fopen(argv[1], "r") : NULL;

	if (!f)
		return 2;
	week = atoi(argv[3]);
	pos[0] = atof(argv[5]) * D2R; pos[1] = atof(argv[6]) * D2R; pos[2] = 50;
	pos2ecef(pos, x);
	kg_nav_init(&n);
	while (fscanf(f, "%lf %d %299s", &tow, &prn, hex) == 3) {
		uint8_t m[112] = { 0 };
		unsigned v;

		if (prn != atoi(argv[4]))
			continue;
		if (!last)
			printf("%d orbits\n", kg_orbits_load(&n, argv[2], gpst2time(week, tow)));
		for (int i = 0; i < 112 && sscanf(hex + 2 * i, "%2x", &v) == 1; i++)
			m[i] = v;
		if (prn > 300) {
			used += kg_irn_orbit(&n, prn - 300, gpst2time(week, tow), m[0] << 8 | m[1], m + 2) > 0;
			last = tow;
			continue;
		}
		right += kg_sbas_crc(m) == (getbitu(m, 226, 24));
		used += kg_sbas_message(&n, prn, gpst2time(week, tow), m);
		last = tow;
	}
	printf("%d messages right, %d used, %d satellites in the mask\n", right, used, n.nav.sbssat.nsat);
	memset(n.sigma, 0, sizeof(n.sigma));
	if (atoi(argv[4]) > 300) {
		static nav_t all;
		sta_t sta;
		int sat = satno(SYS_IRN, atoi(argv[4]) - 300);
		double rs[3], rt[3], d1, d2, var, d[3], back = 1e9;
		const eph_t *e = &n.nav.eph[sat - 1], *o = NULL;
		gtime_t t = gpst2time(week, last);

		readrnx(argv[2], 1, "", NULL, &all, &sta);
		for (int k = 0; k < all.n; k++)
			if (all.eph[k].sat == sat && fabs(timediff(all.eph[k].toe, t)) < back) {
				o = &all.eph[k];
				back = fabs(timediff(o->toe, t));
			}
		if (!e->sat || !o)
			return 1;
		eph2pos(t, e, rs, &d1, &var);
		eph2pos(t, o, rt, &d2, &var);
		for (int i = 0; i < 3; i++)
			d[i] = rs[i] - rt[i];
		ecef2pos(rs, pos);
		printf("%d frames used; the satellite stands at %.1f N %.1f E, %.0f km high. Beside the orbit published for L5 (%.0f s from its middle): %.2f m, clock %.2f m\n", used, pos[0] * R2D, pos[1] * R2D, pos[2] / 1e3, back,
		       norm(d, 3), (d1 - d2) * CLIGHT);
		return 0;
	}
	if (atoi(argv[4]) > 180) {
		static nav_t all;
		sta_t sta;
		struct kg_slas *s = &n.slas;
		gtime_t t = gpst2time(week, last);

		readrnx(argv[2], 1, "", NULL, &all, &sta);
		memset(n.sigma, 0, sizeof(n.sigma));
		for (int i = 0; i < s->n; i++)
			for (int k = 0; k < all.n; k++)
				if (all.eph[k].sat == s->sat[i] && (all.eph[k].iode & 255) == s->iod[i] && fabs(timediff(all.eph[k].toe, t)) < 7500)
					n.nav.eph[all.eph[k].sat - 1] = all.eph[k];
		for (int g = 0; g < 15; g++) {
			obsd_t o[23] = { 0 };
			double rs[138], dts[46], var[23], prc[23], away, r[3], los[3], azel[2], ion, tro, vi, sum = 0;
			int svh[23], k = 0, got;

			if (!s->gms[g].t.time)
				continue;
			pos[0] = s->where[g][0] * D2R; pos[1] = s->where[g][1] * D2R; pos[2] = s->where[g][2];
			pos2ecef(pos, r);
			for (int i = 0; i < s->n; i++)
				if (s->sat[i]) {
					o[k].sat = s->sat[i];
					o[k].time = t;
					o[k].code[0] = CODE_L1C;
					o[k++].P[0] = 2.2e7;
				}
			satposs(t, o, k, &n.nav, EPHOPT_BRDC, rs, dts, var, svh);
			got = kg_slas_correct(&n, o, k, r, rs, prc, &away);
			printf("station %2d (%.2f N %.2f E): %d satellites, left over in m:", g, pos[0] * R2D, pos[1] * R2D, got);
			for (int i = 0; i < k; i++) {
				char id[8];

				if (isnan(prc[i]))
					continue;
				geodist(rs + 6 * i, r, los);
				satazel(pos, los, azel);
				ionocorr(t, &n.nav, o[i].sat, pos, azel, IONOOPT_BRDC, &ion, &vi);
				tropcorr(t, &n.nav, pos, azel, TROPOPT_SAAS, &tro, &vi);
				satno2id(o[i].sat, id);
				printf(" %s %+.1f", id, prc[i] + ion + tro);
				sum += SQR(prc[i] + ion + tro);
			}
			printf("; %.1f on average\n", sqrt(sum / (got ? got : 1)));
		}
		return 0;
	}
	{                                       /* the orbits that the satellites sent then: those that the messages mean */
		static nav_t all;
		sta_t sta;

		readrnx(argv[2], 1, "", NULL, &all, &sta);
		for (int i = 0; i < n.nav.sbssat.nsat; i++)
			for (int k = 0; k < all.n; k++)
				if (all.eph[k].sat == n.nav.sbssat.sat[i].sat && all.eph[k].iode == n.nav.sbssat.sat[i].lcorr.iode && fabs(timediff(all.eph[k].toe, gpst2time(week, last))) < 7500)
					n.nav.eph[all.eph[k].sat - 1] = all.eph[k];
		freenav(&all, 0xff);
	}
	{
		gtime_t t = gpst2time(week, last);
		obsd_t o[32] = { 0 };
		double rs[192], dts[64], var[32], r0[192], d0[64], los[3], azel[2], ion, bent, vi;
		bool ok[32];
		int svh[32], k = 0;

		for (int i = 1; i <= 32; i++)
			if (kg_orbit(&n, satno(SYS_GPS, i), t)) {
				o[k].sat = satno(SYS_GPS, i);
				o[k].time = t;
				o[k].code[0] = CODE_L1C;
				o[k++].P[0] = 2.2e7;
			}
		satposs(t, o, k, &n.nav, EPHOPT_BRDC, rs, dts, var, svh);
		memcpy(r0, rs, sizeof(rs));
		memcpy(d0, dts, sizeof(dts));
		for (int i = 0; i < n.nav.sbssat.nsat; i++) {
			const sbssatp_t *p = &n.nav.sbssat.sat[i];
			int g, sys = satsys(p->sat, &g);

			if (sys == SYS_GPS && p->lcorr.t0.time)
				printf("G%02d orbit number: message %d, satellite %d (%+.0f s), fast %.2f m, quality %d, age %.0f and %.0f s\n", g, p->lcorr.iode, n.nav.eph[p->sat - 1].iode, timediff(n.nav.eph[p->sat - 1].toe, t), p->fcorr.prc, p->fcorr.udre, timediff(t, p->fcorr.t0), timediff(t, p->lcorr.t0));
		}
		printf("%d of %d satellites corrected\n", kg_sbas_correct(&n, o, k, x, rs, dts, var, ok), k);
		for (int i = 0; i < k; i++) {
			double d[3];
			int g;

			satsys(o[i].sat, &g);
			geodist(rs + 6 * i, x, los);
			if (satazel(pos, los, azel) < 5 * D2R)
				continue;
			for (int j = 0; j < 3; j++)
				d[j] = rs[6 * i + j] - r0[6 * i + j];
			ionmodel(t, n.nav.ion_gps, pos, azel);
			ionocorr(t, &n.nav, o[i].sat, pos, azel, IONOOPT_BRDC, &bent, &vi);
			printf("G%02d elevation %2.0f: orbit %5.2f m, clock %6.2f m, together in the distance %5.2f m%s", g, azel[1] * R2D, norm(d, 3), (dts[2 * i] - d0[2 * i]) * CLIGHT, dot3(d, los) - (dts[2 * i] - d0[2 * i]) * CLIGHT, ok[i] ? "" : " (none)");
			if (kg_sbas_delay(&n, t, pos, azel, &ion))
				printf("; ionosphere %.1f m, GPS's own model %.1f m", ion, bent);
			printf("\n");
		}
	}
	return 0;
}
