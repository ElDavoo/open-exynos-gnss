// SPDX-License-Identifier: MIT
/* supl SERVER|FILE RINEX: asks the server, or reads an LPP message, and compares the orbits with those of a RINEX file, half way between both */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "kgnss.h"
#include "supl.h"
int main(int argc, char **argv)
{
	static struct kg_orbits o;
	static const struct { int sys; const char *name; } sy[] = { { SYS_GPS, "GPS" }, { SYS_GAL, "Galileo" }, { SYS_CMP, "BeiDou" }, { SYS_GLO, "GLONASS" } };
	nav_t *r = calloc(1, sizeof(*r));
	char why[80] = "";
	bool last, bad = false;
	int n;

	if (argc < 3)
		return 2;
	if (strchr(argv[1], ':')) {
		n = kg_supl(argv[1], utc2gpst(timeget()), &o, why, sizeof(why));
	} else {
		static uint8_t d[1 << 16];
		FILE *f = fopen(argv[1], "rb");

		n = f ? kg_lpp_decode(d, fread(d, 1, sizeof(d), f), utc2gpst(timeget()), &o, &last) : -1;
	}
	readrnx(argv[2], 1, "", NULL, r, NULL);
	printf("%d orbits %s\nionosphere %.3g %.3g %.3g %.3g %.0f %.0f %.0f %.0f\n", n, why, o.ion[0], o.ion[1], o.ion[2], o.ion[3], o.ion[4], o.ion[5], o.ion[6], o.ion[7]);
	printf("RINEX      %.3g %.3g %.3g %.3g %.0f %.0f %.0f %.0f\n", r->ion_gps[0], r->ion_gps[1], r->ion_gps[2], r->ion_gps[3], r->ion_gps[4], r->ion_gps[5], r->ion_gps[6], r->ion_gps[7]);
	for (int s = 0; s < 4; s++) {
		double worst = 0, clock = 0;
		int all = 0, same = 0, chan = 0, exact = 0;

		for (int i = 0; i < (sy[s].sys == SYS_GLO ? NSATGLO : o.n); i++) {
			const bool glo = sy[s].sys == SYS_GLO;
			const eph_t *e = &o.eph[i];
			const geph_t *g = &o.geph[i];
			double a[3], b[3], ca, cb, v, best = 7300, d = 0;
			int k0 = -1;

			if (glo ? !g->sat : satsys(e->sat, NULL) != sy[s].sys)
				continue;
			all++;
			for (int k = 0; k < (glo ? r->ng : r->n); k++) {
				double dt = glo ? timediff(r->geph[k].toe, g->toe) : timediff(r->eph[k].toe, e->toe);

				if ((glo ? r->geph[k].sat == g->sat : r->eph[k].sat == e->sat && (sy[s].sys != SYS_GAL || r->eph[k].code & 1 << 9)) && fabs(dt) < fabs(best))
					best = dt, k0 = k;
			}
			if (k0 < 0)
				continue;
			same++;
			exact += best == 0;
			if (glo) {
				geph2pos(timeadd(g->toe, best / 2), g, a, &ca, &v);
				geph2pos(timeadd(g->toe, best / 2), &r->geph[k0], b, &cb, &v);
				chan += g->frq != r->geph[k0].frq;
			} else {
				eph2pos(timeadd(e->toe, best / 2), e, a, &ca, &v);
				eph2pos(timeadd(e->toe, best / 2), &r->eph[k0], b, &cb, &v);
				ca += e->tgd[0] - r->eph[k0].tgd[0];
			}
			for (int j = 0; j < 3; j++)
				d += (a[j] - b[j]) * (a[j] - b[j]);
			if (argc > 3)
				printf("  sat %d beside %.0f s: %.2f m, clock %.2f m, health %d %d\n", glo ? g->sat : e->sat, best, sqrt(d), (ca - cb) * CLIGHT, glo ? g->svh : e->svh, glo ? r->geph[k0].svh : r->eph[k0].svh);
			worst = fmax(worst, sqrt(d));
			clock = fmax(clock, fabs(ca - cb) * CLIGHT);
		}
		printf("%-8s %d orbits, %d in the RINEX file, %d of them the same time; largest difference: orbit %.3f m, clock %.3f m%s\n", sy[s].name, all, same, exact, worst, clock, chan ? ", WRONG CHANNELS" : "");
		bad |= chan || worst > 30;
	}
	return n < 1 || bad;
}
