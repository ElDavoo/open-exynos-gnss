/* SPDX-License-Identifier: MIT */
/* usage: test-predict OLD.rnx NEW.rnx HOURS  - calculates the orbits of OLD forward to HOURS after its last ones and compares with those of NEW */
#include "../src/session.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int cmp(const void *a, const void *b) { double x = *(double *)a - *(double *)b; return x < 0 ? -1 : x > 0; }
int main(int argc, char **argv)
{
	static struct kg_nav n;
	nav_t *real = calloc(1, sizeof(*real)), *old = calloc(1, sizeof(*old));
	gtime_t start = { 0 }, t;
	int steps = 0, sat;

	if (argc < 4)
		return 2;
	kg_nav_init(&n);
	readrnx(argv[1], 1, "", NULL, old, NULL);
	readrnx(argv[2], 1, "", NULL, real, NULL);
	for (int i = 0; i < old->n; i++)
		if (satsys(old->eph[i].sat, NULL) == SYS_GPS && timediff(old->eph[i].toe, start) > 0)
			start = old->eph[i].toe;
	printf("%d orbits; ", kg_orbits_load(&n, argv[1], start));
	t = timeadd(start, atof(argv[3]) * 3600);
	while ((sat = kg_predict_step(&n, t, NULL)))
		steps++;
	printf("%d steps, pole %.3f %.3f\n", steps, kg_pole[0] / AS2R, kg_pole[1] / AS2R);
	for (int sys = SYS_GPS; sys; sys = sys == SYS_GPS ? SYS_GLO : sys == SYS_GLO ? SYS_CMP : 0) {
		static double d[200], c[200], s[200];
		int k = 0;

		for (sat = 1; sat <= MAXSAT; sat++) {
			double a[3], b[3], ca, cb, var, best = 1e9;
			int prn;

			if (satsys(sat, &prn) != sys || !n.sigma[sat - 1])
				continue;
			if (sys == SYS_GLO) {
				geph2pos(t, &n.nav.geph[prn - 1], a, &ca, &var);
				for (int i = 0; i < real->ng; i++)
					if (real->geph[i].sat == sat && fabs(timediff(real->geph[i].toe, t)) < best) {
						best = fabs(timediff(real->geph[i].toe, t));
						geph2pos(t, &real->geph[i], b, &cb, &var);
					}
			} else {
				eph2pos(t, &n.nav.eph[sat - 1], a, &ca, &var);
				for (int i = 0; i < real->n; i++)
					if (real->eph[i].sat == sat && fabs(timediff(real->eph[i].toe, t)) < best) {
						best = fabs(timediff(real->eph[i].toe, t));
						eph2pos(t, &real->eph[i], b, &cb, &var);
					}
			}
			if (best > (sys == SYS_GLO ? 910 : 4000))
				continue;
			s[k] = n.sigma[sat - 1];
			c[k] = fabs(ca - cb) * CLIGHT;
			for (int i = 0; i < 3; i++)
				a[i] -= b[i];
			d[k++] = norm(a, 3);
		}
		qsort(d, k, sizeof(*d), cmp);
		qsort(c, k, sizeof(*c), cmp);
		if (k)
			printf("%s: %d satellites, orbit within %.0f m (half of them), %.0f m (90 %%); clock %.1f m, %.1f m; sigma given %.0f m\n", sys == SYS_GPS ? "GPS" : sys == SYS_GLO ? "GLONASS" : "BeiDou",
			       k, d[k / 2], d[k * 9 / 10], c[k / 2], c[k * 9 / 10], s[0]);
	}
	return 0;
}
