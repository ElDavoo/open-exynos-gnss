// SPDX-License-Identifier: MIT
/* supl SERVER RINEX: asks the server and compares the orbits with those of a RINEX file, half way between both */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "supl.h"
int main(int argc, char **argv)
{
	static eph_t e[MAXPRNGPS];
	nav_t *r = calloc(1, sizeof(*r));
	double ion[8] = { 0 }, worst = 0, clock = 0;
	char why[80] = "";
	int n, same = 0;

	if (argc < 3)
		return 2;
	n = kg_supl(argv[1], utc2gpst(timeget()), e, ion, why, sizeof(why));
	printf("%d orbits %s; ionosphere %.3g %.3g %.3g %.3g %.0f %.0f %.0f %.0f\n", n, why, ion[0], ion[1], ion[2], ion[3], ion[4], ion[5], ion[6], ion[7]);
	for (int i = 0; i < (argc > 3 ? n : 0); i++)
		printf("sat %d iode %d week %d toe %.0f sqrtA %.4f e %.5f i %.4f\n", e[i].sat, e[i].iode, e[i].week, e[i].toes, sqrt(e[i].A), e[i].e, e[i].i0);
	readrnx(argv[2], 1, "", NULL, r, NULL);
	printf("RINEX: %.3g %.3g %.3g %.3g %.0f %.0f %.0f %.0f\n", r->ion_gps[0], r->ion_gps[1], r->ion_gps[2], r->ion_gps[3], r->ion_gps[4], r->ion_gps[5], r->ion_gps[6], r->ion_gps[7]);
	for (int i = 0; i < n; i++)
	printf("%d orbits in the file\n", r->n);
	for (int i = 0; i < n; i++)
		for (int k = 0; k < r->n; k++)
			if (r->eph[k].sat == e[i].sat && fabs(timediff(r->eph[k].toe, e[i].toe)) < 7300) {
				double a[3], b[3], ca, cb, v, d = 0;

				eph2pos(timeadd(e[i].toe, timediff(r->eph[k].toe, e[i].toe) / 2), &e[i], a, &ca, &v);
				eph2pos(timeadd(e[i].toe, timediff(r->eph[k].toe, e[i].toe) / 2), &r->eph[k], b, &cb, &v);
				for (int j = 0; j < 3; j++)
					d += (a[j] - b[j]) * (a[j] - b[j]);
				worst = fmax(worst, sqrt(d));
				clock = fmax(clock, fabs(ca - cb) * CLIGHT + fabs(e[i].tgd[0] - r->eph[k].tgd[0]) * CLIGHT);
				same++;
				break;
			}
	printf("%d of them have a neighbour of at most 2 hours in the RINEX file; largest difference: orbit %.4f m, clock %.4f m\n", same, worst, clock);
	return n < 1;
}
