/* SPDX-License-Identifier: MIT */
/* What the messages of SBAS are used for. The decoding and the models of RTCA DO-229 are those of RTKLIB */
#include "kgnss.h"
#include "sbas.h"
#include <math.h>
#include <string.h>

bool kg_sbas_message(struct kg_nav *n, int prn, gtime_t t, const uint8_t bits[32])
{
	sbsmsg_t m = { .prn = prn };
	double tow;
	int type = bits[1] >> 2;

	if (!t.time || prn < SBAS_MIN || prn > SBAS_MAX)
		return false;
	tow = time2gpst(t, &m.week);
	m.tow = (int)floor(tow + 0.5);
	memcpy(m.msg, bits, 29);
	m.msg[28] &= 0xc0;
	/* the orbit of the satellite itself is good for itself; everything else belongs together, so it has to come from one */
	if (type == 9)
		return sbsupdatecorr(&m, &n->nav) == 9;
	if (n->sbas != prn) {
		if (n->sbas && fabs(timediff(t, n->sbas_heard)) < 60)
			return false;
		n->sbas = prn;
		memset(&n->nav.sbssat, 0, sizeof(n->nav.sbssat));
		memset(n->nav.sbsion, 0, sizeof(n->nav.sbsion));
	}
	n->sbas_heard = t;
	return sbsupdatecorr(&m, &n->nav) >= 0;
}
static const sbssatp_t *entry(const nav_t *nav, int sat)
{
	for (int i = 0; i < nav->sbssat.nsat; i++)
		if (nav->sbssat.sat[i].sat == sat)
			return &nav->sbssat.sat[i];
	return NULL;
}
int kg_sbas_correct(const struct kg_nav *n, const obsd_t *obs, int num, const double *x, double *rs, double *dts, double *var, bool *ok)
{
	double r[KG_MAXMEAS][3], d[KG_MAXMEAS], v[KG_MAXMEAS], mean = 0, los[3];
	int got = 0, all = 0;

	for (int i = 0; i < num; i++)
		ok[i] = false;
	if (!n->sbas || num > KG_MAXMEAS)
		return 0;
	for (int i = 0; i < num; i++) {
		int prn, sys = satsys(obs[i].sat, &prn), iode;
		const sbssatp_t *p = entry(&n->nav, obs[i].sat);

		if (!p || (sys != SYS_GPS && sys != SYS_GLO) || n->sigma[obs[i].sat - 1] || norm(rs + 6 * i, 3) < 1e6)
			continue;
		/* the corrections are for one certain orbit */
		iode = sys == SYS_GLO ? n->nav.geph[prn - 1].iode : n->nav.eph[obs[i].sat - 1].iode;
		if (p->lcorr.iode != iode)
			continue;
		memcpy(r[i], rs + 6 * i, sizeof(r[i]));
		d[i] = dts[2 * i];
		if (!sbssatcorr(obs[i].time, obs[i].sat, &n->nav, r[i], &d[i], &v[i]))
			continue;
		ok[i] = true;
		all++;
		if (sys != SYS_GPS || geodist(rs + 6 * i, x, los) <= 0)
			continue;
		mean += CLIGHT * (d[i] - dts[2 * i]);
		for (int k = 0; k < 3; k++)
			mean -= (r[i][k] - rs[6 * i + k]) * los[k];
		got++;
	}
	if (got < 3) {
		memset(ok, 0, num * sizeof(*ok));
		return 0;
	}
	mean /= got;
	for (int i = 0; i < num; i++) {
		if (ok[i]) {
			memcpy(rs + 6 * i, r[i], sizeof(r[i]));
			dts[2 * i] = d[i] - mean / CLIGHT;
			var[i] = v[i];
		} else if (satsys(obs[i].sat, NULL) == SYS_SBS && norm(rs + 6 * i, 3) > 1e6) {
			dts[2 * i] -= mean / CLIGHT;    /* it sends the time of its system */
			ok[i] = true;
		}
	}
	return all;
}
bool kg_sbas_delay(const struct kg_nav *n, gtime_t t, const double *pos, const double *azel, double *ion)
{
	double var = 0;

	return n->sbas && fabs(timediff(t, n->sbas_heard)) < 600 && sbsioncorr(t, &n->nav, pos, azel, ion, &var) && *ion > 0;
}
