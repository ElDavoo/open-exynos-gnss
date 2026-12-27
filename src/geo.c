/* SPDX-License-Identifier: MIT */
/* What the messages of SBAS are used for. The decoding and the models of RTCA DO-229 are those of RTKLIB */
#include "kgnss.h"
#include "sbas.h"
#include <math.h>
#include <string.h>

/*
 * SLAS: stations in Japan measure the distances to the satellites, and send how much each is beside the truth. IS-QZSS-L1S, messages 47 to 51. A position within some hundred km of a station has nearly the
 * same errors, so there is no model of the ionosphere and the troposphere for it: it is all in one number.
 */
/* a number with sign in two pieces: more than 32 bits */
static double getbits2(const uint8_t *b, int p1, int l1, int p2, int l2) { return getbits(b, p1, l1) * pow(2, l2) + getbitu(b, p2, l2); }
#ifndef P2_57
#define P2_57 6.938893903907228e-18
#endif
#ifndef P2_9
#define P2_9 0.001953125
#endif
#ifndef P2_8
#define P2_8 0.00390625
#endif
#ifndef P2_44
#define P2_44 5.684341886080802e-14
#endif
#ifndef P2_34
#define P2_34 5.820766091346741e-11
#endif
#ifndef P2_66
#define P2_66 1.355252715606881e-20
#endif
#define SQR(x) ((x) * (x))
static bool slas_message(struct kg_slas *s, int prn, gtime_t t, const uint8_t *b)
{
	static const float stations[15][3] = { { 43.15, 141.22, 50 }, { 38.27, 140.74, 200 }, { 0 }, { 36.58, 140.55, 150 }, { 0 }, { 36.40, 136.41, 50 }, { 34.71, 135.04, 200 }, { 34.35, 132.45, 50 },
		{ 33.60, 130.23, 50 }, { 30.55, 130.94, 100 }, { 28.42, 129.69, 50 }, { 26.15, 127.69, 100 }, { 24.73, 125.35, 100 }, { 24.37, 124.13, 100 }, { 27.09, 142.19, 100 } };
	int type = b[1] >> 2, n = 0, k = 0;

	/* everything from one satellite, until it is gone */
	if (s->prn != prn) {
		if (s->prn && fabs(timediff(t, s->heard)) < 60)
			return false;
		memset(s, 0, sizeof(*s));
		memcpy(s->where, stations, sizeof(stations));
		s->prn = prn;
	}
	if (type >= 47 && type <= 51)
		s->heard = t;
	switch (type) {
	case 47:
		for (int i = 0; i < 5; i++) {
			int c = getbitu(b, 14 + 42 * i, 6);

			if (c >= 15)
				continue;
			s->where[c][0] = getbits(b, 20 + 42 * i, 15) * 0.005;
			s->where[c][1] = getbits(b, 35 + 42 * i, 15) * 0.005 + 115;
			s->where[c][2] = getbitu(b, 50 + 42 * i, 6) * 50.0 - 100;
		}
		return true;
	case 48:
	case 51:
		/* the satellites of the mask, or in the same order those that are ill */
		for (int i = 0; i < 181; i++) {
			int sat = i < 64 ? (i < 32 ? satno(SYS_GPS, i + 1) : 0) : i < 73 ? satno(SYS_QZS, i + 129) : i < 109 ? satno(SYS_GLO, i - 72) : i < 145 ? satno(SYS_GAL, i - 108) : satno(SYS_CMP, i - 144);
			bool on = getbitu(b, 16 + i, 1);

			if (type == 51) {
				for (int j = 0; on && j < s->n; j++)
					s->ill[j] |= s->sat[j] == sat && sat;
			} else if (on && n < 23) {
				s->sat[n++] = sat;
			}
		}
		if (type == 51)
			return true;
		s->n = n;
		s->iodp = getbitu(b, 14, 2);
		s->t_mask = t;
		memset(s->ill, 0, sizeof(s->ill));
		return true;
	case 49:
		if ((int)getbitu(b, 223, 2) != s->iodp || !s->n)
			return false;
		for (int i = 0; i < 23; i++) {
			s->iod[i] = getbitu(b, 16 + i, 1) && k < 23 ? (int)getbitu(b, 39 + 8 * k, 8) : -1;
			k += s->iod[i] >= 0;
		}
		s->iodi = getbitu(b, 14, 2);
		s->t_iod = t;
		return true;
	case 50: {
		int c = getbitu(b, 18, 6);

		if (c >= 15)
			return false;
		s->gms[c].t = t;
		s->gms[c].iodp = getbitu(b, 14, 2);
		s->gms[c].iodi = getbitu(b, 16, 2);
		s->gms[c].ill = getbitu(b, 24, 1);
		for (int i = 0; i < 23; i++) {
			int v = getbitu(b, 25 + i, 1) && k < 14 ? getbits(b, 48 + 12 * k++, 12) : -2048;

			s->gms[c].prc[i] = v == -2048 ? NAN : v * 0.04f;
		}
		return true;
	}
	}
	return false;
}
int kg_slas_correct(const struct kg_nav *n, const obsd_t *obs, int num, const double *x, const double *rs, double *prc, double *away)
{
	const struct kg_slas *s = &n->slas;
	double pos[3], gpos[3], los[3], azel[2], ion, tro, var, mean = 0, best = 500e3, d, r[3], tg;
	gtime_t t;
	int c = -1, got = 0;

	for (int i = 0; i < num; i++)
		prc[i] = NAN;
	if (!s->prn || !num || norm(x, 3) < 1e6)
		return 0;
	t = obs[0].time;
	if (fabs(timediff(t, s->t_mask)) > 60 || fabs(timediff(t, s->t_iod)) > 60)
		return 0;
	for (int i = 0; i < 15; i++) {
		if (!s->where[i][0] || !s->gms[i].t.time || s->gms[i].ill || fabs(timediff(t, s->gms[i].t)) > 60 || s->gms[i].iodp != s->iodp || s->gms[i].iodi != s->iodi)
			continue;
		gpos[0] = s->where[i][0] * D2R; gpos[1] = s->where[i][1] * D2R; gpos[2] = s->where[i][2];
		pos2ecef(gpos, r);
		d = sqrt(SQR(r[0] - x[0]) + SQR(r[1] - x[1]) + SQR(r[2] - x[2]));
		if (d < best) {
			best = d;
			c = i;
		}
	}
	if (c < 0)
		return 0;
	*away = best;
	ecef2pos(x, pos);
	gpos[0] = s->where[c][0] * D2R; gpos[1] = s->where[c][1] * D2R; gpos[2] = s->where[c][2];
	for (int i = 0; i < num; i++)
		for (int k = 0; k < s->n; k++) {
			int sys, prn, iode;

			if (s->sat[k] != obs[i].sat || s->ill[k] || s->iod[k] < 0 || isnan(s->gms[c].prc[k]) || n->sigma[obs[i].sat - 1] || norm(rs + 6 * i, 3) < 1e6)
				continue;
			sys = satsys(obs[i].sat, &prn);
			iode = sys == SYS_GLO ? n->nav.geph[prn - 1].iode : n->nav.eph[obs[i].sat - 1].iode;
			if ((iode & 255) != s->iod[k] || geodist(rs + 6 * i, x, los) <= 0 || satazel(pos, los, azel) < 5 * D2R)
				continue;
			/* what our own models would say, and how much more air there is above us than above the station */
			ionocorr(t, &n->nav, obs[i].sat, pos, azel, IONOOPT_BRDC, &ion, &var);
			tropcorr(t, &n->nav, pos, azel, TROPOPT_SAAS, &tro, &var);
			tropcorr(t, &n->nav, gpos, azel, TROPOPT_SAAS, &tg, &var);
			prc[i] = s->gms[c].prc[k] - (tro - tg);
			mean += prc[i] + ion + tro;
			got++;
			break;
		}
	if (got < 3) {
		for (int i = 0; i < num; i++)
			prc[i] = NAN;
		return 0;
	}
	/* their clock is not ours: the corrected ones must fit to those without a correction */
	for (int i = 0; i < num; i++)
		prc[i] -= mean / got;
	return got;
}

bool kg_sbas_message(struct kg_nav *n, int prn, gtime_t t, const uint8_t bits[32])
{
	sbsmsg_t m = { .prn = prn };
	double tow;
	int type = bits[1] >> 2;

	if (!t.time || kg_sbas_index(prn) < 0)
		return false;
	if (kg_is_l1s(prn))
		return slas_message(&n->slas, prn, t, bits);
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

/* ---- NavIC, subframe 2: like CNAV-2 of GPS, with changes of the axis and the mean motion that RTKLIB does not know. A frame comes every 18 s, so the values for now are put in ---- */
int kg_irn_orbit(struct kg_nav *n, int prn, gtime_t t, int toi, const uint8_t *b)
{
	int sat = satno(SYS_IRN, prn), week = getbitu(b, 0, 13) + 1024, ura = getbits(b, 27, 5);
	double tow = getbitu(b, 13, 8) * 7200.0 + toi * 18.0 - 18, tk, a0, a, dn;
	eph_t e = { .sat = sat };

	/* the checksum is right, but is it the time that it should be? */
	if (!sat || getbitu(b, 570, 6) != (unsigned)prn || fabs(timediff(gpst2time(week, tow), t)) > 1)
		return 0;
	e.iode = e.iodc = getbitu(b, 23, 4);
	e.sva = ura == 15 || ura == -16 ? 15 : ura < 0 ? 0 : ura;
	e.svh = getbitu(b, 22, 1) | getbitu(b, 21, 1) << 1;
	e.toes = getbitu(b, 32, 11) * 300.0;
	e.toe = gpst2time(week, e.toes);
	if (timediff(e.toe, t) > 302400)
		e.toe = timeadd(e.toe, -604800);
	else if (timediff(e.toe, t) < -302400)
		e.toe = timeadd(e.toe, 604800);
	time2gpst(e.toe, &e.week);
	e.toc = e.toe;
	e.ttr = t;
	tk = timediff(t, e.toe);
	a0 = 42164200.0 + getbits(b, 43, 26) * P2_9;
	a = a0 + getbits(b, 69, 26) * P2_21 * tk;
	dn = getbits(b, 95, 19) * P2_44 * SC2RAD + 0.5 * getbits(b, 114, 23) * P2_57 * SC2RAD * tk;
	e.A = a;
	e.deln = dn;
	e.M0 = getbits2(b, 137, 1, 138, 32) * P2_32 * SC2RAD;
	e.e = (getbitu(b, 170, 1) * 4294967296.0 + getbitu(b, 171, 32)) * P2_34;
	e.omg = getbits2(b, 203, 1, 204, 32) * P2_32 * SC2RAD;
	e.OMG0 = getbits2(b, 236, 1, 237, 32) * P2_32 * SC2RAD;
	e.OMGd = getbits(b, 269, 25) * P2_44 * SC2RAD;
	e.i0 = getbits2(b, 294, 1, 295, 32) * P2_32 * SC2RAD;
	e.idot = getbits(b, 327, 15) * P2_44 * SC2RAD;
	e.cis = getbits(b, 342, 16) * P2_30;
	e.cic = getbits(b, 358, 16) * P2_30;
	e.crs = getbits(b, 374, 24) * P2_8;
	e.crc = getbits(b, 398, 24) * P2_8;
	e.cus = getbits(b, 422, 21) * P2_30;
	e.cuc = getbits(b, 443, 21) * P2_30;
	e.f0 = getbits(b, 464, 29) * P2_35;
	e.f1 = getbits(b, 493, 22) * P2_50;
	e.f2 = getbits(b, 515, 15) * P2_66;
	/* for the pilot, if its delay is told */
	e.tgd[0] = (getbits(b, 530, 12) - (getbitu(b, 566, 1) ? getbits(b, 542, 12) : 0)) * P2_35;
	e.fit = 2;
	n->nav.eph[sat - 1] = e;
	n->sigma[sat - 1] = 0;
	return sat;
}
