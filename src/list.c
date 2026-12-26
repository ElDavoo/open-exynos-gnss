/* SPDX-License-Identifier: MIT */
/* The search list (message 0x13): tells the core which satellites to look for, and where. See PROTOCOL.md */
#include "kgnss.h"
#include <math.h>
#include <string.h>

struct out { uint8_t *p; };
static void put(struct out *o, uint32_t v, int n)
{
	while (n--) {
		*o->p++ = v;
		v >>= 8;
	}
}
static void entry(struct out *o, uint64_t clock, int num, int state, int type)
{
	put(o, clock, 4);
	put(o, clock >> 32, 4);
	put(o, num, 1);
	put(o, state, 1);
	put(o, type, 2);
}

bool kg_look(const struct kg_engine *e, int sat, gtime_t t, const double *p, struct kg_view *v)
{
	double rs[6], dts[2], var, los[3], azel[2], pos[3], r, rate, freq;
	double unc, later[3];
	int prn, sys = satsys(sat, &prn);

	kg_where(e, &unc);
	/* for a search, old orbits do: a few km after some hours */
	if (sys == SYS_GLO) {
		const geph_t *g = &e->nav.nav.geph[prn - 1];

		if (!g->sat || fabs(timediff(g->toe, t)) > 3 * 3600)
			return false;
		geph2pos(timeadd(t, -0.075), g, rs, dts, &var);
		geph2pos(timeadd(t, -0.074), g, later, dts + 1, &var);
	} else {
		const eph_t *g = &e->nav.nav.eph[sat - 1];

		/* the last bit of QZSS is about another signal, L1 C/B, which most of them do not send */
		if (!sys || !g->sat || (sys == SYS_QZS ? g->svh & ~1 : g->svh) || fabs(timediff(g->toe, t)) > (e->nav.sigma[sat - 1] >= 1000 ? 60 : 10) * 86400)
			return false;
		eph2pos(timeadd(t, -0.075), g, rs, dts, &var);
		eph2pos(timeadd(t, -0.074), g, later, dts + 1, &var);
	}
	for (int i = 0; i < 3; i++)
		rs[3 + i] = (later[i] - rs[i]) / 0.001;
	dts[1] = (dts[1] - dts[0]) / 0.001;
	r = geodist(rs, p, los);
	ecef2pos(p, pos);
	satazel(pos, los, azel);
	/* with a position only known within hundreds of km, those just below the horizon count too */
	if (r <= 0 || azel[1] < -fmin(unc / 111e3, 20) * D2R)
		return false;
	freq = sys == SYS_GLO ? FREQ1_GLO + DFRQ1_GLO * (kg_num(&e->nav, sat) - 77) : sys == SYS_CMP ? FREQ1_CMP : FREQL1;
	rate = dot3(rs + 3, los) + OMGE / CLIGHT * (rs[4] * p[0] - rs[3] * p[1]) - CLIGHT * dts[1];
	v->num = kg_num(&e->nav, sat);
	v->az = azel[0] < 0 ? azel[0] * R2D + 360 : azel[0] * R2D;
	v->el = azel[1] * R2D;
	v->delay = r / CLIGHT - dts[0] + 2.4 / (sin(fmax(azel[1], 0.05)) + 0.02) / CLIGHT;
	v->freq = -rate * freq / CLIGHT + kg_offset(&e->nav, sys);
	return v->num > 0;
}

size_t kg_list(const struct kg_engine *e, uint64_t clock, uint8_t seq, uint8_t *buf, size_t cap)
{
	static const uint8_t cold[] = { 3, 5, 22, 18, 31, 24, 30, 7, 19, 29, 27, 17, 1, 6, 2, 21, 16, 28, 12, 25, 9, 15, 23, 14, 32, 8, 11, 4, 26,
					20, 13, 10, 70, 71, 72, 73, 74, 75, 76, 77, 78, 79, 80, 81, 82, 83, 211 };
	struct out o = { buf };
	struct kg_view v[60];
	bool tracked[60];
	gtime_t t = kg_time(e, clock);
	double tow = 0, clkoff = KG_IF + fmin(fmax(e->run ? e->x[X_D] / CLIGHT : e->coff, -20e-6), 20e-6) * FREQL1, unc = e->run ? 32 : e->cunc;
	bool fine = e->run || e->tunc < 0.05;   /* the time is good for a prediction within a data bit */
	double where;
	const double *p = kg_where(e, &where);
	double far = fmin(where * 1e-3, 4000);         /* about 1 Hz of Doppler per km */
	uint32_t mask[8] = { 0 };
	int n = 0, week = 0, aided;
	size_t len;

	if (cap < 0x4c + 48 * 62)
		return 0;
	memset(buf, 0, 0x4c + 48 * 62);
	if (t.time)
		tow = time2gpst(t, &week);
	for (int sat = 1; p && t.time && sat <= MAXSAT && n < 45; sat++)
		if ((satsys(sat, NULL) & (SYS_GPS | SYS_GLO | SYS_CMP | SYS_QZS)) && kg_look(e, sat, t, p, &v[n]) && kg_to_core(&e->nav, v[n].num)) {
			n++;
		}
	aided = n >= 6;
	if (!aided)
		n = 0;
	for (int i = 1; i < n; i++)             /* the best ones first */
		for (int j = i; j && v[j].el > v[j - 1].el; j--) {
			struct kg_view x = v[j];

			v[j] = v[j - 1];
			v[j - 1] = x;
		}
	for (int i = 0; i < n; i++) {
		tracked[i] = false;
		for (int k = 0; k < e->nmeas; k++)
			tracked[i] |= e->meas[k].num == v[i].num && (e->meas[k].flags & 0x21) == 0x21;
	}

	put(&o, 0x9a8, 4);
	put(&o, seq, 1);
	put(&o, !aided, 1);
	put(&o, !t.time ? 0 : aided ? e->run ? 0x7a : fine ? 0x78 : 0x70 : 0x40, 1);
	put(&o, !t.time ? 0 : e->run ? 0x11 : fine && aided ? 0x1d : 1, 1);
	if (aided) {
		for (int i = 0; i < n; i++) {
			int k = v[i].num;

			if (k <= 32) mask[0] |= 1u << (k - 1);
			else if (k <= 83) mask[1] |= 1u << (k - 70);
			else if (k <= 143) mask[6] |= 1u << (k - 139);
			else if (k <= 175) mask[7] |= 1u << (k - 144);
			else if (kg_is_qzs(k)) mask[2] |= 1u << (k - 211);
		}
	} else {
		mask[0] = 0xffffffff; mask[1] = 0x3fff; mask[2] = 0x47; mask[6] = 0x1f; mask[7] = 0xffffffff;
	}
	/* mask[2..3]: QZSS and SBAS, in the order of the core: 0xffffffff, 0x3fff, 0x47, 0, 0, 0, 0x1f, 0xffffffff */
	for (int i = 0; i < 8; i++)
		put(&o, mask[i], 4);
	o.p = buf + 0x4c;

	/* the clock */
	put(&o, clock, 4);
	put(&o, clock >> 32, 4);
	put(&o, (uint32_t)tow, 4);
	put(&o, (uint32_t)((tow - floor(tow)) * 1e9), 4);
	put(&o, t.time ? week : 0x6f0, 4);
	put(&o, 0x3b, 4);
	put(&o, e->run ? (uint32_t)((tow - floor(tow)) * 1e9) : 0, 4);
	put(&o, e->run ? 0 : fine ? 10 : t.time ? 2510 : 0x01fcfa7a, 4);
	put(&o, e->run ? 1 : 0x1ff, 4);
	put(&o, (uint32_t)(clkoff + 0.5), 4);
	put(&o, (uint32_t)unc, 4);
	put(&o, 0x01c10648 | (e->run ? 0x2cu : aided ? 0x29u : 0x31u) << 24, 4);

	/* the default search */
	entry(&o, clock, 0, 0, 3);
	put(&o, 0, 4); put(&o, 0, 4);
	put(&o, 1800000, 4);
	put(&o, 10 << 16, 4);
	put(&o, (uint32_t)(clkoff / KG_NCO), 4);
	put(&o, (uint32_t)((4500 + unc) / KG_NCO), 4);
	put(&o, 0x200, 4);
	put(&o, 0, 4); put(&o, 0, 4);

	if (!aided)
		for (size_t i = 0; i < sizeof(cold); i++) {
			entry(&o, clock, kg_to_core(&e->nav, cold[i]), cold[i] >= 70 && cold[i] <= 73 ? 0 : 2, 1);
			o.p += 36;
		}
	for (int i = 0; i < n; i++) {
		/* time of the satellite at the receiver */
		double s = tow - v[i].delay, period = kg_is_glo(v[i].num) ? 86400 : 604800, ms;
		bool exact = e->run && e->P[X_B][X_B] < 1e4;

		if (kg_is_glo(v[i].num))
			s += 10800 - timediff(t, gpst2utc(t));
		else if (kg_is_bds(v[i].num))
			s -= 14;
		s = fmod(s + period, period);
		ms = fmod(s * 1000, 20);
		entry(&o, clock, kg_to_core(&e->nav, v[i].num), exact ? 1 : 2, 3);
		put(&o, (uint32_t)floor(s * 50), 4);
		put(&o, (uint32_t)((ms - floor(ms)) * 2097152), 4);
		put(&o, exact ? 0 : fine ? 10 : 2510, 4);
		put(&o, (uint32_t)ms, 2);
		put(&o, exact ? 0 : 10, 2);
		put(&o, (uint32_t)(fmax(clkoff - v[i].freq, 0) / KG_NCO), 4);
		put(&o, (uint32_t)((exact ? 55 : (fine ? 170 : 1100) + unc + far) / KG_NCO), 4);
		put(&o, exact ? tracked[i] ? 0x10001 : 1 : fine ? 0x200 : 0x10200, 4);
		put(&o, (uint32_t)(v[i].az / 2), 1);
		put(&o, (uint32_t)fmax(v[i].el, 0), 1);
		put(&o, v[i].el > 15 ? 4 : 3, 2);
		put(&o, 0, 4);
	}
	len = o.p - buf;
	while (len && !buf[len - 1])            /* zeros at the end are not sent */
		len--;
	return len;
}
