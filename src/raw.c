/* SPDX-License-Identifier: MIT */
#include "raw.h"
#include <math.h>
#include <string.h>

int kg_raw(const struct kg_engine *e, struct kg_raw_clock *c, struct kg_raw *out, int max)
{
	gtime_t t = kg_time(e, e->clock), zero = gpst2time(0, 0);
	double ns = (double)(e->clock % 16369000) / KG_TICK * 1e9;
	int n = 0;

	memset(c, 0, sizeof(*c));
	c->ns = (int64_t)(e->clock / 16369000) * 1000000000 + (int64_t)ns;
	if (e->run && e->verified && t.time) {
		/* whole seconds and the rest apart: a double is too coarse for 1.5e18 ns */
		double rest = ns - floor(ns) - t.sec * 1e9;

		c->full = true;
		c->full_bias = c->ns - (int64_t)(t.time - zero.time) * 1000000000 + (int64_t)floor(rest);
		c->bias = rest - floor(rest);
		c->bias_unc = sqrt(e->P[X_B][X_B]) / CLIGHT * 1e9;
		c->drift = e->x[X_D] / CLIGHT * 1e9;
		c->drift_unc = sqrt(e->P[X_D][X_D]) / CLIGHT * 1e9;
		c->leap = (int)floor(timediff(t, gpst2utc(t)) + 0.5);
	}
	for (int i = 0; i < e->nmeas && n < max; i++) {
		const struct kg_meas *m = &e->meas[i];
		bool glo = kg_is_glo(m->num), bds = kg_is_bds(m->num);
		double freq = glo ? FREQ1_GLO + DFRQ1_GLO * (m->num - 77) : bds ? FREQ1_CMP : FREQL1;
		struct kg_raw *r = &out[n];
		int c_no = m->num - 138, shift = 0;

		if ((m->flags & 0x21) != 0x21 || m->ttx < 1)    /* tracked, and its time is known */
			continue;
		for (int k = 0; e->run && k < KG_SLOTS; k++)
			if (m->sat && e->slot[k].sat == m->sat)
				shift = e->slot[k].shift;
		memset(r, 0, sizeof(*r));
		r->num = m->num;
		r->offset = m->trx * 1e9;
		r->sent = (llround(m->ttx * 1000) - shift) * 1000000;
		r->sent_unc = (m->sg > 0 ? m->sg : 300 * pow(10, -m->cn0 / 20)) / CLIGHT * 1e9;
		r->cn0 = m->cn0;
		r->freq = freq;
		r->rate = -(m->freq - kg_offset(&e->nav, bds ? SYS_CMP : glo ? SYS_GLO : SYS_GPS)) * CLIGHT / freq;     /* as in engine.c */
		r->rate_unc = m->rs > 0 ? m->rs : 1;
		if (!isnan(m->turns)) {
			r->phase = true;
			r->range = m->turns * CLIGHT / freq;
			/* a sum of 20 ms has this noise, and the loop of 3 Hz lets a third through */
			r->range_unc = (0.005 + 0.35 / sqrt(2 * 0.02 * pow(10, m->cn0 / 10)) / (2 * M_PI)) * CLIGHT / freq;
		}
		r->state = RAW_CODE | RAW_BIT;
		if (glo)
			r->state |= RAW_SYMBOL | RAW_STRING | RAW_TOD_KNOWN | (m->flags & 8 ? RAW_TOD : 0);
		else if (bds && (c_no <= 5 || c_no >= 59))      /* these do not move, and send ten times as fast */
			r->state = RAW_CODE | RAW_D2_BIT | RAW_D2_SUBFRAME | RAW_TOW_KNOWN | (m->flags & 8 ? RAW_TOW : 0);
		else if (kg_is_sbs(m->num))                     /* a message of one second */
			r->state = RAW_CODE | RAW_BIT | RAW_SBAS_SYNC | RAW_TOW_KNOWN | RAW_TOW;
		else if (kg_is_irn(m->num))                     /* its place in the 18 s of the second code; the rest from the clock, or from the frame */
			r->state = RAW_CODE | RAW_BIT | RAW_SECOND_CODE | RAW_SUBFRAME | RAW_TOW_KNOWN | (m->sat && e->nav.nav.eph[m->sat - 1].sat ? RAW_TOW : 0);
		else if (kg_is_gal(m->num))                     /* pilot E1-C: 100 ms by its second code, the rest from the position */
			r->state = RAW_GAL_CODE | RAW_GAL_SECOND_CODE | RAW_TOW_KNOWN;
		else
			r->state |= RAW_SUBFRAME | RAW_TOW_KNOWN | (m->flags & 8 ? RAW_TOW : 0) | (bds ? RAW_SECOND_CODE : 0);
		n++;
	}
	return n;
}
