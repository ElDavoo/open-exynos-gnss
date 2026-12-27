/* SPDX-License-Identifier: MIT */
/*
 * Collects the words of the navigation messages and gives complete data sets to RTKLIB.
 *
 * Indoors, whole subframes are rare. The orbit data repeats every 30 seconds, so words are collected one by one. A word of
 * noise passes the parity check in 1 of 64 cases, so a single word only counts when it has come twice.
 */
#include "kgnss.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static uint32_t get32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

void kg_nav_init(struct kg_nav *n)
{
	memset(n, 0, sizeof(*n));
	n->nav.eph = calloc(MAXSAT, sizeof(eph_t));
	n->nav.geph = calloc(NSATGLO, sizeof(geph_t));
	n->base = calloc(MAXSAT, sizeof(eph_t));
	n->gbase = calloc(NSATGLO, sizeof(geph_t));
	n->nav.n = n->nav.nmax = MAXSAT;
	n->nav.ng = n->nav.ngmax = NSATGLO;
	n->nav.seph = calloc(2 * NSATSBS, sizeof(seph_t));     /* the newest, and the one before */
	n->nav.ns = n->nav.nsmax = 2 * NSATSBS;
}
void kg_nav_free(struct kg_nav *n)
{
	free(n->nav.eph);
	free(n->nav.geph);
	free(n->nav.seph);
	free(n->base);
	free(n->gbase);
	memset(n, 0, sizeof(*n));
}

int kg_sat(const struct kg_nav *n, int num)
{
	if (num >= 1 && num <= 32)
		return satno(SYS_GPS, num);
	if (num >= 70 && num <= 83)
		return n->glo_slot[num - 70] ? satno(SYS_GLO, n->glo_slot[num - 70]) : 0;
	if (kg_is_gal(num))
		return satno(SYS_GAL, num - 83);
	if (kg_is_bds(num))
		return satno(SYS_CMP, num - 138);
	if (kg_is_qzs(num))
		return satno(SYS_QZS, num - 18);
	if (kg_is_irn(num))
		return satno(SYS_IRN, num - 32);
	if (kg_is_sbs(num))                             /* L1S: a second signal of a satellite of QZSS, not used for the position */
		return kg_sbs_prn(num) > 158 ? 0 : satno(SYS_SBS, kg_sbs_prn(num));
	return 0;
}
int kg_num(const struct kg_nav *n, int sat)
{
	int prn, sys = satsys(sat, &prn);

	if (sys == SYS_GPS)
		return prn;
	if (sys == SYS_GAL)
		return prn + 83;
	if (sys == SYS_CMP)
		return prn + 138;
	if (sys == SYS_QZS)
		return prn + 18;
	if (sys == SYS_IRN)
		return prn + 32;
	if (sys == SYS_SBS)
		return kg_sbs_num(prn);
	if (sys == SYS_GLO && n->nav.geph[prn - 1].sat)
		return n->nav.geph[prn - 1].frq + 77;
	return 0;
}
void kg_glo_slots(struct kg_nav *n, gtime_t t, const double *pos)
{
	for (int i = 0; i < NSATGLO; i++) {
		const geph_t *g = &n->nav.geph[i];
		double rs[3], dts, var, los[3], azel[2], llh[3];

		/* two satellites share each channel, on opposite sides of the Earth: old orbits tell them apart, too */
		if (!g->sat || g->frq < -7 || g->frq > 6 || fabs(timediff(g->toe, t)) > 4 * 3600)
			continue;
		geph2pos(t, g, rs, &dts, &var);
		if (geodist(rs, pos, los) <= 0)
			continue;
		ecef2pos(pos, llh);
		if (satazel(llh, los, azel) > 0)
			n->glo_slot[g->frq + 7] = i + 1;
		else if (n->glo_slot[g->frq + 7] == i + 1)
			n->glo_slot[g->frq + 7] = 0;
	}
}
bool kg_orbit(const struct kg_nav *n, int sat, gtime_t t)
{
	int prn, sys = satsys(sat, &prn);

	if (!sys || n->sigma[sat - 1] >= 1000)          /* only an almanac */
		return false;
	if (sys == SYS_SBS)
		return n->nav.seph[prn - MINPRNSBS].sat && fabs(timediff(n->nav.seph[prn - MINPRNSBS].t0, t)) < MAXDTOE_SBS;
	if (sys == SYS_GLO)
		return n->nav.geph[prn - 1].sat && fabs(timediff(n->nav.geph[prn - 1].toe, t)) < MAXDTOE_GLO;
	return n->nav.eph[sat - 1].sat && fabs(timediff(n->nav.eph[sat - 1].toe, t)) < (sys == SYS_CMP ? MAXDTOE_CMP : sys == SYS_GAL ? MAXDTOE_GAL : MAXDTOE);
}

static bool collect(struct kg_words *s, const uint32_t *w, unsigned ok)
{
	if (ok == 0x3ff) {
		memcpy(s->w, w, sizeof(s->w));
		s->have = s->sure = ok;
		return true;
	}
	for (int i = 0; i < 10; i++) {
		unsigned b = 1u << i;

		if (!(ok & b))
			continue;
		if (s->have & b && s->w[i] == w[i]) {
			s->sure |= b;
		} else if (!(s->sure & b)) {
			s->w[i] = w[i];
			s->have |= b;
		} else {                        /* perhaps noise, perhaps a new data set: needs its proof again */
			s->sure &= ~b;
			s->w[i] = w[i];
		}
	}
	return (s->sure & 0x3fc) == 0x3fc;      /* the first two words change with every message: see the callers */
}

/* ---- GPS ---- */
static bool gps_word(uint32_t w, uint32_t *data)
{
	static const uint32_t mask[6] = { 0xec7cd2, 0x763e69, 0xbb1f34, 0x5d8f9a, 0xaec7cd, 0x2dea27 };
	unsigned d29 = w >> 31, d30 = w >> 30 & 1, par = 0;
	uint32_t d = w >> 6 & 0xffffff;

	if (d30)
		d ^= 0xffffff;
	for (int i = 0; i < 6; i++)
		par = par << 1 | ((i == 0 || i == 2 || i == 5 ? d29 : d30) ^ (__builtin_popcount(d & mask[i]) & 1));
	*data = d;
	return par == (w & 63);
}
/* QZSS sends the same, except for the pages of the 4th and 5th subframe */
static int gps_message(struct kg_nav *n, int sys, int prn, int sub, const uint32_t *w, unsigned valid, gtime_t now)
{
	struct kg_words *s = sys == SYS_QZS ? n->qzs[prn - MINPRNQZS] : n->gps[prn - 1];
	uint8_t buf[150] = { 0 };
	double ion[8], utc[8];
	uint32_t d[10] = { 0 };
	unsigned ok = 0;
	eph_t eph = { 0 };
	int sat = satno(sys, prn);

	if (!sat || sub < 1 || sub > (sys == SYS_QZS ? 3 : 5))
		return 0;
	for (int i = 0; i < 10; i++)
		if (valid >> i & 1 && w[i] != 0x01010101 && gps_word(w[i], &d[i]))
			ok |= 1u << i;
	if ((ok & 1 && d[0] >> 16 != 0x8b) || (ok & 2 && (int)(d[1] >> 2 & 7) != sub))
		ok = 0;
	if (ok == 0x3ff) n->good++; else n->bad++;
	if (sub == 5 || (sub == 4 && ok != 0x3ff) || !collect(&s[sub - 1], d, ok))
		return 0;
	for (int f = 0; f < 4; f++)
		for (int i = 0; i < 10; i++)
			setbitu(buf, 240 * f + 24 * i, 24, s[f].w[i]);
	if (sub == 4) {                         /* page 18: ionosphere and leap seconds */
		if (decode_frame(buf, SYS_GPS, NULL, NULL, ion, utc)) {
			memcpy(n->nav.ion_gps, ion, sizeof(ion));
			memcpy(n->nav.utc_gps, utc, sizeof(utc));
		}
		return 0;
	}
	for (int f = 0; f < 3; f++) {
		if ((s[f].sure & 0x3fc) != 0x3fc)
			return 0;
		setbitu(buf, 240 * f + 24 + 19, 3, f + 1);      /* its word may be missing */
	}
	{                                       /* RTKLIB takes the week from the time of the first message */
		int week;
		double tow = time2gpst(now, &week);

		if (!(s[0].sure & 2))
			setbitu(buf, 24, 17, (uint32_t)(tow / 6));
	}
	if (!decode_frame(buf, sys, &eph, NULL, NULL, NULL) || fabs(timediff(eph.toe, now)) > 4 * 3600 || eph.e > 0.1 ||
	    fabs(sqrt(eph.A) - (sys == SYS_QZS ? 6493.4 : 5153.6)) > 60 || (n->nav.eph[sat - 1].sat && n->nav.eph[sat - 1].iode == eph.iode &&
	    timediff(n->nav.eph[sat - 1].toe, eph.toe) == 0))
		return 0;
	eph.sat = sat;
	n->nav.eph[sat - 1] = eph;
	kg_orbit_new(n, sat);
	return sat;
}

/* ---- BeiDou, D1 message ---- */
static bool bch(uint32_t *c)                    /* BCH(15,11), x^4 + x + 1 */
{
	unsigned s = 0;

	for (int i = 14; i >= 0; i--) {
		s = s << 1 | (*c >> i & 1);
		if (s & 16)
			s ^= 0x13;
	}
	return !s;
}
static bool bds_word(int i, uint32_t w, uint32_t *data) /* data as RTKLIB wants it: 30 bits, information first */
{
	uint32_t a = 0, b = 0;

	if (i == 0) {
		b = w & 0x7fff;
		*data = w;
		return bch(&b) && w >> 19 == 0x712;
	}
	for (int k = 14; k >= 0; k--) {         /* two code words, bit by bit */
		a = a << 1 | (w >> (2 * k + 1) & 1);
		b = b << 1 | (w >> (2 * k) & 1);
	}
	*data = a >> 4 << 19 | b >> 4 << 8;
	return bch(&a) && bch(&b);
}
/*
 * Two forms: the open firmware gives the bits as the satellite sent them, in each word two code words of 15 bits in turns. The vendor's gives the 22 bits of
 * information first, then the 8 check bits, and often everything inverted. What has more good words is right. Afterwards w is as it was sent
 */
static void bds_as_sent(uint32_t *w)
{
	uint32_t t[10], x;
	int sent = 0, sorted = 0;

	if ((~w[0] & 0x3fffffff) >> 19 == 0x712)
		for (int i = 0; i < 10; i++)
			w[i] = w[i] == 0x01010101 ? w[i] : ~w[i] & 0x3fffffff;
	for (int i = 1; i < 10; i++) {
		uint32_t a = (w[i] >> 19 & 0x7ff) << 4 | (w[i] >> 4 & 15), b = (w[i] >> 8 & 0x7ff) << 4 | (w[i] & 15);

		t[i] = 0;
		for (int k = 14; k >= 0; k--)
			t[i] = t[i] << 2 | (a >> k & 1) << 1 | (b >> k & 1);
		sent += bds_word(i, w[i] & 0x3fffffff, &x);
		sorted += bds_word(i, t[i], &x);
	}
	for (int i = 1; i < 10 && sorted > sent; i++)
		w[i] = w[i] == 0x01010101 ? w[i] : t[i];
}
static int bds_message(struct kg_nav *n, int prn, int sub, const uint32_t *w, unsigned valid, gtime_t now)
{
	struct kg_words *s;
	uint8_t buf[38 * 5] = { 0 };
	uint32_t d[10] = { 0 };
	unsigned ok = 0;
	eph_t eph = { 0 };
	int sat = satno(SYS_CMP, prn);

	if (!sat || prn < 6 || prn > MAXPRNCMP || sub < 1 || sub > 3)   /* the geostationary ones send D2 */
		return 0;
	s = n->bds[prn - 1];
	for (int i = 0; i < 10; i++)
		if (valid >> i & 1 && w[i] != 0x01010101 && bds_word(i, w[i] & 0x3fffffff, &d[i]))
			ok |= 1u << i;
	if (ok & 1 && (int)(d[0] >> 12 & 7) != sub)
		ok = 0;
	if (ok == 0x3ff) n->good++; else n->bad++;
	d[1] &= 0x3ffff;                        /* without the time, which RTKLIB gets from us below */
	collect(&s[sub - 1], d, ok);
	for (int f = 0; f < 3; f++) {
		int sow = (int)floor(time2bdt(gpst2bdt(now), NULL) / 30) * 30 + 6 * f;

		if ((s[f].sure & 0x3fe) != 0x3fe)
			return 0;
		for (int i = 1; i < 10; i++)
			setbitu(buf, 304 * f + 30 * i, 30, s[f].w[i]);
		setbitu(buf, 304 * f + 15, 3, f + 1);
		setbitu(buf, 304 * f + 18, 8, sow >> 12);
		setbitu(buf, 304 * f + 30, 12, sow & 0xfff);
	}
	if (!decode_bds_d1(buf, &eph, NULL, NULL) || fabs(timediff(eph.toe, now)) > 4 * 3600 || eph.e > 0.1 || eph.A < 2.5e7 || eph.A > 4.4e7 ||
	    (n->nav.eph[sat - 1].sat && timediff(n->nav.eph[sat - 1].toe, eph.toe) == 0))
		return 0;
	eph.sat = sat;
	n->nav.eph[sat - 1] = eph;
	kg_orbit_new(n, sat);
	return sat;
}

/* ---- GLONASS ---- */
static void glo_bits(uint8_t *buf, const uint32_t *w)
{
	for (int i = 0; i < 4; i++)
		setbitu(buf, 25 * i, i < 3 ? 25 : 10, i < 3 ? w[i] : w[i] >> 15);
}
static int glo_message(struct kg_nav *n, int num, int str, const uint32_t *w, unsigned valid, double t, gtime_t now)
{
	uint8_t one[12] = { 0 }, buf[40] = { 0 };
	int k = num - 70, prn;
	geph_t g = { 0 };

	if (str < 1 || str > 4 || (valid & 15) != 15)
		return 0;
	glo_bits(one, w);
	if (!test_glostr(one) || (int)getbitu(one, 1, 4) != str) {
		n->bad++;
		return 0;
	}
	n->good++;
	memcpy(n->glo[k][str - 1], w, 16);
	n->glo_t[k][str - 1] = t - 2 * str;
	for (int s = 0; s < 4; s++) {
		if (!n->glo_t[k][s] || fabs(n->glo_t[k][s] - n->glo_t[k][str - 1]) > 0.5)
			return 0;                       /* all four strings of the same half minute */
		memset(one, 0, sizeof(one));
		glo_bits(one, n->glo[k][s]);
		memcpy(buf + 10 * s, one, 10);
	}
	g.tof = now;
	if (!decode_glostr(buf, &g, NULL) || satsys(g.sat, &prn) != SYS_GLO || fabs(norm(g.pos, 3) - 2.551e7) > 3e5)
		return 0;
	g.frq = num - 77;
	n->glo_slot[k] = prn;
	if (n->nav.geph[prn - 1].sat && timediff(n->nav.geph[prn - 1].toe, g.toe) == 0)
		return 0;
	n->nav.geph[prn - 1] = g;
	kg_orbit_new(n, g.sat);
	return g.sat;
}

/*
 * GPS sends its week modulo 1024, BeiDou the full number (13 bits, good until 2163). Returns the GPS week that a message tells, or -1. 'after' is a
 * week that is certainly past, for example that of the build: it chooses the era for the next 19.6 years
 */
int kg_week(const uint8_t *d, size_t len, int after)
{
	uint8_t b[64] = { 0 };
	uint32_t w, x;

	if (len < 28)
		return -1;
	memcpy(b, d, len < sizeof(b) ? len : sizeof(b));
	if (((b[4] >= 1 && b[4] <= 32) || kg_is_qzs(b[4])) && b[5] == 1) {      /* subframe 1: the first 10 bits of the third word */
		w = get32(b + 24);
		if (!(b[6] & 4) || w == 0x01010101 || !gps_word(w, &x))
			return -1;
		x >>= 14;
		return after + (int)((x + 1024 - (uint32_t)after % 1024) % 1024);
	}
	if (b[4] >= 144 && b[4] < 193 && b[5] == 1) {   /* D1, subframe 1: bits 61 to 73 are the week, the third word begins with them after the clock's age */
		uint32_t a[10], c;
		int week;

		/* word 2: SOW (12 bits), SatH1, AODC (5), URAI (4); word 3: week (13) */
		for (int i = 0; i < 10; i++)
			a[i] = get32(b + 16 + 4 * i);
		bds_as_sent(a);
		if ((b[6] & 6) != 6 || !bds_word(2, a[2] & 0x3fffffff, &x) || !bds_word(1, a[1] & 0x3fffffff, &c))
			return -1;
		week = (int)(x >> 17 & 0x1fff) + 1356;
		return week >= after && week < after + 1024 ? week : -1;
	}
	return -1;
}
bool kg_page(const struct kg_nav *n, const uint8_t *d, size_t len, struct kg_page *p)
{
	uint8_t b[64] = { 0 };
	uint32_t w[10], x[10];
	unsigned valid;

	if (len < 16)
		return false;
	memcpy(b, d, len < sizeof(b) ? len : sizeof(b));
	memset(p, 0, sizeof(*p));
	p->num = kg_from_core(n, b[4]);
	p->sub = b[5];
	p->frame = -1;
	valid = b[6] | b[7] << 8;
	for (int i = 0; i < 10; i++)
		w[i] = get32(b + 16 + 4 * i);
	if (kg_is_glo(p->num)) {
		uint8_t one[12] = { 0 };

		p->len = 11;
		glo_bits(one, w);
		memcpy(p->data, one, 11);
		return (valid & 15) == 15 && test_glostr(one) && (int)getbitu(one, 1, 4) == p->sub;
	}
	p->len = 40;
	if (kg_is_bds(p->num))
		bds_as_sent(w);
	if ((valid & 0x3ff) != 0x3ff || p->sub < 1 || p->sub > 5)
		return false;
	for (int i = 0; i < 10; i++) {
		if (!(kg_is_bds(p->num) ? bds_word(i, w[i] & 0x3fffffff, &x[i]) : gps_word(w[i], &x[i])))
			return false;
		setbitu(p->data, 32 * i + 2, 30, w[i] & 0x3fffffff);
	}
	if (p->sub > 3 && kg_is_bds(p->num))
		p->frame = x[1] >> 10 & 0x7f;           /* the page has its number in it */
	else if (p->sub > 3 && p->num <= 32)            /* follows from the time: 25 pages, the first one at the start of the week. x[1] has the time of the next subframe */
		p->frame = (int)(((x[1] >> 7) + 100799) % 100800 / 5 % 25) + 1;
	return true;
}
int kg_nav_message(struct kg_nav *n, const uint8_t *d, size_t len, gtime_t now)
{
	uint8_t b[64] = { 0 };
	uint32_t w[10];
	int num;

	if (len < 16)
		return 0;
	memcpy(b, d, len < sizeof(b) ? len : sizeof(b));        /* zeros at the end are not sent */
	for (int i = 0; i < 10; i++)
		w[i] = get32(b + 16 + 4 * i);
	num = kg_from_core(n, b[4]);
	if (num >= 1 && num <= 32)
		return gps_message(n, SYS_GPS, num, b[5], w, b[6] | b[7] << 8, now);
	if (num >= 70 && num <= 83)
		return glo_message(n, num, b[5], w, b[6] | b[7] << 8, get32(b + 12) * 0.01, now);
	if (kg_is_qzs(num))
		return gps_message(n, SYS_QZS, num - 18, b[5], w, b[6] | b[7] << 8, now);
	if (kg_is_bds(num)) {
		bds_as_sent(w);
		return bds_message(n, num - 138, b[5], w, b[6] | b[7] << 8, now);
	}
	return 0;
}
