/* SPDX-License-Identifier: MIT */
/*
 * Measurements -> position. The first position comes from RTKLIB's single point solution, which needs no knowledge at all.
 * After that a Kalman filter (position, velocity, clock) runs on, so that a few weak satellites are enough.
 */
#include "kgnss.h"
#include <math.h>
#include <string.h>

#define SQ(x) ((x) * (x))
#define HUBER 1.5

static uint16_t get16(const uint8_t *p) { return p[0] | p[1] << 8; }
static uint32_t get32(const uint8_t *p) { return get16(p) | (uint32_t)get16(p + 2) << 16; }

void kg_engine_init(struct kg_engine *e)
{
	memset(e, 0, sizeof(*e));
	e->gain = -1;
	kg_nav_init(&e->nav);
	e->tunc = 1e9;
	e->cunc = 2.5e-6 * FREQL1;
}
void kg_engine_free(struct kg_engine *e)
{
	kg_nav_free(&e->nav);
}

const double *kg_where(const struct kg_engine *e, double *unc)
{
	bool guess = e->guess_unc > 0 && (!e->hinted || e->guess_unc < e->hint_unc);

	*unc = e->run ? 0 : guess ? e->guess_unc : e->hinted ? e->hint_unc : 0;
	return e->run ? e->x : guess ? e->guess : e->hinted ? e->hint : NULL;
}

/* The core's clock counts from its start: more than a month later or earlier is nonsense */
#define LONGEST (30 * 86400.0)
gtime_t kg_time(const struct kg_engine *e, uint64_t clock)
{
	gtime_t none = { 0 };
	double dt = (double)(int64_t)(clock - e->t0) / KG_TICK;

	if (!e->g0.time || !(fabs(dt) < LONGEST))
		return none;
	return timeadd(e->g0, e->run ? dt - (e->x[X_B] + e->x[X_D] * (dt - (double)(int64_t)(e->clock - e->t0) / KG_TICK)) / CLIGHT : dt);
}
void kg_set_time(struct kg_engine *e, uint64_t clock, gtime_t t)
{
	if (e->run)
		return;
	e->t0 = clock;
	e->g0 = t;
	e->tunc = 2.5;
}
void kg_set_position(struct kg_engine *e, double lat, double lon, double alt, double unc)
{
	double p[3] = { lat * D2R, lon * D2R, alt };

	pos2ecef(p, e->hint);
	e->hint_unc = unc;
	e->hinted = true;
	e->guess_unc = 0;
}

/* the GPS time at which a satellite sent, from its own time and a rough GPS time */
static gtime_t sent(int num, double t, gtime_t near)
{
	double period = 604800, d;
	gtime_t base;

	if (kg_is_glo(num)) {                   /* Moscow day */
		period = 86400;
		base = utc2gpst(timeadd((gtime_t){ 0 }, -10800));
	} else {
		base = kg_is_bds(num) ? bdt2gpst(bdt2time(0, 0)) : gpst2time(0, 0);
	}
	/* leap seconds: those of now, not of 1970 */
	if (kg_is_glo(num))
		base = timeadd((gtime_t){ 0 }, -10800 + timediff(near, gpst2utc(near)));
	/* whole seconds first: a difference of 1.5e9 s as one double is only good to 0.24 us, 71 m */
	d = fmod(difftime(near.time, base.time), period) + (near.sec - base.sec) - t;
	d -= period * floor(d / period + 0.5);
	return timeadd(near, -d);
}

static void read_measurements(struct kg_engine *e, const uint8_t *b, int n)
{
	e->nmeas = 0;
	for (int i = 0; i < n && i < KG_MAXMEAS; i++) {
		const uint8_t *r = b + 116 * i;
		struct kg_meas *m = &e->meas[e->nmeas++];

		memset(m, 0, sizeof(*m));
		m->num = kg_from_core(&e->nav, r[0]);
		m->sat = kg_sat(&e->nav, m->num);
		m->flags = get16(r + 2);
		m->trx = ((int32_t)(get32(r + 4) - (uint32_t)e->clock) + (r[8] & 127) / 128.0) / KG_TICK;
		m->freq = KG_IF - (int32_t)get32(r + 0x18) * KG_NCO;
		m->ttx = get32(r + 0x20) * 0.02 + r[0x1e] * 0.001;
		m->cycles = (int32_t)get32(r + 0x28) / 1024.0;
		m->turns = e->nav.ours && r[0x33] == 0xa5 ? (int32_t)get32(r + 0x2c) + get16(r + 0x30) / 65536.0 : NAN;        /* only the open firmware */
		m->slips = r[0x32];
		m->cn0 = get16(r + 0x42) * 0.1;
		m->el = -99;
	}
}

/* measurements as RTKLIB knows them, all moved to the time of the epoch */
static int observations(struct kg_engine *e, gtime_t t, obsd_t *obs, struct kg_meas **who)
{
	int n = 0;

	for (int i = 0; i < e->nmeas; i++) {
		struct kg_meas *m = &e->meas[i];
		int sys = satsys(m->sat, NULL);
		double freq = sys == SYS_GLO ? FREQ1_GLO + DFRQ1_GLO * (m->num - 77) : sys == SYS_CMP ? FREQ1_CMP : FREQL1;
		obsd_t *o = &obs[n];

		/* 0x01: tracked, 0x20: the time is known, not only its position within the millisecond */
		if (!m->sat || (m->flags & 0x21) != 0x21 || m->ttx < 1 || !kg_orbit(&e->nav, m->sat, t))
			continue;
		memset(o, 0, sizeof(*o));
		o->time = t;
		o->sat = m->sat;
		o->rcv = 1;
		o->code[0] = sys == SYS_CMP ? CODE_L2I : CODE_L1C;
		o->D[0] = m->freq - kg_offset(&e->nav, sys);
		o->P[0] = CLIGHT * (timediff(t, sent(m->num, m->ttx, t)) + m->trx * (1 + o->D[0] / freq));
		o->SNR[0] = m->cn0;
		for (int k = 0; e->run && k < KG_SLOTS; k++)
			if (e->slot[k].sat == m->sat)
				o->P[0] += CLIGHT * 1e-3 * e->slot[k].shift;
		if (o->P[0] < 1e6 || o->P[0] > 1e8)     /* the clock is not that wrong */
			if (e->run)
				continue;
		who[n++] = m;
	}
	return n;
}

/* Errors of a pseudorange, 1 sigma in m: noise, and what stays the same for a minute or so: reflections, more of them for weak
 * signals, which often arrive only as a reflection */
static double noise(double cn0) { return 1.5 + 2.5 * pow(10, fmax(0, 30 - cn0) / 20); }
static double echo(double cn0, double el, int sys)      /* SBAS: often sent with less than the bandwidth of GPS, and its orbit is only good to some m */
{
	/* Much steeper than noise: behind walls a weak signal often is only the reflection, 15 to 75 m too long at 12 to 18 dB-Hz */
	double s = 3 + 3 * pow(10, fmax(0, 32 - cn0) / 12) + 1 / sin(fmax(el, 5 * D2R));

	return sys == SYS_GLO ? 1.3 * s : sys == SYS_CMP ? 1.2 * s : sys == SYS_GAL ? 1.2 * s + 3 : sys == SYS_SBS ? 1.5 * s + 5 : sys == SYS_IRN ? 1.2 * s + 2 : s;	/* Galileo: its time is some ns beside that of GPS */
}
#define ECHO_TIME 20.0
#define WEAK 20                         /* dB-Hz */

/* The receiver's own delays of the other systems against GPS, from 17 recordings with an SM-T585, with both firmwares the same within 5 m */
#define GLO_BIAS 47.0
#define BDS_BIAS -16.0
#define BIAS_SIGMA 5.0

/* range rate that is left if the receiver stands still; the clock error is still in it */
static double range_rate(const obsd_t *o, const double *rs, const double *dts, const double *los, const double *x, const nav_t *nav)
{
	return -o->D[0] * CLIGHT / sat2freq(o->sat, o->code[0], nav) - dot3(rs + 3, los) - OMGE / CLIGHT * (rs[4] * x[0] - rs[3] * x[1]) + CLIGHT * dts[1];
}
/* The core sometimes locks on a BeiDou signal one step of the data rate (50 Hz) beside it. Then the range is wrong too */
static bool beside(double d)
{
	double w = 50 * CLIGHT / FREQ1_CMP, k = floor(d / w + 0.5);

	return k != 0 && fabs(d - k * w) < 3;
}

/*
 * The first position: least squares from the middle of the Earth. RTKLIB's solution needs a satellite more for each system; here
 * the offsets between the systems are roughly known, and so may be the position.
 */
static bool first_solution(struct kg_engine *e, const obsd_t *obs, int n, unsigned skip, double *x, double *cov, double *worst, int *who)
{
	double rs[6 * KG_MAXMEAS], dts[2 * KG_MAXMEAS], var[KG_MAXMEAS], res[KG_MAXMEAS];
	int svh[KG_MAXMEAS];

	satposs(obs[0].time, obs, n, &e->nav.nav, EPHOPT_BRDC, rs, dts, var, svh);
	memset(x, 0, 7 * sizeof(*x));
	if (e->hinted)
		memcpy(x, e->hint, 3 * sizeof(*x));
	x[4] = GLO_BIAS;
	x[5] = BDS_BIAS;
	for (int it = 0; it < 15; it++) {
		double N[49] = { 0 }, y[7] = { 0 }, dx[7], pos[3], h[7];
		bool near = norm(x, 3) > 6.3e6 && norm(x, 3) < 6.4e6;
		int used = 0;

#define ADD(v, sg) do { for (int a_ = 0; a_ < 7; a_++) { for (int b_ = 0; b_ < 7; b_++) N[a_ + 7 * b_] += h[a_] * h[b_] / SQ(sg); y[a_] += h[a_] * (v) / SQ(sg); } } while (0)
		ecef2pos(x, pos);
		for (int i = 0; i < n; i++) {
			int sys = satsys(obs[i].sat, NULL);
			double los[3], azel[2] = { 0, 45 * D2R }, r, ion = 0, tro = 0, vi, freq, v, sg;

			res[i] = 0;
			if (skip >> i & 1 || sys == SYS_SBS || sys == SYS_IRN || satexclude(obs[i].sat, var[i], svh[i], NULL) || norm(rs + 6 * i, 3) < 1e6 || (r = geodist(rs + 6 * i, x, los)) <= 0)
				continue;
			freq = sat2freq(obs[i].sat, obs[i].code[0], &e->nav.nav);
			if (near) {
				satazel(pos, los, azel);
				if (azel[1] < 0 && it > 8)
					return false;
				ionocorr(obs[i].time, &e->nav.nav, obs[i].sat, pos, azel, IONOOPT_BRDC, &ion, &vi);
				tropcorr(obs[i].time, &e->nav.nav, pos, azel, TROPOPT_SAAS, &tro, &vi);
			}
			v = obs[i].P[0] - (sys == SYS_GLO ? 0 : CLIGHT * e->nav.nav.eph[obs[i].sat - 1].tgd[sys == SYS_GAL]) -
			    (r + x[3] - CLIGHT * dts[2 * i] + ion * SQ(FREQL1 / freq) + tro) - (sys == SYS_GLO ? x[4] : sys == SYS_CMP ? x[5] : 0);
			sg = sqrt(SQ(noise(obs[i].SNR[0])) + SQ(echo(obs[i].SNR[0], azel[1], sys)) + SQ(e->nav.sigma[obs[i].sat - 1]));
			for (int k = 0; k < 3; k++)
				h[k] = -los[k];
			h[3] = 1; h[4] = sys == SYS_GLO; h[5] = sys == SYS_CMP;
			h[6] = dot3(rs + 6 * i + 3, los) + OMGE / CLIGHT * (rs[4 + 6 * i] * x[0] - rs[3 + 6 * i] * x[1]);
			v -= h[6] * x[6];
			ADD(v, sg);
			res[i] = v / sg;
			used++;
		}
		if (used < (e->hinted ? 2 : 4))
			return false;
		memset(h, 0, sizeof(h)); h[4] = 1; ADD(GLO_BIAS - x[4], BIAS_SIGMA);
		memset(h, 0, sizeof(h)); h[5] = 1; ADD(BDS_BIAS - x[5], BIAS_SIGMA);
		memset(h, 0, sizeof(h)); h[6] = 1; ADD(-x[6], e->verified ? 1e-5 : 1.0);
		if (near) {                     /* nobody is far below the sea or above the mountains */
			memset(h, 0, sizeof(h));
			for (int k = 0; k < 3; k++)
				h[k] = x[k] / norm(x, 3);
			ADD(200 - pos[2], 500);
		}
		for (int k = 0; e->hinted && k < 3; k++) {
			memset(h, 0, sizeof(h)); h[k] = 1; ADD(e->hint[k] - x[k], fmax(e->hint_unc, 100));
		}
		if (matinv(N, 7))
			return false;
		matmul("NN", 7, 1, 7, N, y, dx);
		for (int k = 0; k < 7; k++)
			x[k] += dx[k];
		if (norm(dx, 3) < 0.1 && near) {
			memcpy(cov, N, sizeof(N));
			*worst = 0;
			for (int i = 0; i < n; i++)
				if (fabs(res[i]) > *worst) {
					*worst = fabs(res[i]);
					*who = i;
				}
			return true;
		}
	}
	return false;
}

static bool start(struct kg_engine *e, const obsd_t *obs, int n, gtime_t t)
{
	double x[7], P[49], worst, w2, x2[7], P2[49];
	unsigned skip = 0;
	int who, w;
	bool again = false;

	if (n > 31)
		return false;
solve_again:
	if (!first_solution(e, obs, n, skip, x, P, &worst, &who))
		worst = 1e9;
	while (worst > 3) {                     /* leave out the one without which the others agree best */
		double best = worst;
		unsigned drop = 0;

		for (int i = 0; i < n; i++)
			if (!(skip >> i & 1) && first_solution(e, obs, n, skip | 1u << i, x2, P2, &w2, &w) && w2 < best) {
				best = w2;
				drop = 1u << i;
			}
		if (!drop || __builtin_popcount(skip) >= 3)
			return false;
		skip |= drop;
		if (!first_solution(e, obs, n, skip, x, P, &worst, &who))
			return false;
	}
	e->guess_unc = 2 * sqrt(P[0] + P[8] + P[16]) + 500;
	memcpy(e->guess, x, sizeof(e->guess));
	/* five satellites that agree show that nothing is badly wrong; the filter does the rest */
	if (P[0] + P[8] + P[16] > SQ(n - __builtin_popcount(skip) >= 5 ? 600 : 200))
		return false;
	/* BeiDou satellites beside their signal: compare with the others, if those agree */
	if (!again) {
		double rs[6 * KG_MAXMEAS], dts[2 * KG_MAXMEAS], var[KG_MAXMEAS], d[KG_MAXMEAS], los[3], sum = 0, lo = 1e9, hi = -1e9;
		int svh[KG_MAXMEAS], m = 0;
		unsigned out = 0;

		satposs(obs[0].time, obs, n, &e->nav.nav, EPHOPT_BRDC, rs, dts, var, svh);
		for (int i = 0; i < n; i++) {
			d[i] = 1e9;
			if (geodist(rs + 6 * i, x, los) <= 0)
				continue;
			d[i] = range_rate(&obs[i], rs + 6 * i, dts + 2 * i, los, x, &e->nav.nav);
			if (satsys(obs[i].sat, NULL) != SYS_CMP) {
				sum += d[i];
				lo = fmin(lo, d[i]);
				hi = fmax(hi, d[i]);
				m++;
			}
		}
		for (int i = 0; m && hi - lo < 6 && i < n; i++)
			if (satsys(obs[i].sat, NULL) == SYS_CMP && d[i] < 1e8 && beside(d[i] - sum / m))
				out |= 1u << i;
		if (out & ~skip) {
			skip |= out;
			again = true;
			worst = 1e9;
			if (n - __builtin_popcount(skip) < 3)
				return false;
			goto solve_again;
		}
	}
	/* without confirmation the time may be wrong by whole data bits. Enough satellites show by how many */
	if (!e->verified) {
		double step = 0.02 * floor(x[6] / 0.02 + 0.5);

		if (n - __builtin_popcount(skip) < 6 || sqrt(P[48]) > 0.003 || fabs(x[6] - step) > 0.008)
			return false;
		t = timeadd(t, step);
	}
	memset(e->x, 0, sizeof(e->x));
	memset(e->P, 0, sizeof(e->P));
	memset(e->slot, 0, sizeof(e->slot));
	memset(e->sa, 0, sizeof(e->sa));
	memset(e->sb, 0, sizeof(e->sb));
	{                                       /* the filter gets the same measurements again: start it with less confidence */
		static const int to[6] = { X_P, X_P + 1, X_P + 2, X_B, X_G, X_C };

		for (int i = 0; i < 6; i++) {
			e->x[to[i]] = x[i];
			for (int j = 0; j < 6; j++)
				e->P[to[i]][to[j]] = 4 * P[i + 7 * j];
		}
	}
	e->P[X_G][X_G] += 1; e->P[X_C][X_C] += 1;
	e->P[X_N][X_N] = SQ(30);                /* NavIC's time beside that of GPS, m */
	for (int i = 0; i < 3; i++)
		e->P[X_V + i][X_V + i] = SQ(5);
	e->P[X_D][X_D] = SQ(1500);              /* 5 ppm */
	e->t0 = e->clock;
	e->g0 = t;
	e->prev = e->last = 0;
	e->bad = 0;
	e->still = false;
	e->since = e->epochs;
	e->run = true;
	e->tunc = 1e-6;
	return true;
}

static void add(struct kg_engine *e, int to, int from, double f)        /* x[to] += f * x[from], with the covariance */
{
	e->x[to] += f * e->x[from];
	for (int j = 0; j < KG_NX; j++)
		e->P[to][j] += f * e->P[from][j];
	for (int i = 0; i < KG_NX; i++)
		e->P[i][to] += f * e->P[i][from];
}
static void scale(struct kg_engine *e, int i, double f)
{
	e->x[i] *= f;
	for (int j = 0; j < KG_NX; j++)
		e->P[i][j] *= f;
	for (int j = 0; j < KG_NX; j++)
		e->P[j][i] *= f;
}
static void predict(struct kg_engine *e, double dt)
{
	double q = e->still ? 1e-3 : 2.0, f = exp(-dt / ECHO_TIME);

	for (int i = 0; i < 3; i++)
		add(e, X_P + i, X_V + i, dt);
	add(e, X_B, X_D, dt);
	for (int i = 0; i < 3; i++) {           /* unknown acceleration */
		e->P[X_P + i][X_P + i] += q * dt * dt * dt / 3;
		e->P[X_P + i][X_V + i] += q * dt * dt / 2;
		e->P[X_V + i][X_P + i] += q * dt * dt / 2;
		e->P[X_V + i][X_V + i] += q * dt;
	}
	e->P[X_B][X_B] += 0.05 * dt;
	e->P[X_D][X_D] += 0.02 * dt;
	e->P[X_G][X_G] += 1e-3 * dt;
	e->P[X_C][X_C] += 1e-3 * dt;
	e->P[X_N][X_N] += 1e-3 * dt;
	for (int i = 0; i < KG_SLOTS; i++)
		if (e->slot[i].sat)
			scale(e, X_M + i, f);
}

static int find_slot(struct kg_engine *e, int sat, double now, double var)
{
	int best = 0;

	for (int i = 0; i < KG_SLOTS; i++) {
		if (e->slot[i].sat == sat)
			return i;
		if (!e->slot[i].sat)
			e->slot[i].seen = -1e9;
		if (e->slot[i].seen < e->slot[best].seen)
			best = i;
	}
	e->slot[best] = (struct kg_slot){ .sat = sat, .seen = now, .turns = NAN };
	scale(e, X_M + best, 0);
	e->P[X_M + best][X_M + best] = var;
	return best;
}

/* up: from how many sigma on a value that is too large gets less weight. A reflection only makes a range longer */
static bool update(struct kg_engine *e, const double *h, double v, double var, double gate, double up)
{
	double PH[KG_NX], s = var;

	for (int i = 0; i < KG_NX; i++) {
		PH[i] = 0;
		for (int j = 0; j < KG_NX; j++)
			PH[i] += e->P[i][j] * h[j];
	}
	for (int i = 0; i < KG_NX; i++)
		s += h[i] * PH[i];
	if (v * v > gate * gate * s)
		return false;
	if (v < 0)
		up = HUBER;
	if (v * v > SQ(up) * s)               /* suspicious: less weight (Huber) */
		s = fabs(v) / up * sqrt(s);
	for (int i = 0; i < KG_NX; i++)
		e->x[i] += PH[i] / s * v;
	for (int i = 0; i < KG_NX; i++)
		for (int j = 0; j < KG_NX; j++)
			e->P[i][j] -= PH[i] * PH[j] / s;
	return true;
}

/* Is the velocity of the last seconds zero? A chi-square test without the filter, which would only confirm itself */
static void standing(struct kg_engine *e, double dt)
{
	double a[16], v[4], q[9], w[3], chi = 0, f = exp(-dt / 5);

	for (int i = 0; i < 4; i++)
		for (int j = 0; j < 4; j++)
			a[i + 4 * j] = e->sa[i][j];
	if (matinv(a, 4))
		return;
	matmul("NN", 4, 1, 4, a, e->sb, v);
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			q[i + 3 * j] = a[i + 4 * j];
	if (q[0] + q[4] + q[8] < SQ(3) && !matinv(q, 3)) {
		matmul("NN", 3, 1, 3, q, v, w);
		chi = dot3(v, w);
		e->still = e->still ? chi < 25 : chi < 9 && norm(v, 3) < 0.8;
	} else {
		e->still = false;
	}
	for (int i = 0; i < 4; i++) {
		for (int j = 0; j < 4; j++)
			e->sa[i][j] *= f;
		e->sb[i] *= f;
	}
	for (int i = 0; e->still && i < 3; i++) {
		double h[KG_NX] = { 0 };

		h[X_V + i] = 1;
		update(e, h, -e->x[X_V + i], SQ(0.1), 1e9, HUBER);
	}
}

static int filter_epoch(struct kg_engine *e, const obsd_t *obs, struct kg_meas **who, int n)
{
	double rs[6 * KG_MAXMEAS], dts[2 * KG_MAXMEAS], var[KG_MAXMEAS];
	int svh[KG_MAXMEAS], used = 0, seen = 0, wrong = 0, sure = 0, strong = 0, corrected, stations;
	double prc[KG_MAXMEAS], away = 0;
	bool sbas[KG_MAXMEAS];

	satposs(obs[0].time, obs, n, &e->nav.nav, EPHOPT_BRDC, rs, dts, var, svh);
	/* one of both: stations in Japan nearby are better than a model for a continent */
	stations = kg_slas_correct(&e->nav, obs, n, e->x, rs, prc, &away);
	if (stations)
		memset(sbas, 0, sizeof(sbas));
	corrected = stations ? 0 : kg_sbas_correct(&e->nav, obs, n, e->x, rs, dts, var, sbas);
	e->fix.sbas = 0;
	for (int i = 0; i < n; i++)
		strong += obs[i].SNR[0] >= WEAK;
	for (int i = 0; i < n; i++) {
		double h[KG_NX] = { 0 }, los[3], pos[3], azel[2], r, ion = 0, vi, tro = 0, vt, freq, sg, rate;
		bool ok;
		int sys = satsys(obs[i].sat, NULL);

		if (strong >= 7 && obs[i].SNR[0] < WEAK)
			continue;                       /* only adds reflections */
		if (sys == SYS_SBS && (!corrected || !sbas[i]))
			continue;                       /* how far its clock is beside GPS time is only known with the corrections */

		ecef2pos(e->x, pos);
		r = geodist(rs + 6 * i, e->x, los);
		if (r <= 0 || satexclude(obs[i].sat, var[i], svh[i], NULL) || norm(rs + 6 * i, 3) < 1e6)
			continue;
		satazel(pos, los, azel);
		who[i]->az = azel[0] * R2D;
		who[i]->el = azel[1] * R2D;
		if (azel[1] < 3 * D2R)
			continue;
		if (sys == SYS_CMP && e->epochs - e->since > 5 &&
		    beside(range_rate(&obs[i], rs + 6 * i, dts + 2 * i, los, e->x, &e->nav.nav) + dot3(e->x + X_V, los) - e->x[X_D]))
			continue;
		seen++;
		freq = sys == SYS_IRN ? FREQL1 : sat2freq(obs[i].sat, obs[i].code[0], &e->nav.nav);     /* RTKLIB does not know NavIC on L1 */
		if (!kg_sbas_delay(&e->nav, obs[i].time, pos, azel, &ion))
			ionocorr(obs[i].time, &e->nav.nav, obs[i].sat, pos, azel, IONOOPT_BRDC, &ion, &vi);
		tropcorr(obs[i].time, &e->nav.nav, pos, azel, TROPOPT_SAAS, &tro, &vt);
		ion *= SQ(FREQL1 / freq);
		if (!isnan(prc[i])) {
			ion = -prc[i];
			tro = 0;
		}
		{
			double ec = hypot(echo(obs[i].SNR[0], azel[1], sys), e->nav.sigma[obs[i].sat - 1]), dt = e->prev, f = exp(-(dt - e->last) / ECHO_TIME);
			int sl = find_slot(e, obs[i].sat, dt, SQ(ec)), st = X_M + sl;
			struct kg_slot *s = &e->slot[sl];
			double tgd = sys == SYS_GLO ? 0 : e->nav.nav.eph[obs[i].sat - 1].tgd[sys == SYS_GAL];      /* Galileo: the clock of I/NAV is for E1 and E5b */
			double v = obs[i].P[0] - CLIGHT * tgd - (r + e->x[X_B] - CLIGHT * dts[2 * i] + ion + tro) -
				   (sys == SYS_GLO ? e->x[X_G] : sys == SYS_CMP ? e->x[X_C] : sys == SYS_IRN ? e->x[X_N] : 0) - e->x[st], range;

			e->P[st][st] += SQ(ec) * (1 - f * f);
			sg = noise(obs[i].SNR[0]);
			for (int k = 0; k < 3; k++)
				h[X_P + k] = -los[k];
			h[X_B] = h[st] = 1;
			if (sys == SYS_GLO)
				h[X_G] = 1;
			if (sys == SYS_CMP)
				h[X_C] = 1;
			if (sys == SYS_IRN)
				h[X_N] = 1;
			/*
			 * Off by whole milliseconds: the time was only assumed, or the core has guessed the edge of a bit wrongly.
			 * If the satellite itself has told the time, it may also be the filter that is wrong.
			 */
			if (fabs(v) > 2e5 && fabs(v) < 3e8) {
				double ms = v / (CLIGHT * 1e-3), whole = floor(ms + 0.5);

				if (fabs(ms - whole) < 2e-3) {
					wrong += (who[i]->flags & 8) && fabs(fmod(whole, 20)) < 0.5 && !s->shift;
					s->shift -= (int)whole;
					s->range = 0;
					seen--;
					continue;               /* right from the next epoch on */
				}
			}
			who[i]->res = v;
			who[i]->sg = sqrt(SQ(sg) + SQ(ec));
			range = obs[i].P[0] + who[i]->cycles * CLIGHT / freq;
			ok = update(e, h, v, SQ(sg), 4, 1);

			memset(h, 0, sizeof(h));
			/* range rate if the tablet stood still and the clock was right */
			rate = dot3(rs + 6 * i + 3, los) + OMGE / CLIGHT * (rs[4 + 6 * i] * e->x[0] - rs[3 + 6 * i] * e->x[1]) - CLIGHT * dts[1 + 2 * i];
			dt -= s->seen;
			/* the change since the last second from the carrier, else the Doppler */
			if (!isnan(who[i]->turns) && !isnan(s->turns) && s->slips == who[i]->slips && dt > 0.2 && dt < 3) {
				/* the phase knows the change to some cm. It is the mean since the last epoch, so the tablet may have been slower or faster than now */
				double mean = (rate + s->rate) / 2;

				s->rate = rate;
				rate = (who[i]->turns - s->turns) * CLIGHT / freq / dt - mean;
				sg = 0.15 + 0.3 * pow(10, (18 - obs[i].SNR[0]) / 10);
			} else if (s->rate = rate, sys == SYS_GPS && s->range && dt > 0.2 && dt < 3 && fabs((range - s->range) / dt + obs[i].D[0] * CLIGHT / freq) < 10) {
				rate = (range - s->range) / dt - rate;
				sg = (0.25 + 1.0 * pow(10, (18 - obs[i].SNR[0]) / 10)) / fmin(dt, 1);
			} else {
				rate = -obs[i].D[0] * CLIGHT / freq - rate;
				sg = 0.4 + 1.4 * pow(10, (18 - obs[i].SNR[0]) / 10);
			}
			who[i]->rr = rate;
			who[i]->rs = sg;
			for (int k = 0; k < 3; k++)
				h[X_V + k] = -los[k];
			h[X_D] = 1;
			/* fails when the core has locked on a wrong frequency, 25 or 50 Hz off */
			if (update(e, h, rate + dot3(e->x + X_V, los) - e->x[X_D], SQ(sg), 3, HUBER))
			for (int k = 0; k < 4; k++) {
				for (int l = 0; l < 4; l++)
					e->sa[k][l] += (k < 3 ? h[X_V + k] : 1) * (l < 3 ? h[X_V + l] : 1) / SQ(sg);
				e->sb[k] += (k < 3 ? h[X_V + k] : 1) * rate / SQ(sg);
			}
			s->range = range;
			s->turns = who[i]->turns;
			s->slips = who[i]->slips;
			s->seen = e->prev;
		}
		if (!ok)
			continue;
		used++;
		e->fix.sbas += (sbas[i] && sys != SYS_SBS) || !isnan(prc[i]);
		sure += !!(who[i]->flags & 8) && !e->slot[find_slot(e, obs[i].sat, e->prev, 0)].shift;
		who[i]->used = true;
	}
	standing(e, e->prev - e->last);
	/* most satellites disagree with the filter: it is wrong, not they */
	e->bad = wrong > sure ? 5 : seen >= 4 && used * 2 < seen ? e->bad + 1 : 0;
	return used;
}

static void publish(struct kg_engine *e, int used)
{
	double pos[3], E[9], v[3], c[3] = { 0 }, cv[3] = { 0 };
	struct kg_fix *f = &e->fix;

	ecef2pos(e->x, pos);
	xyz2enu(pos, E);
	matmul("NN", 3, 1, 3, E, e->x + X_V, v);
	for (int k = 0; k < 3; k++)
		for (int i = 0; i < 3; i++)
			for (int j = 0; j < 3; j++) {
				c[k] += E[k + 3 * i] * E[k + 3 * j] * e->P[X_P + i][X_P + j];
				cv[k] += E[k + 3 * i] * E[k + 3 * j] * e->P[X_V + i][X_V + j];
			}
	f->time = kg_time(e, e->clock);
	f->lat = pos[0] * R2D;
	f->lon = pos[1] * R2D;
	f->alt = pos[2];
	f->ve = v[0]; f->vn = v[1]; f->vu = v[2];
	/* with few satellites one reflection is enough to shift everything */
	f->hacc = (used < 6 ? 1.7 : 1.1) * sqrt(c[0] + c[1]);
	f->vacc = 2 * sqrt(c[2]);               /* a reflection from high above shifts the height for minutes */
	f->sacc = sqrt(cv[0] + cv[1]);
	f->drift = e->x[X_D] / CLIGHT;
	f->used = used;
	f->valid = f->hacc < 300;
}

/* Before the first position: one satellite gives the time, and with a rough position a good one, and the error of the clock */
static void first_satellite(struct kg_engine *e, gtime_t t)
{
	double unc;
	const double *p = kg_where(e, &unc);
	const struct kg_meas *m = NULL;
	struct kg_view v;
	double delay = 0.077;

	for (int i = 0; i < e->nmeas; i++)
		if ((e->meas[i].flags & 0x21) == 0x21 && e->meas[i].ttx > 1 && (!m || e->meas[i].cn0 + 50 * !!(e->meas[i].flags & 8) > m->cn0 + 50 * !!(m->flags & 8)))
			m = &e->meas[i];
	if (!m || m->cn0 < 15)
		return;
	e->tunc = m->flags & 8 ? 0.01 : fmax(e->tunc, 0.01);
	if (p && m->sat && kg_look(e, m->sat, t, p, &v)) {
		delay = v.delay;
		if (m->flags & 8)
			e->tunc = fmin(unc / CLIGHT + 1e-5, 0.01);
		if (30 + unc * 1e-3 < e->cunc) {
			e->coff = -(m->freq - v.freq) / FREQL1;
			e->cunc = 30 + unc * 1e-3;
		}
	}
	if (!(m->flags & 8))                    /* its time was ours */
		return;
	/* arrival at the clock e->clock + trx */
	e->t0 = e->clock;
	e->g0 = timeadd(sent(m->num, m->ttx, t), delay - m->trx);
}

/* One satellite has told the time: correct the assumed times of the others by whole data bits */
static void same_bits(struct kg_engine *e, gtime_t t)
{
	double unc, ref = 1e9;
	const double *p = kg_where(e, &unc);
	struct kg_view v;

	if (!e->verified || !p || unc > 1.5e6)
		return;
	for (int pass = 0; pass < 2; pass++)
		for (int i = 0; i < e->nmeas; i++) {
			struct kg_meas *m = &e->meas[i];
			double d;

			if ((m->flags & 0x21) != 0x21 || !m->sat || (m->flags & 8 ? 0 : 1) != pass || !kg_look(e, m->sat, t, p, &v))
				continue;
			/* arrival minus what is expected from here; the same for all, apart from bits */
			d = timediff(sent(m->num, m->ttx, t), t) + v.delay - m->trx;
			if (!pass) {
				if (ref > 1e8)
					ref = d;
			} else if (ref < 1e8) {
				m->ttx -= 0.02 * floor((d - ref) / 0.02 + 0.5);
			}
		}
}

bool kg_engine_epoch(struct kg_engine *e, const uint8_t *d, size_t len)
{
	uint8_t b[0x15d4] = { 0 };
	obsd_t obs[KG_MAXMEAS];
	struct kg_meas *who[KG_MAXMEAS];
	gtime_t t;
	uint64_t clock;
	int n, used;

	if (len < 8)
		return false;
	memcpy(b, d, len < sizeof(b) ? len : sizeof(b));        /* zeros at the end are not sent */
	clock = get32(b + 4) | (uint64_t)get32(b + 8) << 32;
	if (e->g0.time && !(fabs((double)(int64_t)(clock - e->t0) / KG_TICK) < LONGEST))
		return false;
	e->clock = clock;
	if (e->g0.time && e->epochs % 10 == 0) {
		double unc;
		const double *p = kg_where(e, &unc);

		if (p)
			kg_glo_slots(&e->nav, kg_time(e, e->clock), p);
	}
	e->gain = e->nav.ours && b[13] & 0x80 ? b[13] & 31 : -1;
	read_measurements(e, b + 16, b[12] > KG_MAXMEAS ? KG_MAXMEAS : b[12]);
	e->epochs++;
	e->fix.valid = false;

	if (!e->g0.time)                        /* not even a rough time: the week is unknown */
		return false;
	if (!e->run) {
		/* the system clock may be seconds off, the satellites are not */
		t = kg_time(e, e->clock);
		e->verified = false;
		for (int pass = 0; pass < 2 && !e->verified; pass++)
			for (int i = 0; i < e->nmeas; i++)
				if ((e->meas[i].flags & 0x21) == 0x21 && e->meas[i].ttx > 1 && (pass || e->meas[i].flags & 8)) {
					t = timeadd(sent(e->meas[i].num, e->meas[i].ttx, t), 0.075);
					e->verified = !pass;
					break;
				}
		same_bits(e, t);
		n = observations(e, t, obs, who);
		if (n < 2 || !start(e, obs, n, t)) {
			first_satellite(e, t);
			return false;
		}
		kg_glo_slots(&e->nav, t, e->x);
	} else {
		double now = (double)(int64_t)(e->clock - e->t0) / KG_TICK;

		t = timeadd(e->g0, now);
		predict(e, now - e->prev);
		e->last = e->prev;
		e->prev = now;
		n = observations(e, t, obs, who);
	}
	used = n ? filter_epoch(e, obs, who, n) : 0;
	if (!(fabs(e->x[X_D]) < 20e-6 * CLIGHT) || !(norm(e->x, 3) < 1e8) || !(norm(e->x + X_V, 3) < 1e4))
		e->bad = 5;                     /* no crystal is that wrong, and nobody that far away or fast */
	if (e->bad >= 5) {
		e->run = false;
		e->guess_unc = 0;
		e->tunc = 2.5;
		e->coff = fabs(e->x[X_D]) < 20e-6 * CLIGHT ? e->x[X_D] / CLIGHT : 0;
		e->cunc = 300;
		return false;
	}
	publish(e, used);
	return e->fix.valid && used >= 1;
}
