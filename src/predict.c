/* SPDX-License-Identifier: MIT */
/*
 * Orbits for later: from the last orbit that a satellite has sent, its way is calculated by numerical integration with the attraction of the Earth (8th degree), the Sun
 * and the Moon and the pressure of the sunlight. So the receiver starts fast after days without any reception or network.
 */
#include "kgnss.h"
#include <math.h>
#include <string.h>

#define GM 3.986004415e14
#define RE 6378136.3
#define GMS 1.32712440018e20
#define GMM 4.902800e12
#define AU 149597870691.0

/* EGM96, public domain: normalized coefficients C, S of degree n, order m */
static const struct { signed char n, m; double c, s; } egm[] = {
	{ 2, 0, -4.84165371736e-04, 0 }, { 2, 1, -1.86987635955e-10, 1.19528012031e-09 }, { 2, 2, 2.43914352398e-06, -1.40016683654e-06 },
	{ 3, 0, 9.57254173792e-07, 0 }, { 3, 1, 2.02998882184e-06, 2.48513158716e-07 }, { 3, 2, 9.04627768605e-07, -6.19025944205e-07 }, { 3, 3, 7.21072657057e-07, 1.41435626958e-06 },
	{ 4, 0, 5.39873863789e-07, 0 }, { 4, 1, -5.36321616971e-07, -4.73440265853e-07 }, { 4, 2, 3.50694105785e-07, 6.62671572540e-07 }, { 4, 3, 9.90771803829e-07, -2.00928369177e-07 }, { 4, 4, -1.88560802735e-07, 3.08853169333e-07 },
	{ 5, 0, 6.85323475630e-08, 0 }, { 5, 1, -6.21012128528e-08, -9.44226127525e-08 }, { 5, 2, 6.52438297612e-07, -3.23349612668e-07 }, { 5, 3, -4.51955406071e-07, -2.14847190624e-07 }, { 5, 4, -2.95301647654e-07, 4.96658876769e-08 }, { 5, 5, 1.74971983203e-07, -6.69384278219e-07 },
	{ 6, 0, -1.49957994714e-07, 0 }, { 6, 1, -7.60879384947e-08, 2.62890545501e-08 }, { 6, 2, 4.81732442832e-08, -3.73728201347e-07 }, { 6, 3, 5.71730990516e-08, 9.02694517163e-09 }, { 6, 4, -8.62142660109e-08, -4.71408154267e-07 }, { 6, 5, -2.67133325490e-07, -5.36488432483e-07 }, { 6, 6, 9.67616121092e-09, -2.37192006935e-07 },
};

/* the pole of the Earth's rotation, radians. It wanders some metres; without it orbits would be 100 m off within hours. kg_find_pole() finds it from the orbits */
double kg_pole[2];

/* acceleration by the uneven Earth in its own system, by the recursion of the solid harmonics V, W (Montenbruck, Gill: Satellite Orbits, 3.2.4) */
static void earth(const double *r, double *a)
{
	enum { N = 6 };
	double V[N + 2][N + 2] = { { 0 } }, W[N + 2][N + 2] = { { 0 } }, r2 = dot3(r, r), rho = RE * RE / r2, x = RE * r[0] / r2, y = RE * r[1] / r2, z = RE * r[2] / r2;

	V[0][0] = RE / sqrt(r2);
	for (int m = 0; m <= N + 1; m++) {
		if (m) {
			V[m][m] = (2 * m - 1) * (x * V[m - 1][m - 1] - y * W[m - 1][m - 1]);
			W[m][m] = (2 * m - 1) * (x * W[m - 1][m - 1] + y * V[m - 1][m - 1]);
		}
		for (int n = m + 1; n <= N + 1; n++) {
			V[n][m] = ((2 * n - 1) * z * V[n - 1][m] - (n > m + 1 ? (n + m - 1) * rho * V[n - 2][m] : 0)) / (n - m);
			W[n][m] = ((2 * n - 1) * z * W[n - 1][m] - (n > m + 1 ? (n + m - 1) * rho * W[n - 2][m] : 0)) / (n - m);
		}
	}
	a[0] = -V[1][1];
	a[1] = -W[1][1];
	a[2] = -V[1][0];
	for (unsigned i = 0; i < sizeof(egm) / sizeof(*egm); i++) {
		int n = egm[i].n, m = egm[i].m;
		double f = (m ? 2 : 1) * (2 * n + 1), C, S;

		for (int k = n - m + 1; k <= n + m; k++)
			f /= k;
		C = egm[i].c * sqrt(f);
		S = egm[i].s * sqrt(f);
		if (!m) {
			a[0] -= C * V[n + 1][1];
			a[1] -= C * W[n + 1][1];
		} else {
			double q = (n - m + 1) * (n - m + 2);

			a[0] += 0.5 * (-C * V[n + 1][m + 1] - S * W[n + 1][m + 1] + q * (C * V[n + 1][m - 1] + S * W[n + 1][m - 1]));
			a[1] += 0.5 * (-C * W[n + 1][m + 1] + S * V[n + 1][m + 1] + q * (-C * W[n + 1][m - 1] + S * V[n + 1][m - 1]));
		}
		a[2] += (n - m + 1) * (-C * V[n + 1][m] - S * W[n + 1][m]);
	}
	for (int i = 0; i < 3; i++)
		a[i] *= GM / (RE * RE);
}

/* from the inertial system of the year 2000 to the Earth's; g: sidereal time. RTKLIB's function keeps its last result by the time only, so the pole is applied here */
static void frame(gtime_t t, double *U, double *g)
{
	double erp[5] = { 0 }, A[9], W[9] = { 1, 0, -kg_pole[0], 0, 1, kg_pole[1], kg_pole[0], -kg_pole[1], 1 };

	eci2ecef(gpst2utc(t), erp, A, g);
	matmul("NN", 3, 3, 3, W, A, U);
}
/* the frame does not turn during one integration: U is the rotation at t0, the Earth's turn since then is applied here */
struct model { gtime_t t0; double U[9], srp; double sun0[3], sun1[3], moon0[3], moon1[3], span; };
static void sky(const struct model *m, gtime_t t, double *sun, double *moon)	/* in the inertial system of eci2ecef() */
{
	double erp[5] = { 0 }, s[3], l[3], A[9], R[9] = { 0 }, g, d[3], e[3];

	sunmoonpos(gpst2utc(t), erp, s, l, &g);
	eci2ecef(gpst2utc(t), erp, A, &g);
	/* RTKLIB calculates both in the system of the date, but turns them as if it were that of the year 2000: 0.37 degrees off by now. Undo that, and turn them with the
	 * sidereal time alone */
	R[0] = R[4] = cos(g); R[3] = sin(g); R[1] = -sin(g); R[8] = 1;
	matmul("TN", 3, 1, 3, A, s, d);
	matmul("NN", 3, 1, 3, R, d, e);
	matmul("TN", 3, 1, 3, A, e, sun);
	matmul("TN", 3, 1, 3, A, l, d);
	matmul("NN", 3, 1, 3, R, d, e);
	matmul("TN", 3, 1, 3, A, e, moon);
	(void)m;
}
static void third(const double *r, const double *b, double gm, double *a)
{
	double d[3], n, k = norm(b, 3);

	for (int i = 0; i < 3; i++)
		d[i] = b[i] - r[i];
	n = norm(d, 3);
	for (int i = 0; i < 3; i++)
		a[i] += gm * (d[i] / (n * n * n) - b[i] / (k * k * k));
}
static void force(const struct model *m, double t, const double *y, double *dy)
{
	double c = cos(OMGE * t), s = sin(OMGE * t), R[9], q[3], f[3], a[3], sun[3], moon[3], u = t / m->span, d[3], n, along, off;

	/* the rotation at t0, then the Earth's turn */
	for (int j = 0; j < 3; j++) {
		R[3 * j] = c * m->U[3 * j] + s * m->U[1 + 3 * j];
		R[1 + 3 * j] = -s * m->U[3 * j] + c * m->U[1 + 3 * j];
		R[2 + 3 * j] = m->U[2 + 3 * j];
	}
	matmul("NN", 3, 1, 3, R, y, q);
	earth(q, f);
	matmul("TN", 3, 1, 3, R, f, a);
	for (int i = 0; i < 3; i++) {
		sun[i] = m->sun0[i] + (m->sun1[i] - m->sun0[i]) * u;
		moon[i] = m->moon0[i] + (m->moon1[i] - m->moon0[i]) * u;
	}
	third(y, sun, GMS, a);
	third(y, moon, GMM, a);
	for (int i = 0; i < 3; i++)
		d[i] = y[i] - sun[i];
	n = norm(d, 3);
	along = dot3(y, sun) / norm(sun, 3);
	off = sqrt(fmax(0, dot3(y, y) - along * along));
	if (along > 0 || off > RE)              /* not in the shadow */
		for (int i = 0; i < 3; i++)
			a[i] += m->srp * d[i] / n * AU * AU / (n * n);
	for (int i = 0; i < 3; i++) {
		dy[i] = y[3 + i];
		dy[3 + i] = a[i];
	}
}
/* rs: position and velocity in the Earth's system at t, moved by dt seconds */
void kg_propagate(gtime_t t, double *rs, double dt, double srp)
{
	double y[6], U[9], v[3], w[3], h = dt < 0 ? -1800 : 1800;

	frame(t, U, NULL);
	matmul("TN", 3, 1, 3, U, rs, y);
	/* the axis of rotation in the Earth's system is not its z axis, but that of the pole */
	w[0] = OMGE * kg_pole[0];
	w[1] = -OMGE * kg_pole[1];
	w[2] = OMGE;
	cross3(w, rs, v);
	for (int i = 0; i < 3; i++)
		v[i] += rs[3 + i];
	matmul("TN", 3, 1, 3, U, v, y + 3);
	while (fabs(dt) > 1e-6) {               /* half an hour at a time with exact rotation, Sun and Moon; four steps of the Runge-Kutta method in it */
		struct model m = { .t0 = t, .srp = srp, .span = fabs(dt) < fabs(h) ? dt : h };
		double step = m.span / 6;

		memcpy(m.U, U, sizeof(U));
		sky(&m, t, m.sun0, m.moon0);
		sky(&m, timeadd(t, m.span), m.sun1, m.moon1);
		for (int k = 0; k < 6; k++) {
			double k1[6], k2[6], k3[6], k4[6], w[6], s = k * step;

			force(&m, s, y, k1);
			for (int i = 0; i < 6; i++) w[i] = y[i] + step / 2 * k1[i];
			force(&m, s + step / 2, w, k2);
			for (int i = 0; i < 6; i++) w[i] = y[i] + step / 2 * k2[i];
			force(&m, s + step / 2, w, k3);
			for (int i = 0; i < 6; i++) w[i] = y[i] + step * k3[i];
			force(&m, s + step, w, k4);
			for (int i = 0; i < 6; i++) y[i] += step / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
		}
		t = timeadd(t, m.span);
		dt -= m.span;
		frame(t, U, NULL);
	}
	matmul("NN", 3, 1, 3, U, y, rs);
	matmul("NN", 3, 1, 3, U, y + 3, v);
	cross3(w, rs, rs + 3);
	for (int i = 0; i < 3; i++)
		rs[3 + i] = v[i] - rs[3 + i];
}

/*
 * Position and velocity at the reference time of an orbit, so that the integrated way fits the orbit as well as possible for the hours in which it is valid: the velocity at
 * one moment is only good to a mm/s, which makes 300 m in a day
 */
static void broadcast(const void *orbit, bool glo, gtime_t t, double *rs)
{
	double d, var;

	if (glo)
		geph2pos(t, orbit, rs, &d, &var);
	else
		eph2pos(t, orbit, rs, &d, &var);
}
bool kg_state(const void *orbit, bool glo, gtime_t t0, double srp, double *rs)
{
	enum { P = 9 };
	double half = glo ? 840 : 7000, a[6], b[6], x[P][3], s[6];
	static const double h[6] = { 10, 10, 10, 1e-3, 1e-3, 1e-3 };

	for (int i = 0; i < P; i++)
		broadcast(orbit, glo, timeadd(t0, half * (2.0 * i / (P - 1) - 1)), x[i]);
	broadcast(orbit, glo, timeadd(t0, 0.5), b);
	broadcast(orbit, glo, timeadd(t0, -0.5), a);
	broadcast(orbit, glo, t0, s);
	for (int i = 0; i < 3; i++)
		s[3 + i] = b[i] - a[i];
	for (int turn = 0; turn < 2; turn++) {
		double y[7][P][3], N[36] = { 0 }, r[6] = { 0 }, dx[6];

		for (int k = 0; k < 7; k++)
			for (int side = -1; side < 2; side += 2) {
				double w[6];

				memcpy(w, s, sizeof(w));
				if (k)
					w[k - 1] += h[k - 1];
				if (side < 0)
					memcpy(y[k][P / 2], w, 3 * sizeof(double));
				for (int i = 1; i <= P / 2; i++) {
					double step = side * half * 2 / (P - 1);

					kg_propagate(timeadd(t0, step * (i - 1)), w, step, srp);
					memcpy(y[k][P / 2 + side * i], w, 3 * sizeof(double));
				}
			}
		for (int i = 0; i < P; i++)
			for (int c = 0; c < 3; c++) {
				double H[6], v = x[i][c] - y[0][i][c];

				for (int k = 0; k < 6; k++)
					H[k] = (y[k + 1][i][c] - y[0][i][c]) / h[k] * (k < 3 ? 1 : 1e-3);
				for (int k = 0; k < 6; k++) {
					for (int l = 0; l < 6; l++)
						N[k + 6 * l] += H[k] * H[l];
					r[k] += H[k] * v;
				}
			}
		if (matinv(N, 6))
			return false;
		matmul("NN", 6, 1, 6, N, r, dx);
		for (int k = 0; k < 6; k++)
			s[k] += dx[k] * (k < 3 ? 1 : 1e-3);
	}
	memcpy(rs, s, sizeof(s));
	return true;
}

/* how badly the integrated way fits an orbit, m^2 */
static double misfit(const void *orbit, bool glo, gtime_t t0, double srp)
{
	double s[6], w[6], x[3], q = 0, half = glo ? 840 : 7000;

	if (!kg_state(orbit, glo, t0, srp, s))
		return 0;
	for (int i = -2; i <= 2; i++) {
		memcpy(w, s, sizeof(w));
		kg_propagate(t0, w, half * i / 2, srp);
		broadcast(orbit, glo, timeadd(t0, half * i / 2), x);
		for (int c = 0; c < 3; c++)
			q += (w[c] - x[c]) * (w[c] - x[c]);
	}
	return q;
}
/* The pole from the orbits of at least four satellites: with a wrong one the integration does not fit them. The misfit is a parabola in x and y */
bool kg_find_pole(const eph_t *const *e, int n)
{
	double d = 0.2 * AS2R, best[2] = { 0.08 * AS2R, 0.3 * AS2R }, f[6];
	static const signed char at[6][2] = { { 0, 0 }, { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 }, { 1, 1 } };

	if (n < 4)
		return false;
	for (int i = 0; i < 6; i++) {
		f[i] = 0;
		kg_pole[0] = best[0] + at[i][0] * d;
		kg_pole[1] = best[1] + at[i][1] * d;
		for (int k = 0; k < n; k++)
			f[i] += misfit(e[k], false, e[k]->toe, 0.9e-7);
	}
	{
		double gx = (f[1] - f[2]) / 2, gy = (f[3] - f[4]) / 2, a = f[1] + f[2] - 2 * f[0], b = f[3] + f[4] - 2 * f[0], c = f[5] - f[0] - gx - gy - a / 2 - b / 2, det = a * b - c * c;
		double x = (-gx * b + gy * c) / det * d + best[0], y = (-gy * a + gx * c) / det * d + best[1];

		if (!(det > 0) || fabs(x) > 0.7 * AS2R || fabs(y) > 0.9 * AS2R) {
			kg_pole[0] = best[0];
			kg_pole[1] = best[1];
			return false;
		}
		kg_pole[0] = x;
		kg_pole[1] = y;
	}
	return true;
}

void kg_orbit_new(struct kg_nav *n, int sat)
{
	int prn;

	if (satsys(sat, &prn) == SYS_GLO)
		n->gbase[prn - 1] = n->nav.geph[prn - 1];
	else
		n->base[sat - 1] = n->nav.eph[sat - 1];
	n->sigma[sat - 1] = 0;
	n->tried[sat - 1] = 0;
}

/* the 15 numbers of a broadcast orbit, so that it follows the integrated way for two hours to both sides */
static bool elements(eph_t *e, const double *rs, double srp)
{
	enum { P = 17, K = 15 };
	double *const v[K] = { &e->A, &e->e, &e->i0, &e->OMG0, &e->omg, &e->M0, &e->deln, &e->idot, &e->OMGd, &e->cuc, &e->cus, &e->crc, &e->crs, &e->cic, &e->cis };
	static const double h[K] = { 1, 1e-8, 1e-8, 1e-8, 1e-6, 1e-6, 1e-12, 1e-12, 1e-11, 1e-7, 1e-7, 1, 1, 1e-8, 1e-8 };
	double x[P][3], q = 0, d, var;

	for (int side = -1; side < 2; side += 2) {
		double w[6];

		memcpy(w, rs, sizeof(w));
		memcpy(x[P / 2], w, 3 * sizeof(double));
		for (int i = 1; i <= P / 2; i++) {
			kg_propagate(timeadd(e->toe, side * 900 * (i - 1)), w, side * 900, srp);
			memcpy(x[P / 2 + side * i], w, 3 * sizeof(double));
		}
	}
	for (int turn = 0; turn < 8; turn++) {
		double y[P][3], H[P][3][K], N[K * K] = { 0 }, r[K] = { 0 }, dx[K], z[3], size[K] = { 0 };

		for (int i = 0; i < P; i++)
			eph2pos(timeadd(e->toe, 900 * (i - P / 2)), e, y[i], &d, &var);
		for (int k = 0; k < K; k++) {
			double keep = *v[k];

			*v[k] += h[k];
			for (int i = 0; i < P; i++) {
				eph2pos(timeadd(e->toe, 900 * (i - P / 2)), e, z, &d, &var);
				for (int c = 0; c < 3; c++) {
					H[i][c][k] = z[c] - y[i][c];
					size[k] += H[i][c][k] * H[i][c][k];
				}
			}
			*v[k] = keep;
			size[k] = sqrt(size[k]);
			if (!(size[k] > 0))
				return false;
		}
		q = 0;
		for (int i = 0; i < P; i++)
			for (int c = 0; c < 3; c++) {
				double m = x[i][c] - y[i][c];

				q += m * m / P;
				for (int k = 0; k < K; k++) {
					r[k] += H[i][c][k] / size[k] * m;
					for (int l = 0; l < K; l++)
						N[k + K * l] += H[i][c][k] * H[i][c][l] / size[k] / size[l];
				}
			}
		if (q < 1)
			break;
		for (int k = 0; k < K; k++)
			N[k + K * k] += 1e-9;
		if (matinv(N, K))
			return false;
		matmul("NN", K, 1, K, N, r, dx);
		for (int k = 0; k < K; k++)
			*v[k] += dx[k] / size[k] * h[k];
		if (e->A < 1e7 || e->e < 0 || e->e > 0.1)
			return false;
	}
	return q < 25 * 25;
}

#define SRP 0.9e-7                              /* pressure of the sunlight, m/s^2; good enough for all of them */
static bool too_old(const struct kg_nav *n, int sat, int sys, int prn, gtime_t t)
{
	return sys == SYS_GLO ? fabs(timediff(n->nav.geph[prn - 1].toe, t)) > 960 : fabs(timediff(n->nav.eph[sat - 1].toe, t)) > (n->sigma[sat - 1] > 0 ? 3660 : 7200);
}
int kg_predict_step(struct kg_nav *n, gtime_t t, const double *pos)
{
	int best = 0, prn, sys;
	double top = -5 * D2R, now, days;

	if (!t.time)
		return 0;
	now = (double)t.time;
	if (!n->pole) {                         /* first of all the pole, from four good orbits: about a second */
		const eph_t *e[4];
		int k = 0;

		for (int sat = 1; sat <= MAXSAT && k < 4; sat++)
			if (satsys(sat, NULL) == SYS_GPS && n->base[sat - 1].sat && !n->base[sat - 1].svh)
				e[k++] = &n->base[sat - 1];
		if (k < 4) {
			kg_pole[0] = 0.08 * AS2R;       /* the mean of the last years: within 0.3 seconds of arc */
			kg_pole[1] = 0.35 * AS2R;
		} else {
			n->pole = true;
			kg_find_pole(e, k);
			return -1;
		}
	}
	for (int sat = 1; sat <= MAXSAT; sat++) {
		double rs[6], los[3], azel[2] = { 0, 0 }, llh[3];

		sys = satsys(sat, &prn);
		if (sys == SYS_GLO ? !n->gbase[prn - 1].sat : !((sys & (SYS_GPS | SYS_CMP)) && n->base[sat - 1].sat && !n->base[sat - 1].svh))
			continue;
		if (!too_old(n, sat, sys, prn, t) || now - n->tried[sat - 1] < 600)
			continue;
		if (pos && sys != SYS_GLO) {    /* the highest ones first, by the old orbit */
			broadcast(&n->nav.eph[sat - 1], false, t, rs);
			if (geodist(rs, pos, los) > 0) {
				ecef2pos(pos, llh);
				satazel(llh, los, azel);
			}
		}
		if (azel[1] > top) {
			top = azel[1];
			best = sat;
		}
	}
	if (!best)
		return 0;
	n->tried[best - 1] = now;
	sys = satsys(best, &prn);
	if (sys == SYS_GLO) {
		const geph_t *g = &n->gbase[prn - 1];
		geph_t o = *g;
		double rs[6], dt;

		o.toe = gpst2utc(t);
		o.toe.time = (o.toe.time + 900) / 1800 * 1800;
		o.toe.sec = 0;
		o.toe = utc2gpst(o.toe);
		dt = timediff(o.toe, g->toe);
		days = fabs(dt) / 86400;
		if (days > 4 || !kg_state(g, true, g->toe, SRP, rs))
			return best;
		kg_propagate(g->toe, rs, dt, SRP);
		for (int i = 0; i < 3; i++) {
			o.pos[i] = rs[i];
			o.vel[i] = rs[3 + i];
			o.acc[i] = 0;
		}
		o.taun = g->taun - g->gamn * dt;
		o.tof = o.toe;
		o.iode = -1;
		n->nav.geph[prn - 1] = o;
		n->sigma[best - 1] = 10 + 80 * days;
	} else {
		const eph_t *b = &n->base[best - 1];
		eph_t e = *b;
		double rs[6], dt;
		int week;

		e.toe.time = (t.time + 3600) / 7200 * 7200;
		e.toe.sec = 0;
		dt = timediff(e.toe, b->toe);
		days = fabs(dt) / 86400;
		if (days > 14 || !kg_state(b, false, b->toe, SRP, rs))
			return best;
		kg_propagate(b->toe, rs, dt, SRP);
		/* the old elements, moved on, are the start of the fit */
		e.toes = sys == SYS_CMP ? time2bdt(gpst2bdt(e.toe), &week) : time2gpst(e.toe, &week);
		e.week = week;
		e.M0 = remainder(b->M0 + (sqrt((sys == SYS_CMP ? 3.986004418e14 : 3.9860050e14) / (b->A * b->A * b->A)) + b->deln) * dt, 2 * PI);
		e.i0 = b->i0 + b->idot * dt;
		e.OMG0 = remainder(b->OMG0 + b->OMGd * dt - OMGE * (e.toes - dt - b->toes) * -1, 2 * PI);
		e.f0 = b->f0 + (b->f1 + b->f2 * timediff(e.toe, b->toc)) * timediff(e.toe, b->toc);
		e.f1 = b->f1 + 2 * b->f2 * timediff(e.toe, b->toc);
		e.toc = e.toe;
		e.ttr = t;
		e.iode = -1;
		if (!elements(&e, rs, SRP))
			return best;
		n->nav.eph[best - 1] = e;
		n->sigma[best - 1] = 4 + 35 * days;
	}
	return best;
}
