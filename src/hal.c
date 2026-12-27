/* SPDX-License-Identifier: MIT */
/*
 * gps.default.so: Android's classic GPS library interface (hardware/gps.h) on top of the session.
 *
 * Works without internet. Orbits come from the satellites and are kept in DATA; Android can hand over a RINEX file through its
 * own download (gps_debug.conf: LONGTERM_PSDS_SERVER_1), which makes the first position much faster.
 */
#define LOG_TAG "kgnss"
#include <android/log.h>
#include <errno.h>
#include <hardware/gps.h>
#include <math.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/system_properties.h>
#include <time.h>
#include <unistd.h>
#include "raw.h"
#undef GNSS_NAVIGATION_MESSAGE_TYPE_GPS_L1CA    /* gps.h replaces the right name by one that does not exist */
#include "session.h"
#include "supl.h"
enum { IRNSS = 7 };                       /* NavIC: these headers are older than its place in Android */

/* the open firmware if it is there, else the one from Samsung's gpsd */
static const char *const firmware[] = { "/vendor/firmware/open-gnss-k140.bin", "/vendor/firmware/kepler-k140.bin" };
#define DATA "/data/vendor/gps/"
#define ORBITS DATA "orbits.rnx"
#define STATE DATA "state.txt"
#define CHAIN DATA "osnma.bin"              /* the key chain of Galileo, proven earlier */
#define DOWNLOAD DATA "download.rnx"
#define LOG(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)

static struct {
	pthread_mutex_t lock;
	const GpsCallbacks *cb;
	const GpsXtraCallbacks *xtra;
	gnss_measurement_callback raw;  /* an app wants the raw measurements */
	gnss_navigation_message_callback page;  /* ... and the messages of the satellites */
	bool assisted;
	int wake;
	bool alive, wanted, download, asked;
	pthread_t thread;
	int interval;                   /* ms */
	double utc, utc_at;             /* time from Android at a time of CLOCK_BOOTTIME */
	double lat, lon, unc;           /* position from Android, unc = 0: none */
	int forget;
} g = { .lock = PTHREAD_MUTEX_INITIALIZER, .wake = -1, .interval = 1000 };

static struct kg_session s = { .fd = -1 };
static double reported, saved, last_download;

static void wake(void) { uint64_t one = 1; if (g.wake >= 0 && write(g.wake, &one, 8) < 0) LOG("eventfd: %s", strerror(errno)); }
static void log_line(void *a, const char *t) { (void)a; LOG("%s", t); }

static gtime_t now(void *a)
{
	gtime_t t = { 0 };
	struct timespec r;

	(void)a;
	pthread_mutex_lock(&g.lock);
	if (g.utc > 0) {
		double u = g.utc + kg_boottime() - g.utc_at;

		t.time = (time_t)u;
		t.sec = u - (double)t.time;
	}
	pthread_mutex_unlock(&g.lock);
	if (!t.time) {
		clock_gettime(CLOCK_REALTIME, &r);
		if (r.tv_sec < 1700000000)      /* not set */
			return t;
		t.time = r.tv_sec;
		t.sec = r.tv_nsec * 1e-9;
	}
	return utc2gpst(t);
}

/* ---- what is kept between two uses ---- */
static void load(void)
{
	double lat, lon, alt, coff;
	long long when;
	gtime_t t = now(NULL);
	FILE *f = fopen(STATE, "r");

	if (t.time)
		LOG("%d saved orbits are still good", kg_orbits_load(&s.eng.nav, ORBITS, t));
	if (f && fscanf(f, "%lf %lf %lf %lf %lld", &lat, &lon, &alt, &coff, &when) == 5) {
		s.eng.coff = coff;
		s.eng.cunc = 800;
		if (!s.eng.hinted)              /* it may have travelled: 100 km/h, at least 3 km */
			kg_set_position(&s.eng, lat, lon, alt, fmin(3000 + 28.0 * fmax(0, (double)(t.time - when)), 5e6));
	}
	if (f)
		fclose(f);
	f = fopen(CHAIN, "rb");
	if (f) {
		uint8_t b[600];

		if (s.osnma && kg_osnma_load(s.osnma, b, fread(b, 1, sizeof(b), f)))
			LOG("Galileo's key chain is known");
		fclose(f);
	}
	if (!s.eng.hinted) {
		char zone[PROP_VALUE_MAX] = "";

		__system_property_get("persist.sys.timezone", zone);
		if (kg_hint_zone(&s.eng, zone))
			LOG("rough position from the time zone %s", zone);
	}
}
static void save(void)
{
	const struct kg_fix *p = &s.eng.fix;
	FILE *f;

	kg_orbits_save(&s.eng.nav, ORBITS);
	if (s.osnma) {
		uint8_t b[600];
		size_t n = kg_osnma_save(s.osnma, b, sizeof(b));
		bool ok;

		f = n ? fopen(CHAIN ".new", "wb") : NULL;
		if (f) {
			ok = fwrite(b, 1, n, f) == n;
			if (!fclose(f) && ok)
				rename(CHAIN ".new", CHAIN);
		}
	}
	if (!s.eng.run || !p->valid || p->hacc > 200)
		return;
	f = fopen(STATE ".new", "w");
	if (!f)
		return;
	fprintf(f, "%.5f %.5f %.0f %.9f %lld\n", p->lat, p->lon, p->alt, p->drift, (long long)p->time.time);
	if (!fclose(f))
		rename(STATE ".new", STATE);
	kg_set_position(&s.eng, p->lat, p->lon, p->alt, 3000);
}

/* ---- reports ---- */
static void nmea(const char *body, int64_t utc)
{
	char b[128];
	unsigned c = 0;
	int n;

	for (const char *p = body; *p; p++)
		c ^= (unsigned char)*p;
	n = snprintf(b, sizeof(b), "$%s*%02X\r\n", body, c);
	if (g.cb->nmea_cb)
		g.cb->nmea_cb(utc, b, n);
}
static void constellation(int num, int sat, uint8_t *system, int16_t *svid)
{
	int prn = 0, sys = sat ? satsys(sat, &prn) : 0;

	if (num <= 32) { *system = GNSS_CONSTELLATION_GPS; *svid = num; }
	else if (kg_is_irn(num)) { *system = IRNSS; *svid = num - 32; }
	else if (kg_is_glo(num)) { *system = GNSS_CONSTELLATION_GLONASS; *svid = sys == SYS_GLO ? prn : num - 77 + 100; }
	else if (kg_is_qzs(num)) { *system = GNSS_CONSTELLATION_QZSS; *svid = num - 18; }
	else if (kg_is_bds(num)) { *system = GNSS_CONSTELLATION_BEIDOU; *svid = num - 138; }
	else if (kg_is_gal(num)) { *system = GNSS_CONSTELLATION_GALILEO; *svid = num - 83; }
	else { *system = GNSS_CONSTELLATION_SBAS; *svid = kg_sbs_prn(num); }
}
/* The satellites in the sentences of NMEA 4.11: GSA (which are used, and what their geometry does to the errors) and GSV (all, four in each). dop: of the whole, HDOP is [2] */
static void sentences(const GnssSvStatus *sv, const double dop[4], int64_t utc)
{
	static const struct { int system, id, add; char talker[3]; } sys[7] = { { GNSS_CONSTELLATION_GPS, 1, 0, "GP" }, { GNSS_CONSTELLATION_GLONASS, 2, 64, "GL" },
		{ GNSS_CONSTELLATION_GALILEO, 3, 0, "GA" }, { GNSS_CONSTELLATION_BEIDOU, 4, 0, "GB" }, { GNSS_CONSTELLATION_QZSS, 5, -192, "GQ" },
		{ GNSS_CONSTELLATION_SBAS, 1, -87, "GP" },     /* NMEA: 33 to 64, and the higher ones as they are */
		{ IRNSS, 6, 0, "GI" } };
	char b[120];

	for (int k = 0; k < 7; k++) {
		int used = 0, all = 0, n = 0, at = 0;
#define OTHER(o) ((o).constellation != sys[k].system || (sys[k].add == -87 && (o).svid > 158))
#define NUMBER(o) ((o).svid + (sys[k].add == -87 && (o).svid > 151 ? 0 : sys[k].add))

		for (int i = 0; i < sv->num_svs; i++)
			if (!OTHER(sv->gnss_sv_list[i])) {
				all++;
				used += !!(sv->gnss_sv_list[i].flags & GNSS_SV_FLAGS_USED_IN_FIX);
			}
		if (used) {
			at = snprintf(b, sizeof(b), "GNGSA,A,3");
			for (int i = 0; i < sv->num_svs && n < 12; i++)
				if (sv->gnss_sv_list[i].constellation == sys[k].system && sv->gnss_sv_list[i].flags & GNSS_SV_FLAGS_USED_IN_FIX) {
					at += snprintf(b + at, sizeof(b) - at, ",%02d", NUMBER(sv->gnss_sv_list[i]));
					n++;
				}
			for (; n < 12; n++)
				at += snprintf(b + at, sizeof(b) - at, ",");
			snprintf(b + at, sizeof(b) - at, ",%.1f,%.1f,%.1f,%d", dop[1], dop[2], dop[3], sys[k].id);
			nmea(b, utc);
		}
		n = 0;
		for (int i = 0; i < sv->num_svs; i++) {
			const GnssSvInfo *o = &sv->gnss_sv_list[i];

			if (OTHER(*o))
				continue;
			if (n % 4 == 0)
				at = snprintf(b, sizeof(b), "%sGSV,%d,%d,%02d", sys[k].talker, (all + 3) / 4, n / 4 + 1, all);
			at += snprintf(b + at, sizeof(b) - at, ",%02d,%02.0f,%03.0f,%02.0f", NUMBER(*o), fmax(o->elevation, 0), o->azimuth, o->c_n0_dbhz);
			if (++n % 4 == 0 || n == all) {
				snprintf(b + at, sizeof(b) - at, ",%d", sys[k].id == 3 ? 7 : 1);        /* the signal: E1 is number 7, the others are 1 */
				nmea(b, utc);
			}
		}
	}
}
/* a subframe or string of a navigation message, for apps */
static void page(void *arg, const struct kg_page *p)
{
	gnss_navigation_message_callback report = g.page;
	GnssNavigationMessage m = { .size = sizeof(m), .status = NAV_MESSAGE_STATUS_PARITY_PASSED, .message_id = p->frame, .submessage_id = p->sub,
				    .data_length = p->len, .data = (uint8_t *)p->data };
	uint8_t system;

	(void)arg;
	if (!report)
		return;
	constellation(p->num, kg_sat(&s.eng.nav, p->num), &system, &m.svid);
	m.type = system == IRNSS ? 0x0703 /* IRN_L1 */ : system == GNSS_CONSTELLATION_SBAS ? 0x0201 /* SBS in the newer interface */ : system == GNSS_CONSTELLATION_GALILEO ? GNSS_NAVIGATION_MESSAGE_TYPE_GAL_I : system == GNSS_CONSTELLATION_GLONASS ? GNSS_NAVIGATION_MESSAGE_TYPE_GLO_L1CA : system == GNSS_CONSTELLATION_BEIDOU ? GNSS_NAVIGATION_MESSAGE_TYPE_BDS_D1 :
		 GNSS_NAVIGATION_MESSAGE_TYPE_GPS_L1CA;         /* QZSS: the type has no name in this old interface, the number of the satellite tells it */
	report(&m);
}
static bool reading(void *a) { (void)a; return g.page != NULL; }
/* the same for the gain of the receiver, in steps; -1: unknown */
struct measurements { GnssData d; double gain; };
static void report_raw(const struct kg_engine *e, gnss_measurement_callback report)
{
	static struct measurements all; /* 10 KB, only this thread */
	static struct { bool on; uint8_t slips; uint32_t breaks; } was[256];    /* by the number of the satellite */
	bool now[256] = { 0 };
	static uint32_t breaks;
	static uint64_t before;
	GnssData *d = &all.d;
	struct kg_raw r[KG_MAXMEAS];
	struct kg_raw_clock c;
	int n = kg_raw(e, &c, r, KG_MAXMEAS < GNSS_MAX_MEASUREMENT ? KG_MAXMEAS : GNSS_MAX_MEASUREMENT);

	if (e->clock < before)          /* the core has started again */
		breaks++;
	before = e->clock;
	memset(&all, 0, sizeof(all));
	all.gain = e->gain;
	d->size = sizeof(all);
	d->measurement_count = n;
	d->clock = (GnssClock){ .size = sizeof(GnssClock), .time_ns = c.ns, .hw_clock_discontinuity_count = breaks };
	if (c.full) {
		d->clock.flags = GNSS_CLOCK_HAS_FULL_BIAS | GNSS_CLOCK_HAS_BIAS | GNSS_CLOCK_HAS_BIAS_UNCERTAINTY | GNSS_CLOCK_HAS_DRIFT |
				GNSS_CLOCK_HAS_DRIFT_UNCERTAINTY | GNSS_CLOCK_HAS_LEAP_SECOND;
		d->clock.full_bias_ns = c.full_bias; d->clock.bias_ns = c.bias; d->clock.bias_uncertainty_ns = c.bias_unc;
		d->clock.drift_nsps = c.drift; d->clock.drift_uncertainty_nsps = c.drift_unc; d->clock.leap_second = c.leap;
	}
	for (int i = 0; i < n; i++) {
		GnssMeasurement *o = &d->measurements[i];

		*o = (GnssMeasurement){ .size = sizeof(*o), .flags = GNSS_MEASUREMENT_HAS_CARRIER_FREQUENCY, .time_offset_ns = r[i].offset, .state = r[i].state,
			.received_sv_time_in_ns = r[i].sent, .received_sv_time_uncertainty_in_ns = (int64_t)ceil(r[i].sent_unc), .c_n0_dbhz = r[i].cn0,
			.pseudorange_rate_mps = r[i].rate, .pseudorange_rate_uncertainty_mps = r[i].rate_unc, .carrier_frequency_hz = r[i].freq };
		for (int k = 0; k < e->nmeas; k++)
			if (e->meas[k].num == r[i].num) {
				constellation(e->meas[k].num, e->meas[k].sat, &o->constellation, &o->svid);
				if (!r[i].phase)
					continue;
				int q = r[i].num & 255;

				o->accumulated_delta_range_m = r[i].range;
				o->accumulated_delta_range_uncertainty_m = r[i].range_unc;
				o->accumulated_delta_range_state = GNSS_ADR_STATE_VALID | 16;   /* 16: AIDL's ADR_STATE_HALF_CYCLE_REPORTED */
				if (!was[q].on || was[q].breaks != breaks)
					o->accumulated_delta_range_state |= GNSS_ADR_STATE_RESET;
				else if (was[q].slips != e->meas[k].slips)
					o->accumulated_delta_range_state |= GNSS_ADR_STATE_CYCLE_SLIP;
				was[q].slips = e->meas[k].slips;
				was[q].breaks = breaks;
				now[q] = true;
			}
	}
	for (int i = 0; i < 256; i++)
		was[i].on = now[i];
	report(d);
}
/* The old interface has no place for these: they follow it, and the size tells that they are there. For the service of the ROM (android/) */
struct location { GpsLocation l; float vertical, speed, bearing; };
static void epoch(void *a, struct kg_session *k)
{
	const struct kg_fix *f = &k->eng.fix;
	GnssSvStatus sv = { .size = sizeof(sv) };
	double t = kg_boottime();
	gtime_t near = kg_time(&k->eng, k->eng.clock);
	double unc;
	const double *p = kg_where(&k->eng, &unc);
	double azel[2 * KG_MAXMEAS], dop[4] = { 0 };
	int nused = 0;

	(void)a;
	for (int i = 0; i < k->eng.nmeas && sv.num_svs < GNSS_MAX_SVS; i++) {
		const struct kg_meas *m = &k->eng.meas[i];
		GnssSvInfo *o = &sv.gnss_sv_list[sv.num_svs++];
		struct kg_view v;

		o->size = sizeof(*o);
		o->c_n0_dbhz = m->cn0;
		constellation(m->num, m->sat, &o->constellation, &o->svid);
		if (m->sat && near.time && kg_orbit(&k->eng.nav, m->sat, near)) {
			o->flags |= GNSS_SV_FLAGS_HAS_EPHEMERIS_DATA;
			if (p && unc < 1e6 && kg_look(&k->eng, m->sat, near, p, &v)) {
				o->elevation = v.el;
				o->azimuth = v.az;
			}
		}
		if (!o->elevation && !o->azimuth && kg_is_sbs(m->num) && p && unc < 1e6) {       /* until its message with the orbit comes: where it is said to stand */
			double az = 0, el = kg_sbas_elevation(kg_sbs_prn(m->num), p, &az);

			if (el < 90) {
				o->elevation = el;
				o->azimuth = az;
			}
		}
		if (m->used) {
			o->flags |= GNSS_SV_FLAGS_USED_IN_FIX;
			if (o->elevation > 0) {
				azel[2 * nused] = o->azimuth * D2R;
				azel[2 * nused++ + 1] = o->elevation * D2R;
			}
		}
	}
	/* Galileo is measured every 5 or 30 s, and stays in the list until the next time */
	{
		static GnssSvInfo gal[36 + SBAS_N + IRN_N];
		static double seen[36 + SBAS_N + IRN_N];

		for (int i = 0; i < sv.num_svs; i++)
			if (sv.gnss_sv_list[i].constellation == GNSS_CONSTELLATION_GALILEO) {
				gal[sv.gnss_sv_list[i].svid - 1] = sv.gnss_sv_list[i];
				seen[sv.gnss_sv_list[i].svid - 1] = t;
			} else if (sv.gnss_sv_list[i].constellation == GNSS_CONSTELLATION_SBAS && kg_sbas_index(sv.gnss_sv_list[i].svid) >= 0) {
				gal[36 + kg_sbas_index(sv.gnss_sv_list[i].svid)] = sv.gnss_sv_list[i];
				seen[36 + kg_sbas_index(sv.gnss_sv_list[i].svid)] = t;
			} else if (sv.gnss_sv_list[i].constellation == IRNSS) {
				gal[36 + SBAS_N + sv.gnss_sv_list[i].svid - 1] = sv.gnss_sv_list[i];
				seen[36 + SBAS_N + sv.gnss_sv_list[i].svid - 1] = t;
			}
		for (int i = 0; i < 36 + SBAS_N + IRN_N && sv.num_svs < GNSS_MAX_SVS; i++)
			if (seen[i] && seen[i] < t && t - seen[i] < 35)
				sv.gnss_sv_list[sv.num_svs++] = gal[i];
	}
	if (g.cb->gnss_sv_status_cb)
		g.cb->gnss_sv_status_cb(&sv);
	gnss_measurement_callback raw = g.raw;
	if (raw && k->eng.nmeas)
		report_raw(&k->eng, raw);

	if (f->valid && (t - reported) * 1000 > g.interval - 500) {
		gtime_t u = gpst2utc(f->time);
		double speed = hypot(f->ve, f->vn), bearing = atan2(f->ve, f->vn) * R2D, ep[6], la = fabs(f->lat), lo = fabs(f->lon);
		int64_t ms = (int64_t)u.time * 1000 + (int64_t)(u.sec * 1000);
		struct location o = { .l = { .size = sizeof(o), .latitude = f->lat, .longitude = f->lon, .altitude = f->alt, .speed = speed,
				  .bearing = bearing < 0 ? bearing + 360 : bearing, .accuracy = f->hacc, .timestamp = ms }, .vertical = f->vacc, .speed = f->sacc };
		GpsLocation *l = &o.l;
		char b[120];
		double pos[3] = { f->lat * D2R, f->lon * D2R, f->alt }, sea = geoidh(pos);      /* sea level above the ellipsoid */

		dops(nused, azel, 0, dop);
		if (!(dop[2] > 0))
			dop[0] = dop[1] = dop[2] = dop[3] = 99.9;
		l->flags = GPS_LOCATION_HAS_LAT_LONG | GPS_LOCATION_HAS_ALTITUDE | GPS_LOCATION_HAS_SPEED | GPS_LOCATION_HAS_ACCURACY |
			   GPS_LOCATION_HAS_VERTICAL_ACCURACY | GPS_LOCATION_HAS_SPEED_ACCURACY;
		if (speed > 0.5) {
			o.bearing = fmin(atan2(f->sacc, speed) * R2D, 180);
			l->flags |= GPS_LOCATION_HAS_BEARING | GPS_LOCATION_HAS_BEARING_ACCURACY;
		}
		reported = t;
		g.cb->location_cb(l);
		time2epoch(u, ep);
		snprintf(b, sizeof(b), "GNGGA,%02.0f%02.0f%05.2f,%02d%08.5f,%c,%03d%08.5f,%c,%d,%02d,%.1f,%.1f,M,%.1f,M,,", ep[3], ep[4], ep[5], (int)la, (la - (int)la) * 60,
			 f->lat < 0 ? 'S' : 'N', (int)lo, (lo - (int)lo) * 60, f->lon < 0 ? 'W' : 'E', f->sbas >= 4 ? 2 : 1, f->used, dop[2], f->alt - sea, sea);
		nmea(b, ms);
		sentences(&sv, dop, ms);
		snprintf(b, sizeof(b), "GNRMC,%02.0f%02.0f%05.2f,A,%02d%08.5f,%c,%03d%08.5f,%c,%.2f,%.1f,%02.0f%02.0f%02.0f,,,A", ep[3], ep[4], ep[5], (int)la, (la - (int)la) * 60,
			 f->lat < 0 ? 'S' : 'N', (int)lo, (lo - (int)lo) * 60, f->lon < 0 ? 'W' : 'E', speed * 1.943844, l->bearing, ep[2], ep[1], fmod(ep[0], 100));
		nmea(b, ms);
	}
	if (t - saved > 60) {
		saved = t;
		save();
	}
}
static void status(GpsStatusValue v)
{
	GpsStatus st = { sizeof(st), v };

	if (g.cb && g.cb->status_cb)
		g.cb->status_cb(&st);
}

/* ---- the thread that owns the core ---- */
static int good_orbits(void)
{
	gtime_t t = now(NULL);
	int n = 0;

	for (int sat = 1; t.time && sat <= MAXSAT; sat++)
		n += kg_orbit(&s.eng.nav, sat, timeadd(t, 1200));
	return n;
}
/* ---- current orbits over the network, if assisted GPS is switched on in Android ---- */
#define SUPL_SERVER "supl.google.com:7275"
#define SUPL_AGAIN  (2 * 3600)          /* s; the satellites change their orbits every two hours */
static struct {
	bool running, ready;            /* under g.lock */
	gtime_t now;
	struct kg_orbits o;
	double next;
	int n, fails;
	char why[80];
} supl;
static void *supl_thread(void *arg)
{
	char helper[PROP_VALUE_MAX] = "";
	int n;

	/*
	 * Android's rules forbid the network to a GNSS service. A ROM that keeps them has a program of its own for this (src/supl-cli.c): init starts
	 * it when vendor.gps.supl becomes 1, and it leaves the orbits as a file, like a download by the system
	 */
	__system_property_get("ro.vendor.gps.supl_service", helper);
	if (helper[0] == '1') {
		n = -1;
		snprintf(supl.why, sizeof(supl.why), "the service for it has not answered");
		unlink(DOWNLOAD);
		__system_property_set("vendor.gps.supl", "0");
		__system_property_set("vendor.gps.supl", "1");
		for (int i = 0; i < 120 && n < 0; i++) {
			usleep(500000);
			if (!access(DOWNLOAD, R_OK))
				n = 0;
		}
	} else {
		n = kg_supl(SUPL_SERVER, supl.now, &supl.o, supl.why, sizeof(supl.why));
	}

	(void)arg;
	pthread_mutex_lock(&g.lock);
	supl.n = n;
	g.download |= !n;
	supl.running = false;
	supl.ready = true;
	pthread_mutex_unlock(&g.lock);
	wake();
	return NULL;
}
static bool fresh_orbits(void)          /* of GPS, neither calculated forward nor about to end; Galileo only comes this way, GLONASS faster than from the sky */
{
	gtime_t t = now(NULL);
	int n = 0, gal = 0, glo = 0;

	for (int i = 0; t.time && i < 36; i++)
		gal += kg_orbit(&s.eng.nav, satno(SYS_GAL, i + 1), timeadd(t, 1800));
	for (int i = 0; t.time && i < MAXPRNGPS; i++) {
		const eph_t *e = &s.eng.nav.nav.eph[satno(SYS_GPS, i + 1) - 1];

		n += e->sat && !s.eng.nav.sigma[e->sat - 1] && fabs(timediff(e->toe, t)) < 7200;
	}
	for (int i = 0; i < NSATGLO; i++)
		glo += s.eng.nav.gbase[i].sat && fabs(timediff(s.eng.nav.gbase[i].toe, t)) < 6 * 3600;
	return n >= 24 && gal >= 16 && glo >= 16;
}
static void supl_step(bool wanted)
{
	pthread_attr_t a;
	pthread_t t;
	bool ready, busy;

	pthread_mutex_lock(&g.lock);
	ready = supl.ready;
	supl.ready = false;
	busy = supl.running;
	pthread_mutex_unlock(&g.lock);
	if (ready && supl.n > 0) {
		LOG("SUPL: %d orbits, %d of them new", supl.n, kg_orbits_merge(&s.eng.nav, &supl.o, now(NULL)));
		supl.fails = 0;
		supl.next = kg_boottime() + SUPL_AGAIN;
	} else if (ready && !supl.n) {          /* in the file: take_changes() reads it */
		supl.fails = 0;
		supl.next = kg_boottime() + SUPL_AGAIN;
	} else if (ready) {
		LOG("SUPL: %s", supl.why);
		supl.next = kg_boottime() + (supl.fails++ < 3 ? 30 : 900);
	}
	if (busy || !wanted || !g.assisted || kg_boottime() < supl.next || !now(NULL).time || fresh_orbits())
		return;
	supl.now = now(NULL);
	supl.running = true;
	pthread_attr_init(&a);
	pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
	if (pthread_create(&t, &a, supl_thread, NULL)) {
		supl.running = false;
		supl.next = kg_boottime() + 900;
	}
	pthread_attr_destroy(&a);
}
static void take_changes(void)
{
	pthread_mutex_lock(&g.lock);
	if (g.unc > 0) {
		kg_set_position(&s.eng, g.lat, g.lon, 100, fmax(g.unc, 200));
		g.unc = 0;
	}
	if (g.forget) {
		if (g.forget & GPS_DELETE_EPHEMERIS) {
			memset(s.eng.nav.nav.eph, 0, MAXSAT * sizeof(eph_t));
			memset(s.eng.nav.nav.geph, 0, NSATGLO * sizeof(geph_t));
			memset(s.eng.nav.base, 0, MAXSAT * sizeof(eph_t));
			memset(s.eng.nav.gbase, 0, NSATGLO * sizeof(geph_t));
			memset(s.eng.nav.gps, 0, sizeof(s.eng.nav.gps));
			memset(s.eng.nav.bds, 0, sizeof(s.eng.nav.bds));
			memset(s.eng.nav.glo_t, 0, sizeof(s.eng.nav.glo_t));
			unlink(ORBITS);
		}
		if (g.forget & GPS_DELETE_POSITION) {
			s.eng.hinted = false;
			unlink(STATE);
		}
		if (g.forget & (GPS_DELETE_POSITION | GPS_DELETE_TIME))
			s.eng.run = false;
		g.forget = 0;
	}
	if (g.download) {
		g.download = false;
		pthread_mutex_unlock(&g.lock);
		LOG("%d new orbits from the download, %d good ones now", kg_orbits_load(&s.eng.nav, DOWNLOAD, now(NULL)), good_orbits());
		unlink(DOWNLOAD);
		return;
	}
	pthread_mutex_unlock(&g.lock);
}
static void run(void *arg)
{
	bool on = false, wanted;
	int fails = 0;

	(void)arg;
	kg_engine_init(&s.eng);
	s.log = log_line;
	s.now = now;
	s.epoch = epoch;
	s.page = page;
	s.reading = reading;
	kg_session_galileo(&s, -1);
	kg_session_osnma(&s, true);
	for (size_t i = 0; !s.fw && i < sizeof(firmware) / sizeof(*firmware); i++)
		if (kg_session_firmware(&s, firmware[i]))
			LOG("firmware %s, %zu bytes", firmware[i], s.fwlen);
	if (!s.fw)
		LOG("no firmware in /vendor/firmware");
	load();
	while (g.alive) {
		uint64_t n;

		while (read(g.wake, &n, 8) > 0)
			;
		take_changes();
		wanted = (g.wanted || g.raw || g.page) && s.fw;
		supl_step(wanted);
		if (wanted && good_orbits() < 20 && g.xtra && g.xtra->download_request_cb && kg_boottime() - last_download > 300) {
			last_download = kg_boottime();
			g.xtra->download_request_cb();
		}
		if (wanted && !on) {
			on = kg_session_start(&s);
			if (on) {
				status(GPS_STATUS_ENGINE_ON);
				status(GPS_STATUS_SESSION_BEGIN);
				reported = 0;
			} else if (++fails > 3) {
				sleep(5);
			}
		} else if (!wanted && on) {
			save();
			kg_session_stop(&s);
			on = false;
			status(GPS_STATUS_SESSION_END);
			status(GPS_STATUS_ENGINE_OFF);
		}
		if (on) {
			if (!kg_session_step(&s, 1000, g.wake)) {
				LOG("starting the core again");
				on = kg_session_start(&s);
			} else {
				fails = 0;
			}
		} else {
			struct timespec w = { 0, 200000000 };

			if (wanted) {
				nanosleep(&w, NULL);
			} else {
				fd_set r;

				FD_ZERO(&r);
				FD_SET(g.wake, &r);
				select(g.wake + 1, &r, NULL, NULL, NULL);
			}
		}
	}
	if (on)
		save();
	kg_session_stop(&s);
	kg_engine_free(&s.eng);
}

/* ---- GpsInterface ---- */
static int hal_init(GpsCallbacks *cb)
{
	static const GnssSystemInfo info = { sizeof(info), 2016 };

	g.cb = cb;
	if (g.alive)
		return 0;
	g.wake = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
	g.alive = true;
	/* no SCHEDULING: then Android stops us after each position if the next one is wanted 10 s later or more, and wakes the device for it. We would go on all the time */
	if (cb->set_capabilities_cb)
		cb->set_capabilities_cb(GPS_CAPABILITY_MSB | GPS_CAPABILITY_ON_DEMAND_TIME | GPS_CAPABILITY_MEASUREMENTS |
				       GPS_CAPABILITY_NAV_MESSAGES);
	if (cb->size >= sizeof(GpsCallbacks) && cb->set_system_info_cb)
		cb->set_system_info_cb(&info);
	g.thread = cb->create_thread_cb("kgnss", run, NULL);
	return g.thread ? 0 : -1;
}
static int hal_start(void) { g.wanted = true; wake(); return 0; }
static int hal_stop(void) { g.wanted = false; wake(); return 0; }
static void hal_cleanup(void)
{
	/* the thread frees everything; init() is not called again before the process ends */
	g.wanted = false;
	wake();
}
static int hal_time(GpsUtcTime utc, int64_t ref, int unc)
{
	(void)unc;
	pthread_mutex_lock(&g.lock);
	g.utc = utc / 1000.0;
	g.utc_at = ref / 1000.0;
	pthread_mutex_unlock(&g.lock);
	wake();
	return 0;
}
static int hal_location(double lat, double lon, float acc)
{
	pthread_mutex_lock(&g.lock);
	g.lat = lat; g.lon = lon; g.unc = acc > 0 ? acc : 5000;
	pthread_mutex_unlock(&g.lock);
	wake();
	return 0;
}
static void hal_delete(GpsAidingData flags)
{
	pthread_mutex_lock(&g.lock);
	g.forget |= flags;
	if (flags & GPS_DELETE_TIME)
		g.utc = 0;
	pthread_mutex_unlock(&g.lock);
	wake();
}
static int hal_mode(GpsPositionMode m, GpsPositionRecurrence r, uint32_t interval, uint32_t acc, uint32_t t)
{
	(void)r; (void)acc; (void)t;
	g.assisted = m == GPS_POSITION_MODE_MS_BASED;   /* Android's switch for assisted GPS */
	g.interval = interval < 1000 ? 1000 : interval;
	return 0;
}

static int xtra_init(GpsXtraCallbacks *cb) { g.xtra = cb; wake(); return 0; }
static int xtra_data(char *data, int len)
{
	FILE *f = fopen(DOWNLOAD, "w");
	bool ok;

	if (!f)
		return -1;
	ok = fwrite(data, 1, len, f) == (size_t)len;
	ok &= !fclose(f);
	pthread_mutex_lock(&g.lock);
	g.download = ok;
	pthread_mutex_unlock(&g.lock);
	wake();
	return ok ? 0 : -1;
}
static const GpsXtraInterface xtra = { sizeof(xtra), xtra_init, xtra_data };
static int raw_init(GpsMeasurementCallbacks *cb)
{
	if (!cb || cb->size < sizeof(*cb) || !cb->gnss_measurement_callback)
		return GPS_MEASUREMENT_ERROR_GENERIC;
	if (g.raw)
		return GPS_MEASUREMENT_ERROR_ALREADY_INIT;
	g.raw = cb->gnss_measurement_callback;
	wake();
	return GPS_MEASUREMENT_OPERATION_SUCCESS;
}
static void raw_close(void) { g.raw = NULL; wake(); }
static const GpsMeasurementInterface raw = { sizeof(raw), raw_init, raw_close };
static int page_init(GpsNavigationMessageCallbacks *cb)
{
	if (!cb || cb->size < sizeof(*cb) || !cb->gnss_navigation_message_callback)
		return GPS_NAVIGATION_MESSAGE_ERROR_GENERIC;
	if (g.page)
		return GPS_NAVIGATION_MESSAGE_ERROR_ALREADY_INIT;
	g.page = cb->gnss_navigation_message_callback;
	wake();
	return GPS_NAVIGATION_MESSAGE_OPERATION_SUCCESS;
}
static void page_close(void) { g.page = NULL; wake(); }
static const GpsNavigationMessageInterface pages = { sizeof(pages), page_init, page_close };
static const void *hal_extension(const char *name)
{
	return !strcmp(name, GPS_XTRA_INTERFACE) ? (const void *)&xtra : !strcmp(name, GPS_MEASUREMENT_INTERFACE) ? (const void *)&raw :
	       !strcmp(name, GPS_NAVIGATION_MESSAGE_INTERFACE) ? &pages : NULL;
}

static const GpsInterface gps = {
	.size = sizeof(gps), .init = hal_init, .start = hal_start, .stop = hal_stop, .cleanup = hal_cleanup, .inject_time = hal_time,
	.inject_location = hal_location, .delete_aiding_data = hal_delete, .set_position_mode = hal_mode, .get_extension = hal_extension,
};
static const GpsInterface *get_interface(struct gps_device_t *d) { (void)d; return &gps; }
static int hal_close(struct hw_device_t *d) { free(d); return 0; }
static int hal_open(const hw_module_t *m, const char *id, hw_device_t **out)
{
	struct gps_device_t *d = calloc(1, sizeof(*d));

	(void)id;
	if (!d)
		return -ENOMEM;
	d->common.tag = HARDWARE_DEVICE_TAG;
	d->common.module = (hw_module_t *)m;
	d->common.close = hal_close;
	d->get_gps_interface = get_interface;
	*out = &d->common;
	return 0;
}
static struct hw_module_methods_t methods = { .open = hal_open };
__attribute__((visibility("default"))) struct hw_module_t HAL_MODULE_INFO_SYM = {
	.tag = HARDWARE_MODULE_TAG, .module_api_version = 1, .hal_api_version = 0, .id = GPS_HARDWARE_MODULE_ID,
	.name = "Open GNSS library for the Samsung K140 core", .author = "ElDavoo", .methods = &methods,
};
