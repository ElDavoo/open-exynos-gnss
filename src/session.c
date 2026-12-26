/* SPDX-License-Identifier: MIT */
/* Runs the core through /dev/gnss_ipc: start, search lists, measurements. See PROTOCOL.md */
#include "session.h"
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include "zones.h"

#define DEVICE "/dev/gnss_ipc"
/* a week that is over for certain (13 December 2026): the era of the GPS weeks begins here, right until 2046. To be raised now and then */
#define KG_WEEK 2449
#define IOC_RESET _IO('K', 0)
#define IOC_LOAD _IO('K', 1)
#define IOC_BCMD _IO('K', 3)
struct load { uint32_t size, offset; uint64_t data; };
struct bcmd { uint16_t flags, cmd; uint32_t p1, p2, ret; };

double kg_boottime(void)
{
	struct timespec t;

	clock_gettime(CLOCK_BOOTTIME, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}
static void say(struct kg_session *s, const char *f, ...)
{
	char b[300];
	va_list a;

	va_start(a, f);
	vsnprintf(b, sizeof(b), f, a);
	va_end(a);
	if (s->log)
		s->log(s->arg, b);
}

bool kg_session_firmware(struct kg_session *s, const char *path)
{
	FILE *f = fopen(path, "rb");

	if (!f)
		return false;
	free(s->fw);
	s->fw = malloc(1 << 20);
	s->fwlen = fread(s->fw, 1, 1 << 20, f);
	s->eng.nav.ours = memmem(s->fw, s->fwlen, "open-exynos-gnss", 16) != NULL;
	fclose(f);
	return s->fwlen > 0x204;
}

static bool command(struct kg_session *s, uint16_t flags, uint16_t cmd, uint32_t p1, uint32_t p2, uint32_t *ret)
{
	struct bcmd b = { flags, cmd, p1, p2, 0 };

	if (ioctl(s->fd, IOC_BCMD, &b)) {
		say(s, "command %#x: %s", cmd, strerror(errno));
		return false;
	}
	if (ret)
		*ret = b.ret;
	return true;
}
static bool send_message(struct kg_session *s, uint16_t mid, const void *d, size_t n)
{
	uint8_t b[4096];
	size_t len = kg_frame(b, sizeof(b), mid, d, n);

	for (int i = 0; len && i < 5; i++) {
		if (write(s->fd, b, len) == (ssize_t)len)
			return true;
		usleep(10000);
	}
	say(s, "message %#x not sent: %s", mid, strerror(errno));
	return false;
}

bool kg_session_raw(struct kg_session *s, uint16_t mid, const void *d, size_t n)
{
	return send_message(s, mid, d, n);
}

bool kg_session_start(struct kg_session *s)
{
	struct load l = { s->fwlen, 0, (uintptr_t)s->fw };
	uint32_t id = 0;

	s->ready = s->rough = s->again = false;
	s->ps.len = s->ps.done = 0;
	s->seq = 0;
	s->sent = s->corrected = 0;
	if (s->eng.run) {
		double p[3];

		s->eng.coff = s->eng.x[X_D] / CLIGHT;
		s->eng.cunc = 800;              /* the crystal follows the temperature */
		if (s->eng.fix.hacc > 0 && s->eng.fix.hacc < 1000) {    /* the position stays known, too */
			ecef2pos(s->eng.x, p);
			kg_set_position(&s->eng, p[0] * R2D, p[1] * R2D, p[2], 1000);
		}
	}
	s->eng.run = false;
	s->eng.g0.time = 0;
	s->eng.tunc = 1e9;
	s->eng.guess_unc = 0;
	if (s->fd < 0 && (s->fd = open(DEVICE, O_RDWR | O_CLOEXEC)) < 0) {
		say(s, "%s: %s", DEVICE, strerror(errno));
		return false;
	}
	kg_record(s, 4, NULL, 0);
	ioctl(s->fd, IOC_RESET, 0);
	usleep(s->lost_clock ? 1500000 : 30000);        /* the crystal needs a pause then */
	s->lost_clock = false;
	for (uint8_t b[4096]; read(s->fd, b, sizeof(b)) > 0;)
		;
	if (!command(s, 0, 0x21, 0, 0, NULL) || !command(s, 0, 0x22, 0, 0, &id))
		return false;
	if (id != 0x03440411)
		say(s, "unknown chip %#x", id);
	if (ioctl(s->fd, IOC_LOAD, &l)) {
		say(s, "firmware: %s", strerror(errno));
		return false;
	}
	if (!command(s, 4, 1, 0x50000000, s->fwlen, NULL))
		return false;
	s->started = s->heard = kg_boottime();
	return send_message(s, 0x2b, "\3\0\0\0\1\0\1", 7);
}

void kg_session_stop(struct kg_session *s)
{
	if (s->fd >= 0) {
		double t = kg_boottime();

		/* our firmware turns the radio part and the crystal off itself; it looks for messages once per second */
		s->over = false;
		if (s->ours && s->ready && !s->again && send_message(s, 0x50, "\x08\0\0\0\0\0\0\0", 8))
			while (!s->over && kg_boottime() - t < 1.3 && kg_session_step(s, 50, -1))
				;
		usleep(s->over ? 5000 : 0);
		ioctl(s->fd, IOC_RESET, 0);
		close(s->fd);
	}
	s->fd = -1;
	s->ready = false;
}

static uint64_t clock_now(const struct kg_session *s)
{
	return s->clock + (uint64_t)((kg_boottime() - s->at) * KG_TICK);
}
void kg_session_list(struct kg_session *s)
{
	uint8_t b[3200];
	size_t n = kg_list(&s->eng, clock_now(s), ++s->seq, b, sizeof(b));

	send_message(s, 0x13, b, n);
	if (s->ours) {                          /* our own firmware also wants to know how well our position is known, in m */
		double unc;
		bool some = kg_where(&s->eng, &unc);
		uint32_t m = !some ? 20000000 : s->eng.run ? 50 + 3 * fmin(s->eng.fix.hacc, 5000) : fmin(unc, 2e7);
		float worst = 0;                /* errors of the orbits shift the satellites like a wrong position */

		for (int i = 0; i < MAXSAT; i++)
			if (s->eng.nav.sigma[i] > worst)
				worst = s->eng.nav.sigma[i];
		if (s->clock && kg_time(&s->eng, clock_now(s)).time)
			for (int i = 0; i < MAXSAT; i++) {      /* not calculated yet: 1.2 km after a day, 6 km after three */
				const eph_t *o = &s->eng.nav.nav.eph[i];
				double days = o->sat ? fabs(timediff(o->toe, kg_time(&s->eng, clock_now(s)))) / 86400 : 0;

				if (days > 0.2 && days < 14 && 1200 * pow(days, 1.5) > worst && !s->eng.nav.sigma[i])
					worst = 1200 * pow(days, 1.5);
			}
		m = fmin(hypot(m, worst), 2e7);
		uint8_t w[12] = { 12, 0, 0, 0, m, m >> 8, m >> 16, m >> 24, s->eng.run };

		send_message(s, 0x54, w, sizeof(w));
	}
	s->sent = kg_boottime();
}
static void rough_time(struct kg_session *s)
{
	gtime_t t = { 0 };

	if (s->eng.run || !s->now || !s->clock || s->right_week)
		return;
	t = s->now(s->arg);
	if (t.time) {
		kg_set_time(&s->eng, clock_now(s), t);
		s->rough = true;
	}
}

static void message(struct kg_session *s, const struct kg_msg *m)
{
	double now = kg_boottime();

	switch (m->mid) {
	case 0x34:
		if (m->len >= 20) {
			uint64_t c;

			memcpy(&c, m->data + 12, 8);
			s->clock = c;
			s->at = now;
		}
		break;
	case 0x3e:
		if (s->chat && m->len > 16)
			say(s, "core: %.*s", (int)strnlen((const char *)m->data + 16, m->len - 16), m->data + 16);
		break;
	case 0x4d:
		if (m->len < 4)
			break;
		say(s, "firmware %.*s", (int)(m->len - 4), m->data + 4);
		s->ours = m->len > 16 && !memcmp(m->data + 4, "open-exynos", 11);
		break;
	case 0x50:                              /* only our own firmware: the answer to the same message */
		s->over = true;
		break;
	case 0x4e:
		if (!s->ready) {
			s->ready = true;
			kg_session_list(s);
			rough_time(s);
			kg_session_list(s);
		}
		break;
	case 0x4f:                              /* only our own firmware: it has lost its clock */
		say(s, "the core has lost its clock");
		s->again = s->lost_clock = true;
		break;
	case 0x51: {
		struct kg_page page;
		char id[16];
		gtime_t t = kg_time(&s->eng, s->eng.clock ? s->eng.clock : clock_now(s));
		int sat, week = kg_week(m->data, m->len, KG_WEEK), have = -1;

		if (s->page && kg_page(&s->eng.nav, m->data, m->len, &page))
			s->page(s->arg, &page);
		if (t.time)
			time2gpst(t, &have);
		if (week >= 0 && week == s->week && abs(week - have) > 1) {     /* twice the same: the system's clock is wrong, or there is none */
			say(s, "the satellites say week %d", week);
			s->right_week = true;
			t = gpst2time(week, 302400);
			if (!s->eng.run)
				kg_set_time(&s->eng, clock_now(s), t);  /* the time of the week follows from the next measurement */
		}
		if (week >= 0)
			s->week = week;
		if (!t.time)
			break;
		sat = kg_nav_message(&s->eng.nav, m->data, m->len, t);
		if (sat) {
			satno2id(sat, id);
			say(s, "orbit of %s", id);
		}
		break;
	}
	case 0x49: {
		bool ran = s->eng.run;

		if (m->len >= 12) {
			memcpy(&s->clock, m->data + 4, 8);
			s->at = now;
		}
		if (!s->rough)
			rough_time(s);
		kg_engine_epoch(&s->eng, m->data, m->len);
		if (ran && !s->eng.run) {
			/* the core has taken over our wrong time and marks it as confirmed: only a restart cleans that */
			say(s, "the position does not fit any more, starting again");
			s->again = true;
		}
		if (s->epoch)
			s->epoch(s->arg, s);
		if (s->eng.run && s->eng.fix.valid) {   /* the clock error, as the core asks for */
			uint8_t b[16] = { 16 };
			uint32_t f = (uint32_t)(KG_IF + s->eng.fix.drift * FREQL1 + 0.5);

			memcpy(b + 4, &s->eng.clock, 8);
			memcpy(b + 12, &f, 4);
			send_message(s, 0x12, b, 15);
		}
		if (s->eng.run != ran || now - s->sent > 0.5)
			kg_session_list(s);
		break;
	}
	}
}

/* the format of the recordings: 16 bytes (type in byte 2: 0 from the core, 4 reset, 7 start: GPS time, position hint and its uncertainty; length; ns), data */
void kg_record(struct kg_session *s, int type, const void *d, size_t n)
{
	uint8_t h[16] = { 0, 0, type, 0, n, n >> 8, n >> 16, n >> 24 };
	uint64_t ns = kg_boottime() * 1e9;

	if (!s->record)
		return;
	memcpy(h + 8, &ns, 8);
	fwrite(h, 1, 16, s->record);
	fwrite(d, 1, n, s->record);
}
bool kg_session_step(struct kg_session *s, int timeout_ms, int wake)
{
	struct pollfd p[2] = { { .fd = s->fd, .events = POLLIN }, { .fd = wake, .events = POLLIN } };
	double t;

	if (poll(p, wake >= 0 ? 2 : 1, timeout_ms) < 0 && errno != EINTR)
		return false;
	if (p[0].revents & (POLLERR | POLLHUP))
		return false;
	if (p[0].revents & POLLIN) {
		uint8_t b[4096];
		ssize_t n;

		while ((n = read(s->fd, b, sizeof(b))) > 0) {
			struct kg_msg m;

			s->heard = kg_boottime();
			kg_record(s, 0, b, n);
			kg_push(&s->ps, b, n);
			while (kg_next(&s->ps, &m)) {
				if (m.mid == 0x3d && !s->ready && m.len == 13)
					send_message(s, 0x07, "\1\0\x84\xff", 4);
				message(s, &m);
			}
		}
	}
	t = kg_boottime();
	if (t - s->predicted > 0.01) {          /* old orbits, one after the other: some 0.1 s each */
		double unc;
		const double *pos = kg_where(&s->eng, &unc);
		int sat = kg_predict_step(&s->eng.nav, s->clock ? kg_time(&s->eng, clock_now(s)) : (gtime_t){ 0 }, pos);

		s->predicted = kg_boottime() + (sat ? 0 : 10);
	}
	if (s->again)
		return false;
	if (t - s->heard > (s->ready ? 10 : 3)) {
		say(s, "the core is silent");
		return false;
	}
	return true;
}

/* ---- orbits: RINEX, the usual exchange format, so public files work too ---- */
bool kg_orbits_save(const struct kg_nav *n, const char *path)
{
	char tmp[300];
	rnxopt_t o = { 0 };
	FILE *f;

	snprintf(tmp, sizeof(tmp), "%s.new", path);
	f = fopen(tmp, "w");
	if (!f)
		return false;
	o.rnxver = 304;
	o.navsys = SYS_GPS | SYS_GLO | SYS_CMP | SYS_QZS;
	strcpy(o.prog, "kgnss");
	outrnxnavh(f, &o, &n->nav);
	for (int i = 0; i < n->nav.n; i++)
		if (n->base[i].sat)             /* not the calculated ones: errors would add up */
			outrnxnavb(f, &o, &n->base[i]);
	for (int i = 0; i < n->nav.ng; i++)
		if (n->gbase[i].sat)
			outrnxgnavb(f, &o, &n->gbase[i]);
	if (fclose(f))
		return false;
	return !rename(tmp, path);
}

/* The almanac of GPS in the YUMA format, as the US Coast Guard publishes it: good to some km for weeks. Only to find satellites, and only if nothing better is known */
static int almanac_load(struct kg_nav *n, FILE *f, gtime_t now)
{
	static const char *const name[] = { "ID", "Health", "Ecc", "Time of", "Orbital", "Rate", "SQRT", "Right", "Argument", "Mean", "Af0", "Af1", "week" };
	double v[13] = { 0 };
	char line[200];
	int used = 0, week;

	time2gpst(now, &week);
	while (fgets(line, sizeof(line), f)) {
		const char *c = strchr(line, ':');

		for (int i = 0; c && i < 13; i++)
			if (!strncmp(line, name[i], strlen(name[i])))
				v[i] = atof(c + 1);
		if (c && !strncmp(line, "week", 4)) {
			int sat = satno(SYS_GPS, (int)v[0]), w = (int)v[12] + (week - (int)v[12] + 512) / 1024 * 1024;
			eph_t e = { 0 }, *o;

			if (!sat || v[1] || v[6] < 5000 || v[2] > 0.1)
				continue;
			o = &n->nav.eph[sat - 1];
			e.sat = sat;
			e.week = w;
			e.toes = v[3];
			e.toe = e.toc = e.ttr = gpst2time(w, v[3]);
			e.e = v[2];
			e.i0 = v[4];
			e.OMGd = v[5];
			e.A = v[6] * v[6];
			e.OMG0 = v[7];
			e.omg = v[8];
			e.M0 = v[9];
			e.f0 = v[10];
			e.f1 = v[11];
			e.iode = -2;
			if (fabs(timediff(e.toe, now)) > 60 * 86400 || (o->sat && !(n->sigma[sat - 1] >= 1000) && fabs(timediff(o->toe, now)) < 10 * 86400))
				continue;
			*o = e;
			memset(&n->base[sat - 1], 0, sizeof(eph_t));
			n->sigma[sat - 1] = 3000;
			used++;
		}
	}
	return used;
}
int kg_orbits_merge(struct kg_nav *n, const eph_t *eph, int count, const double *ion, gtime_t now)
{
	int used = 0;

	for (int i = 0; i < count; i++) {
		eph_t *o = &n->nav.eph[eph[i].sat - 1];

		if (fabs(timediff(eph[i].toe, now)) > 86400 || (o->sat && !n->sigma[eph[i].sat - 1] && timediff(o->toe, eph[i].toe) >= 0))
			continue;               /* what the satellite itself has sent, and is as new, stays */
		*o = eph[i];
		kg_orbit_new(n, o->sat);
		used++;
	}
	if (norm(ion, 8) > 0)
		memcpy(n->nav.ion_gps, ion, sizeof(n->nav.ion_gps));
	return used;
}
int kg_orbits_load(struct kg_nav *n, const char *path, gtime_t now)
{
	nav_t *all = calloc(1, sizeof(*all));
	int used = 0;

	if (!all)
		return 0;
	{
		FILE *f = fopen(path, "r");
		char head[4] = "";

		if (f && fread(head, 1, 4, f) == 4 && !memcmp(head, "****", 4)) {
			rewind(f);
			used = almanac_load(n, f, now);
			fclose(f);
			free(all);
			return used;
		}
		if (f)
			fclose(f);
	}
	readrnx(path, 1, "", NULL, all, NULL);
	for (int i = 0; i < all->n; i++) {
		int sys = satsys(all->eph[i].sat, NULL);
		eph_t *o = &n->nav.eph[all->eph[i].sat - 1];

		if ((sys & (SYS_GPS | SYS_CMP | SYS_QZS)) && fabs(timediff(all->eph[i].toe, now)) < 14 * 86400 && /* old ones are the start for predict.c */
		    (!o->sat || fabs(timediff(all->eph[i].toe, now)) < fabs(timediff(o->toe, now)))) {
			used += !o->sat;
			*o = all->eph[i];
			kg_orbit_new(n, o->sat);
		}
	}
	for (int i = 0; i < all->ng; i++) {
		int prn;
		geph_t *o;

		satsys(all->geph[i].sat, &prn);
		o = &n->nav.geph[prn - 1];
		if (fabs(timediff(all->geph[i].toe, now)) < 4 * 86400 &&
		    (!o->sat || fabs(timediff(all->geph[i].toe, now)) < fabs(timediff(o->toe, now)))) {
			used += !o->sat;
			*o = all->geph[i];
			kg_orbit_new(n, o->sat);
		}
	}
	if (norm(all->ion_gps, 8) > 0)
		memcpy(n->nav.ion_gps, all->ion_gps, sizeof(all->ion_gps));
	freenav(all, 0xff);
	free(all);
	return used;
}

bool kg_hint_zone(struct kg_engine *e, const char *zone)
{
	for (size_t i = 0; zone && i < sizeof(zones) / sizeof(*zones); i++)
		if (!strcmp(zones[i].name, zone)) {
			kg_set_position(e, zones[i].lat, zones[i].lon, 100, 800e3);
			return true;
		}
	return false;
}
