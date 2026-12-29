/* SPDX-License-Identifier: MIT */
/* Runs the core through /dev/gnss_ipc: start, search lists, measurements. See PROTOCOL.md */
#include "session.h"
#include "gal.h"
#include "supl.h"
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#include "zones.h"

/* The driver that hands out the vendor's interface, and the one of the kernel's GNSS subsystem, which boots the core itself */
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

/* /dev/gnssN of the core, by the protocol the kernel says it speaks */
static bool subsystem_device(char path[32])
{
	for (int i = 0; i < 8; i++) {
		char sys[48], type[8] = "";
		FILE *f;

		snprintf(sys, sizeof(sys), "/sys/class/gnss/gnss%d/type", i);
		if (!(f = fopen(sys, "re")))
			continue;
		if (fgets(type, sizeof(type), f) && !strncmp(type, "BETP", 4)) {
			fclose(f);
			snprintf(path, 32, "/dev/gnss%d", i);
			return true;
		}
		fclose(f);
	}
	return false;
}

static bool boot(struct kg_session *s)
{
	struct load l = { s->fwlen, 0, (uintptr_t)s->fw };
	uint32_t id = 0;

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
	return command(s, 4, 1, 0x50000000, s->fwlen, NULL);
}

static void raw_stop(struct kg_session *s);
bool kg_session_start(struct kg_session *s)
{
	raw_stop(s);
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
	if (s->gnss && s->fd >= 0) {            /* closing turns the core off, opening boots it */
		close(s->fd);
		s->fd = -1;
	}
	if (s->fd < 0) {
		char path[32];

		s->gnss = access(DEVICE, F_OK) && subsystem_device(path);
		if (s->gnss) {
			usleep(s->lost_clock ? 1500000 : 30000);        /* the crystal needs a pause then */
			s->lost_clock = false;
		}
		if ((s->fd = open(s->gnss ? path : DEVICE, O_RDWR | O_CLOEXEC | (s->gnss ? O_NONBLOCK : 0))) < 0) {
			say(s, "%s: %s", s->gnss ? path : DEVICE, strerror(errno));
			return false;
		}
	}
	kg_record(s, 4, NULL, 0);
	if (!s->gnss && !boot(s))
		return false;
	s->started = s->heard = kg_boottime();
	return send_message(s, 0x2b, "\3\0\0\0\1\0\1", 7);
}

static void raw_stop(struct kg_session *s);
void kg_session_stop(struct kg_session *s)
{
	raw_stop(s);
	if (s->fd >= 0) {
		double t = kg_boottime();

		/* our firmware turns the radio part and the crystal off itself; it looks for messages once per second */
		s->over = false;
		if (s->ours && s->ready && !s->again && send_message(s, 0x50, "\x08\0\0\0\0\0\0\0", 8))
			while (!s->over && kg_boottime() - t < 1.3 && kg_session_step(s, 50, -1))
				;
		usleep(s->over ? 5000 : 0);
		if (!s->gnss)                   /* the subsystem driver turns the core off when closed */
			ioctl(s->fd, IOC_RESET, 0);
		close(s->fd);
	}
	s->fd = -1;
	s->ready = false;
}

/* ---- Galileo ---- */
#define IOC_READ _IO('K', 4)
enum { RAW_HEAD = 0xff000, RAW_RING = 0x100000, RAW_BLOCKS = 1024, RAW_WANT = 4900, RAW_TENTHS = 10, RAW_SIZE = 1 << 23 };
#define RAW_LATE 2                      /* tick: against the core's own measurements of GPS satellites (sdr/late.py of the firmware) */

static bool shared_read(int fd, uint32_t at, void *to, uint32_t n)
{
	struct load l = { n, at, (uintptr_t)to };

	return !ioctl(fd, IOC_READ, &l);
}
static double cpu_time(void)
{
	struct timespec t;

	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}
/* SBAS in the same samples. The search takes a second or more, so nobody waits for it: geo_prepare() copies the samples while the job is done, geo_search() runs after it, geo_take() is for the thread
 * of the session. First those that were there before, then another one: mostly one that should be above the horizon. They are moved sometimes, so the others get a turn, too */
enum { GEO_IDLE, GEO_READY, GEO_DONE, GEO_ALL = SBAS_N + IRN_N };
static int geo_id(int i) { return i < SBAS_N ? kg_sbas_prn(i) : KG_IRN + 1 + i - SBAS_N; }
static int geo_index(int id) { return id > KG_IRN ? id - KG_IRN - 1 + SBAS_N : kg_sbas_index(id); }
static const char *geo_name(int id, char b[12]) { snprintf(b, 12, id > KG_IRN ? "I%02d" : "S%d", id > KG_IRN ? id - KG_IRN : id); return b; }
/* how much a satellite moves, Hz. NavIC: from its orbit; L1S: from that of the same satellite on L1 C/A, 194 for 184. False: not known */
static bool geo_moves(const struct kg_galileo *r, int id, const double *p, double *hz)
{
	int sat = id > KG_IRN ? satno(SYS_IRN, id - KG_IRN) : kg_is_l1s(id) ? satno(SYS_QZS, id + 10) : 0;
	gtime_t t = kg_time(&r->eng, r->eng.clock);
	struct kg_view v;

	*hz = 0;
	if (!sat || !t.time || !kg_orbit(&r->eng.nav, sat, t) || !kg_look(&r->eng, sat, t, p, &v))
		return false;
	*hz = -v.freq;                  /* the spectrum is mirrored */
	return true;
}
static void geo_prepare(struct kg_galileo *r, const uint8_t *ring, uint64_t mask, uint64_t end, uint64_t first)
{
	const uint64_t want = (uint64_t)(KG_TICK / 4 * 1.004);
	double unc, now = kg_boottime();
	const double *p = kg_where(&r->eng, &unc);
	struct kg_geo_search *g = &r->search;
	int next = -1;
	bool any = false, irn = false;
	double hz = 0;

	if (__atomic_load_n(&g->state, __ATOMIC_ACQUIRE) != GEO_IDLE || !p || !r->eng.run || end < want)
		return;
	g->n = 0;
	for (int i = 0; i < GEO_ALL; i++) {
		any |= i < SBAS_N && r->geo[i].sure && now - r->geo[i].seen < 600;
		if (r->geo[i].seen && now - r->geo[i].seen < 100 && !(r->follow && kg_follow_has(r->follow, geo_id(i))) && g->n < 3) {
			g->prn[g->n] = geo_id(i);
			g->steps[g->n] = 1;
			g->freq[g->n++] = r->geo[i].freq;
		}
	}
	/* all were tried and nothing is there: only seldom, for the battery */
	if (g->rounds < 2 || any || r->jobs % 6 == 0) {
		if (g->turn++ % 5 == 4) {
			next = g->other++ % SBAS_N;
		} else {
			for (int k = 0; k < SBAS_N && next < 0; k++) {
				int i = g->likely++ % SBAS_N;
				double el = kg_sbas_elevation(kg_sbas_prn(i), p, NULL);

				if (i == SBAS_N - 1)
					g->rounds++;
				if (el > 0 && el < 90)
					next = i;
			}
		}
		for (int k = 0; k < g->n && next >= 0; k++)
			if (g->prn[k] == kg_sbas_prn(next))
				next = -1;
		if (next >= 0 && !(r->follow && kg_follow_has(r->follow, kg_sbas_prn(next)))) {
			g->prn[g->n] = kg_sbas_prn(next);
			g->freq[g->n] = r->eng.x[X_D] / CLIGHT * FREQL1;
			g->steps[g->n] = kg_is_l1s(g->prn[g->n]) && !geo_moves(r, g->prn[g->n], p, &hz) ? 13 : 3;
			g->freq[g->n++] += hz;
		}
	}
	/* NavIC: one every five minutes, because it takes long, and after all of them were tried twice an hour. Its satellites stand or move between 32 and 132 degrees east */
	for (int i = SBAS_N; i < GEO_ALL; i++)
		irn |= r->geo[i].sure;
	if (!r->jobs || now - g->irn_tried > (irn || g->irn <= IRN_N ? 300 : 1800)) {
		double llh[3], turn;

		ecef2pos(p, llh);
		turn = fmod(llh[1] * R2D - 82 + 540, 360) - 180;
#if defined(KG_FAKE_SBAS) && KG_FAKE_SBAS > 300
		if (!r->jobs || !r->geo[geo_index(KG_FAKE_SBAS)].sure)
			g->irn = KG_FAKE_SBAS - 301;
#endif
		if (fabs(turn) < 122 && g->n < 4) {
			/* NVS-01, number 10, is the one that is known to send on L1, and stood above 129.6 degrees east in 2025: every second time, where it can be seen */
			bool first = fabs(fmod(llh[1] * R2D - 129.6 + 540, 360) - 180) < 80;
			int id = KG_IRN + (!first ? 1 + g->irn % IRN_N : g->irn & 1 ? 1 + g->irn / 2 % IRN_N : 10);
			bool known = geo_moves(r, id, p, &hz);

			if (!(r->follow && kg_follow_has(r->follow, id)) && !(r->geo[geo_index(id)].seen && now - r->geo[geo_index(id)].seen < 100)) {
				g->prn[g->n] = id;
				g->steps[g->n] = known ? 1 : 800;
				g->freq[g->n++] = r->eng.x[X_D] / CLIGHT * FREQL1 + hz;
				g->irn_tried = now;
			}
			g->irn++;
		}
	}
	if (!g->n || (!g->raw && !(g->raw = malloc(want))))
		return;
	for (uint64_t at = end - want, k = 0; k < want; ) {     /* around the end of the ring */
		uint64_t from = (at + k) & mask, len = want - k < mask + 1 - from ? want - k : mask + 1 - from;

		memcpy(g->raw + k, ring + from, len);
		k += len;
	}
	g->end = want;
	g->first = first + 4 * (end - want);
	g->time = now;
	g->state = GEO_READY;           /* the same thread goes on */
}
static void geo_search(struct kg_galileo *r)
{
	struct kg_geo_search *g = &r->search;
	double c0 = cpu_time();

	if (g->state != GEO_READY)
		return;
	for (int k = 0; k < g->n && !r->stop; k++)
		if (g->prn[k] > KG_IRN) {
			struct kg_irn_hit h;

			/* half a second first, all of it if it is known where */
			g->found[k] = kg_irn_find(g->raw, ~0ull, g->end, g->steps[k] > 1 ? 60 : 98, g->prn[k] - KG_IRN, g->freq[k], g->steps[k] > 1 ? g->steps[k] : 50, &h);
			g->hit[k] = (struct kg_sbas_hit){ h.sigma, h.cn0, h.tick, h.freq };
		} else
			g->found[k] = kg_sbas_find(g->raw, ~0ull, g->end, 1000, g->prn[k], g->freq[k], g->steps[k], &g->hit[k]);
	g->cpu += cpu_time() - c0;
	__atomic_store_n(&g->state, r->stop ? GEO_IDLE : GEO_DONE, __ATOMIC_RELEASE);
}
static void geo_take(struct kg_session *s)
{
	struct kg_galileo *r = &s->raw;
	struct kg_geo_search *g = &r->search;
	char b[100] = "";
	int o = 0;

	if (__atomic_load_n(&g->state, __ATOMIC_ACQUIRE) != GEO_DONE)
		return;
	for (int k = 0; k < g->n; k++) {
		const struct kg_sbas_hit *h = &g->hit[k];
		int i = geo_index(g->prn[k]);
		bool irn = g->prn[k] > KG_IRN;
		double len = KG_TICK * (irn ? 1e-2 : 1e-3) * (1 + h->freq / FREQL1), age, d;
		char name[12];
		uint64_t c = g->first + (uint64_t)floor(h->tick);

		if (!g->found[k])
			continue;
		if (r->geo[i].seen) {           /* the code of a GPS satellite can look a little like this one, but moves on */
			d = (double)(c - r->geo[i].clock) / len;
			age = g->time - r->geo[i].seen;
			r->geo[i].sure = age < 300 && fabs(d - floor(d + 0.5)) * (irn ? 10230 : 1023) < 3 + 0.08 * age;
		}
		r->geo[i].seen = g->time;
		r->geo[i].clock = c;
		r->geo[i].part = h->tick - floor(h->tick);
		r->geo[i].freq = h->freq;
		r->geo[i].cn0 = h->cn0;
		r->geo[i].fresh = true;
		if (o < (int)sizeof(b) - 20)
			o += snprintf(b + o, sizeof(b) - o, " %s %.1f%s", geo_name(g->prn[k], name), h->cn0, r->geo[i].sure ? "" : "?");
		if (s->follow && r->geo[i].sure && h->cn0 > 23) {
			/* the search took a while, and the samples of then may be gone: some whole periods later */
			age = floor((kg_boottime() - g->time) * (irn ? 100 : 1000)) * len;
			d = h->tick + age;
			kg_follow_geo(s->follow, g->prn[k], g->first + (uint64_t)floor(d), d - floor(d), h->freq);
		}
	}
	g->searches += g->n;
	if (o || g->turn % 20 == 0)
		say(s, "SBAS:%s; %u searches so far, %.1f s of a processor each", o ? b : " none", g->searches, g->cpu / g->searches);
	g->state = GEO_IDLE;
}
static void raw_found(struct kg_galileo *r, const uint8_t *ring, uint64_t mask, uint64_t end, uint64_t first, double c0, int late)
{
	int n = kg_gal_measure(&r->eng, ring, mask, end, RAW_TENTHS, first, r->found, sizeof(r->found)), o;

	r->took = cpu_time() - c0;
	o = snprintf(r->text, sizeof(r->text), "Galileo: %d in %.2f s (%d):", n, r->took, late);
	for (int i = 1; i <= 36 && o < (int)sizeof(r->text) - 30; i++) {
		double cn0, z = kg_gal_strength(i, &cn0);

		if (z > 5)
			o += snprintf(r->text + o, sizeof(r->text) - o, " E%02d %.0f", i, cn0);
	}
	r->fresh = n > 0;
	geo_prepare(r, ring, mask, end, first);
}
/* the same out of the endless stream; what is found there can be followed */
static void raw_follow(struct kg_galileo *r)
{
	uint64_t mask, end, first;
	double c0 = cpu_time();
	const uint8_t *ring = kg_follow_ring(r->follow, &mask, &end, &first);

	r->text[0] = 0;
	if (!ring)
		return;
	memset(r->found, 0, sizeof(r->found));
	raw_found(r, ring, mask, end, first, c0, 0);
	for (int i = 0; i < r->found[12]; i++) {
		const uint8_t *m = r->found + 16 + 116 * i;
		uint64_t now = first + 4 * end, c = 0;
		uint32_t f = 0, t = 0;

		for (int k = 0; k < 4; k++) {
			c |= (uint64_t)m[4 + k] << 8 * k;
			f |= (uint32_t)m[0x18 + k] << 8 * k;
			t |= (uint32_t)m[0x20 + k] << 8 * k;
		}
		c = now - (uint32_t)((uint32_t)now - (uint32_t)c);
		kg_follow_add(r->follow, m[0] - 83, c, m[8] / 128.0, (int32_t)f * KG_NCO - KG_IF, t * 20LL + m[0x1e], (m[0x42] | m[0x43] << 8) * 0.1);
	}
	r->jobs++;
}
static void raw_job(struct kg_galileo *r)
{
	uint32_t h[8] = { 0 }, at = 0;
	double t0 = kg_boottime(), c0 = cpu_time();
	uint64_t seen, first;

	r->text[0] = 0;
	/* the firmware reads its messages once per second */
	while (!shared_read(r->fd, RAW_HEAD, h, sizeof(h)) || h[0] != 0x57415247 || h[7] != RAW_WANT) {
		if (r->stop || kg_boottime() - t0 > 2.5) {
			snprintf(r->text, sizeof(r->text), "no raw samples");
			return;
		}
		usleep(20000);
	}
	while (at < RAW_WANT) {
		if (r->stop || kg_boottime() - t0 > 6 || !shared_read(r->fd, RAW_HEAD, h, sizeof(h)) || h[0] != 0x57415247 || h[3] || h[1] - at > RAW_BLOCKS - 16) {
			r->lost++;
			snprintf(r->text, sizeof(r->text), "raw samples lost: %u of %u, %u behind", at, h[1], h[2]);
			return;
		}
		while (at != h[1]) {
			uint32_t f = at % RAW_BLOCKS, k = h[1] - at < RAW_BLOCKS - f ? h[1] - at : RAW_BLOCKS - f;

			if (!shared_read(r->fd, RAW_RING + f * 1024, r->ring + at * 1024, k * 1024))
				return;
			at += k;
		}
		usleep(40000);
	}
	/* A block begins at a multiple of 2048 ticks of the core's clock; the change was seen near that */
	seen = (h[4] | (uint64_t)h[5] << 32) >> 7;
	first = (seen + 1024) / 2048 * 2048 + RAW_LATE;
	if (getenv("KG_RAW")) {                          /* research: sdr/late.py in the repository of the firmware */
		char name[300];
		FILE *f;

		snprintf(name, sizeof(name), "%s.%u", getenv("KG_RAW"), r->jobs);
		f = fopen(name, "wb");
		if (f) {
			fprintf(f, "%llu %llu", (unsigned long long)first, (unsigned long long)r->eng.clock);
			for (int i = 0; i < r->eng.nmeas; i++)
				fprintf(f, " %d,%.9f,%.3f,%.1f", r->eng.meas[i].num, r->eng.meas[i].trx, r->eng.meas[i].freq, r->eng.meas[i].cn0);
			fprintf(f, "\n");
			fwrite(r->ring, 1, RAW_WANT * 1024, f);
			fclose(f);
		}
	}
	memset(r->found, 0, sizeof(r->found));
	raw_found(r, r->ring, RAW_SIZE - 1, RAW_WANT * 1024, first, c0, (int)((seen + 1024) % 2048) - 1024);
	r->jobs++;
}
static void *raw_thread(void *arg)
{
	struct kg_galileo *r = arg;

	setpriority(PRIO_PROCESS, 0, 10);       /* on Linux only this thread */

	while (!r->stop) {
		if (__atomic_load_n(&r->busy, __ATOMIC_ACQUIRE)) {
			if (r->follow)
				raw_follow(r);
			else
				raw_job(r);
			__atomic_store_n(&r->busy, false, __ATOMIC_RELEASE);
			geo_search(r);
		}
		usleep(50000);
	}
	return NULL;
}
void kg_session_galileo(struct kg_session *s, double every) { s->raw.every = every; }
static void raw_stop(struct kg_session *s)
{
	struct kg_galileo *r = &s->raw;

	if (!r->running)
		return;
	r->stop = true;
	pthread_join(r->thread, NULL);
	kg_nav_free(&r->eng.nav);
	free(r->ring);
	r->ring = NULL;
	free(r->search.raw);
	memset(&r->search, 0, sizeof(r->search));
	r->running = r->busy = r->fresh = false;
	kg_follow_free(s->follow);
	s->follow = r->follow = NULL;
}
/* ---- the signature of Galileo ---- */
/* The public key 2 in force since 10 December 2025, and the root of the Merkle tree that proves later ones: from the European GNSS Service Centre, as in GPSTest (com.android.gpstest) and github.com/Algafix/OSNMA */
static const uint8_t key2[33] = { 0x02, 0x21, 0x92, 0x04, 0xb5, 0xca, 0x6c, 0x46, 0xb6, 0x23, 0xee, 0xed, 0x6c, 0xdd, 0x2c, 0xdd, 0xb1, 0xf7, 0xd6, 0xa7, 0x53, 0x27, 0x67, 0xe5, 0xb8, 0xda, 0x0d, 0xe1, 0xeb, 0xd6, 0x95, 0xfc, 0x99 };
static const uint8_t tree[32] = { 0x83, 0x2e, 0x15, 0xed, 0xe5, 0x56, 0x55, 0xea, 0xc6, 0xe3, 0x99, 0xa5, 0x39, 0x47, 0x7b, 0x7c, 0x03, 0x4c, 0xce, 0x24, 0xc3, 0xc9, 0x3f, 0xfc, 0x90, 0x4a, 0xcd, 0x9b, 0xf8, 0x42, 0xf0, 0x4e };
/* The orbit as Galileo has signed it is better than one from the internet, that nobody has: it takes its place */
static void signed_orbit(struct kg_session *s, const struct kg_osnma_event *e)
{
	static const struct { int from, n; } part[5] = { { 6, 120 }, { 6, 120 }, { 6, 122 }, { 6, 120 }, { 6, 67 } };
	uint8_t b[16 * 6] = { 0 };
	int at = 0, sat = satno(SYS_GAL, e->prn);
	int64_t sec = e->when * 30;
	eph_t eph, *old = &s->eng.nav.nav.eph[sat - 1];
	gtime_t t = kg_time(&s->eng, s->eng.clock);
	double p[3], q[3], c, d, var, far = 1e9;

	for (int w = 0; w < 5; w++) {
		setbitu(b, 128 * (w + 1), 6, w + 1);
		for (int i = 0; i < part[w].n; i++, at++)
			setbitu(b, 128 * (w + 1) + part[w].from + i, 1, getbitu(e->data, at, 1));
	}
	setbitu(b, 128 * 5 + 73, 12, sec / 604800 % 4096);
	setbitu(b, 128 * 5 + 85, 20, sec % 604800);
	if (!t.time || !decode_gal_inav(b, &eph, NULL, NULL) || eph.sat != sat || fabs(timediff(eph.toe, t)) > MAXDTOE_GAL)
		return;
	eph2pos(t, &eph, p, &c, &var);
	if (old->sat == sat && fabs(timediff(old->toe, t)) < MAXDTOE_GAL) {
		eph2pos(t, old, q, &d, &var);
		far = sqrt((p[0] - q[0]) * (p[0] - q[0]) + (p[1] - q[1]) * (p[1] - q[1]) + (p[2] - q[2]) * (p[2] - q[2])) + fabs(c - d) * CLIGHT;
	}
	if (far > 30 && far < 1e9)              /* two sets of the same satellite differ by a few metres */
		say(s, "E%02d: the orbit from the internet is wrong by %.0f m, the signed one takes its place", e->prn, far);
	if (far > 30 || timediff(eph.toe, old->toe) > 0) {
		*old = eph;
		s->eng.nav.sigma[sat - 1] = 0;
	}
}
static void signed_data(void *arg, const struct kg_osnma_event *e)
{
	struct kg_session *s = arg;
	struct kg_trust *t = &s->trust[e->prn];

	if (e->adkd == KG_OS_TIME)
		return;
	/* [ICD 8.1] The keys are public after half a minute. Whoever repeats a recording, or signs with them, is late: only a clock from elsewhere shows it */
	{
		gtime_t a = s->now ? s->now(s->arg) : (gtime_t){ 0 }, b = kg_time(&s->eng, s->eng.clock);
		bool late = a.time && b.time && fabs(timediff(a, b)) > 15;

		if (late != s->late)
			say(s, late ? "the system's clock is %.0f s beside the satellites: their signatures prove nothing" : "the system's clock fits the satellites again (%.0f s)", timediff(a, b));
		s->late = late;
		if (late)
			return;
	}
	if (e->genuine) {
		if (!t->good || t->bad)
			say(s, "E%02d: the signature of its orbit is right", e->prn);
		t->good = kg_boottime();
		t->bits += e->bits;
		t->bad = 0;
		signed_orbit(s, e);
	} else {                                /* all pages with right checksums, and still not what Galileo has signed */
		int was = t->bad;

		t->wrong = kg_boottime();
		t->bad += e->whole ? 2 : 1;     /* the other ones are put together from several half minutes */
		if (was < 4 && t->bad >= 4)
			say(s, "E%02d: WRONG SIGNATURE, not used any more", e->prn);
	}
}
void kg_session_osnma(struct kg_session *s, bool on)
{
	s->sign = on;
	if (on && !s->osnma && (s->osnma = kg_osnma_new(signed_data, s))) {
		kg_osnma_key(s->osnma, 2, key2, sizeof(key2));
		kg_osnma_tree(s->osnma, tree);
	}
}
/* two wrong ones, or four that were put together: out, until ten minutes have passed or a right one comes */
static bool forged(const struct kg_session *s, int prn) { return s->trust[prn].bad >= 4 && kg_boottime() - s->trust[prn].wrong < 600; }
#ifdef KG_FAKE_SBAS
#include "../test/fake-sbas.h"
#endif
static void follow_epoch(struct kg_session *s)
{
	int prn, week = 0;
	int64_t ms;
	struct kg_page p = { .frame = -1, .len = 29 };
	double now = kg_boottime(), tow;

	if (s->follow && kg_follow_lost(s->follow) && !__atomic_load_n(&s->raw.busy, __ATOMIC_ACQUIRE)) {
		say(s, "gap in the samples");
		kg_follow_free(s->follow);
		s->follow = s->raw.follow = NULL;
	}
	/*
	 * It takes a third of a processor. So without a pause only while an app reads the messages; else a check of at most four minutes twice per hour, over as soon as everything
	 * that can be followed has a right signature. Something wrong is looked at until it is over.
	 */
	{
		bool app = s->reading && s->reading(s->arg), bad = false, all = s->follow != NULL, strong = app, geo = false;

		/* SBAS: four minutes bring the whole ionosphere, good for ten. The corrections of orbits and clocks only count while it is followed */
		for (int i = 0; i < GEO_ALL; i++)
			geo |= s->raw.geo[i].sure && s->raw.geo[i].cn0 > 25 && now - s->raw.geo[i].seen < 120;
		geo &= !s->geo_read || now - s->geo_read > 600;

		for (int i = 1; i <= 36; i++) {
			double cn0;

			bad |= forged(s, i);
			strong |= kg_gal_strength(i, &cn0) > 6 && cn0 >= 21;
			if (s->follow && kg_follow_has(s->follow, i))
				all &= s->trust[i].good > s->checking;
		}
		for (int i = 0; s->follow && i < GEO_ALL; i++)
			if (kg_follow_has(s->follow, geo_id(i))) {
				all &= now - s->checking > 240;
				s->geo_read = now;
			}
		if (s->follow && !app && !bad && ((all && now - s->checking > 60) || now - s->checking > 240) && !__atomic_load_n(&s->raw.busy, __ATOMIC_ACQUIRE)) {
			uint8_t m[12] = { 12 };

			say(s, "Galileo's signature checked for %.0f s", now - s->checking);
			kg_follow_free(s->follow);
			s->follow = s->raw.follow = NULL;
			s->checking = 0;
			s->checked = now;
			send_message(s, 0x55, m, sizeof(m));
		}
		if ((s->sign || geo) && !s->gnss && s->osnma && s->ours && s->eng.run && s->eng.verified && !s->follow && !__atomic_load_n(&s->raw.busy, __ATOMIC_ACQUIRE) &&
		    (app || bad || geo || (strong && (!s->checked || now - s->checked > 1800)))) {
			uint8_t m[12] = { 12, 0, 0, 0, 0, 0, 0, 0, 0xff, 0xff, 0xff, 0xff };

#ifdef KG_FAKE_SBAS
			fk.on = false;
			kg_follow_spoil = fake_sbas;
			kg_follow_spoil_arg = s;
#endif
			kg_follow_clear(s->fd);
			if (send_message(s, 0x55, m, sizeof(m)))
				s->follow = kg_follow_new(s->fd);
			if (!s->checking)
				s->checking = now;
		}
	}
	if (!s->follow)
		return;
	tow = time2gpst(kg_time(&s->eng, s->eng.clock), &week);
	while (kg_follow_page(s->follow, &prn, &ms, p.data)) {
		if (kg_sbas_index(prn) >= 0) {
			gtime_t t = kg_time(&s->eng, (uint64_t)ms);
			double at = time2gpst(t, &p.frame);

			t = timeadd(t, floor(at - 0.13 + 0.5) - at);    /* the way takes 0.12 to 0.14 s */
			kg_sbas_message(&s->eng.nav, prn, t, p.data);
			p.num = kg_sbs_num(prn);
			p.sub = p.data[1] >> 2;         /* the type */
			p.frame = -1;
			p.len = 32;
			if (s->page)
				s->page(s->arg, &p);
			p.len = 29;
			continue;
		}
		if (prn > KG_IRN) {
			int sat, at0;
			gtime_t t = kg_time(&s->eng, (uint64_t)ms);
			double at = time2gpst(t, NULL);

			at0 = (int)floor((at - 0.13) / 18 + 0.5) * 18;  /* a frame begins every 18 s of the week */
			sat = kg_irn_orbit(&s->eng.nav, prn - KG_IRN, timeadd(t, at0 - at), p.data[0] << 8 | p.data[1], p.data + 2);
			if (sat)
				kg_orbit_new(&s->eng.nav, sat);
			else
				say(s, "I%02d: a frame that does not fit", prn - KG_IRN);
			p.num = prn - KG_IRN + 32;
			p.sub = 0;
			p.frame = -1;
			p.len = 112;
			if (s->page)
				s->page(s->arg, &p);
			p.len = 29;
			continue;
		}
		int w = week - 1024 + (ms * 1e-3 - tow > 302400 ? -1 : 0);      /* Galileo counts from 22 August 1999 */

		if (prn == s->forge || s->forge == 99)
			kg_osnma_forge(p.data);
		p.num = prn + 83;
		p.sub = p.data[0] & 63;
		if (s->page)
			s->page(s->arg, &p);
		kg_osnma_page(s->osnma, prn, w, (int)(ms / 1000), p.data);
	}
	if (now - s->told > 30) {
		const struct kg_osnma_count *n = kg_osnma_counts(s->osnma);
		static const char *st[4] = { "not known yet", "test", "in operation", "DO NOT USE" };
		char b[260];

		s->told = now;
		kg_follow_text(s->follow, b, sizeof(b));
		say(s, "%s", b);
		say(s, "OSNMA: %s; %u pages, %u roots right, %u wrong, %u keys right, %u wrong, %u tags right, %u wrong", st[kg_osnma_status(s->osnma)], n->pages, n->roots, n->bad_roots, n->keys, n->bad_keys, n->tags, n->bad_tags);
		kg_osnma_text(s->osnma, b, sizeof(b));
		say(s, "OSNMA:%s", b);
	}
}
/* after each epoch: takes over what the thread has found, for the next one, and gives it a new job */
static void raw_epoch(struct kg_session *s)
{
	struct kg_galileo *r = &s->raw;
	double now = kg_boottime();
	struct kg_nav nav;

	if (s->gnss || !r->every || !s->ours || !s->eng.run || !s->eng.verified || __atomic_load_n(&r->busy, __ATOMIC_ACQUIRE) || now - r->asked < (r->every > 0 ? r->every : s->follow ? 10 : s->eng.fix.hacc > 12 ? 5 : 30))
		return;
	if (r->text[0])
		say(s, "%s", r->text);
	if (!r->running) {
		r->ring = malloc(RAW_SIZE);
		if (!r->ring)
			return;
		kg_nav_init(&r->eng.nav);
		kg_gal_reset();
		r->fd = s->fd;
		r->stop = r->busy = false;
		if (pthread_create(&r->thread, NULL, raw_thread, r)) {
			kg_nav_free(&r->eng.nav);
			free(r->ring);
			return;
		}
		r->running = true;
	}
	/* a copy of the engine with orbits of its own */
	nav = r->eng.nav;
	r->eng = s->eng;
	memcpy(nav.nav.eph, s->eng.nav.nav.eph, MAXSAT * sizeof(eph_t));
	memcpy(nav.sigma, s->eng.nav.sigma, sizeof(nav.sigma));
	r->eng.nav = nav;
	r->asked = now;
	r->follow = s->follow;
	if (r->follow) {
		__atomic_store_n(&r->busy, true, __ATOMIC_RELEASE);
	} else {
		uint8_t m[8] = { 8, 0, 0, 0, RAW_WANT & 0xff, RAW_WANT >> 8 };
		uint32_t none[8] = { 0 };
		struct load clear = { sizeof(none), RAW_HEAD, (uintptr_t)none };        /* or the thread would take the old ones */

		ioctl(s->fd, IOC_LOAD, &clear);
		if (send_message(s, 0x55, m, sizeof(m)))
			__atomic_store_n(&r->busy, true, __ATOMIC_RELEASE);
	}
}
/* a record as the core would send it; sent: ms of the week, 0: only the strength is known */
static void geo_record(uint8_t *r, int prn, uint64_t clock, double part, double freq, double cn0, int64_t sent)
{
	int32_t f = (int32_t)lround((KG_IF + freq) / KG_NCO);
	int c = (int)(cn0 * 10 + 0.5);

	memset(r, 0, 116);
	r[0] = prn > KG_IRN ? prn - KG_IRN + 32 : kg_sbs_num(prn);
	r[2] = sent > 0 ? 0x29 : 1;
	sent = (sent + 604800000) % 604800000;
	for (int i = 0; i < 4; i++) {
		r[4 + i] = clock >> 8 * i;
		r[0x18 + i] = (uint32_t)f >> 8 * i;
		r[0x20 + i] = (uint32_t)(sent / 20) >> 8 * i;
	}
	r[8] = (uint8_t)(part * 128);
	r[0x1e] = sent % 20;
	r[0x42] = c;
	r[0x43] = c >> 8;
}
/* the records of the thread behind those of the core; d has room for all. Returns the new length */
static size_t raw_add(struct kg_session *s, uint8_t *d, size_t len)
{
	struct kg_galileo *r = &s->raw;
	struct kg_geo g[KG_GEOS + KG_IRNS];
	int ng = s->follow ? kg_follow_geos(s->follow, g) : 0;

	geo_take(s);
	if (len < 16u + 116u * d[12]) {                 /* zeros at the end are not sent */
		memset(d + len, 0, 16 + 116u * d[12] - len);
		len = 16 + 116u * d[12];
	}
	for (int i = 0; i < ng && d[12] < KG_MAXMEAS; i++) {
		int64_t sent = 0;

		if (g[i].prn > KG_IRN) {
			gtime_t t = kg_time(&s->eng, g[i].clock);
			double at = t.time ? time2gpst(t, NULL) - 0.13 : 0;

			sent = t.time ? (int64_t)floor((at * 1000 - g[i].ms) / 18000 + 0.5) * 18000 + g[i].ms : 0;
		} else if (g[i].epoch) {
			gtime_t t = kg_time(&s->eng, g[i].epoch);
			double at = t.time ? time2gpst(t, NULL) : 0;

			sent = t.time ? (int64_t)floor(at - 0.13 + 0.5) * 1000 + g[i].ms : 0;
		}
		geo_record(d + 16 + 116 * d[12]++, g[i].prn, g[i].clock, g[i].part, g[i].freq, g[i].cn0, sent);
		len += 116;
	}
	for (int i = 0; i < GEO_ALL && d[12] < KG_MAXMEAS; i++)
		if (r->geo[i].fresh) {
			r->geo[i].fresh = false;
			if (!r->geo[i].sure || (s->follow && kg_follow_has(s->follow, geo_id(i))))
				continue;
			geo_record(d + 16 + 116 * d[12]++, geo_id(i), r->geo[i].clock, r->geo[i].part, r->geo[i].freq, r->geo[i].cn0, 0);
			len += 116;
		}
	if (__atomic_load_n(&r->busy, __ATOMIC_ACQUIRE) || !r->fresh)
		return len;
	r->fresh = false;
	for (int i = 0; i < r->found[12] && d[12] < KG_MAXMEAS; i++) {
		if (forged(s, r->found[16 + 116 * i] - 83))
			continue;
		len += 116;
		memcpy(d + 16 + 116 * d[12], r->found + 16 + 116 * i, 116);
		d[12]++;
	}
	return len;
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
		if (s->raw.fresh) {
			static uint8_t d[0x2000];
			size_t len = m->len < 0x15d4 ? m->len : 0x15d4;

			memcpy(d, m->data, len);
			len = raw_add(s, d, len);
			kg_engine_epoch(&s->eng, d, len);
		} else {
			kg_engine_epoch(&s->eng, m->data, m->len);
		}
		follow_epoch(s);
		raw_epoch(s);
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
	o.navsys = SYS_GPS | SYS_GLO | SYS_GAL | SYS_CMP | SYS_QZS;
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
int kg_orbits_merge(struct kg_nav *n, const struct kg_orbits *new, gtime_t now)
{
	int used = 0;

	for (int i = 0; i < new->n; i++) {
		const eph_t *e = &new->eph[i];
		eph_t *o = &n->nav.eph[e->sat - 1];

		if (fabs(timediff(e->toe, now)) > 86400 || (o->sat && !n->sigma[e->sat - 1] && timediff(o->toe, e->toe) >= 0))
			continue;               /* what the satellite itself has sent, and is as new, stays */
		*o = *e;
		kg_orbit_new(n, o->sat);
		used++;
	}
	for (int i = 0; i < NSATGLO; i++) {
		const geph_t *g = &new->geph[i];
		geph_t *o = &n->nav.geph[i];

		if (!g->sat || fabs(timediff(g->toe, now)) > 7200 || (o->sat && timediff(o->toe, g->toe) >= 0) || (g->frq == KG_NOFRQ && !o->sat))
			continue;
		{
			int frq = g->frq == KG_NOFRQ ? o->frq : g->frq;

			*o = *g;
			o->frq = frq;
			kg_orbit_new(n, o->sat);
		}
		used++;
	}
	if (norm(new->ion, 8) > 0)
		memcpy(n->nav.ion_gps, new->ion, sizeof(n->nav.ion_gps));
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

		if ((sys & (SYS_GPS | SYS_CMP | SYS_QZS) || (sys == SYS_GAL && all->eph[i].code & 1 << 9 && timediff(all->eph[i].toe, now) < 0)) && fabs(timediff(all->eph[i].toe, now)) < 14 * 86400 && /* old ones are the start for predict.c */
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
