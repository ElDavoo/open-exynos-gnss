/* SPDX-License-Identifier: MIT */
#include "follow.h"
#include "galnav.h"
#include "kgnss.h"
#include "sbas.h"
#include "navic.h"
#include <math.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

enum { HEAD = 0xff000, RING = 0x100000, BLOCKS = 1024, SIZE = 1 << 24, LATE = 2, PAGES = 64 };        /* 4 s of samples stay */
#define BITE (KG_TICK * 0.06)
struct load { uint32_t size, offset; uint64_t data; };
#define IOC_LOAD _IO('K', 1)
#define IOC_READ _IO('K', 4)
struct entry { int prn; int64_t ms; uint8_t bits[112]; };
struct kg_follow {
	pthread_t thread;
	pthread_mutex_t lock;           /* sat[], new[], page[] */
	int fd;
	bool stop, lost;
	uint32_t holes, behind;
	uint8_t *ring;
	uint64_t end, first;            /* bytes so far; the core's clock at the first one */
	struct kg_galnav sat[KG_FOLLOW], new[KG_FOLLOW];
	double cn0[KG_FOLLOW];
	struct kg_sbasnav geo[KG_GEOS];
	struct kg_irnnav irn[KG_IRNS];
	struct { int prn; double tick, freq; } newgeo[KG_GEOS + KG_IRNS];
	struct kg_geo now[KG_GEOS + KG_IRNS];
	struct entry page[PAGES];
	unsigned in, out;
	double cpu, began;
};
static bool shared(int fd, unsigned long what, uint32_t at, void *to, uint32_t n)
{
	struct load l = { n, at, (uintptr_t)to };

	return !ioctl(fd, what, &l);
}
static double seconds(clockid_t c)
{
	struct timespec t;

	clock_gettime(c, &t);
	return t.tv_sec + t.tv_nsec * 1e-9;
}
void kg_follow_clear(int fd)
{
	uint32_t none[8] = { 0 };

	shared(fd, IOC_LOAD, HEAD, none, sizeof(none));
}
static void put(struct kg_follow *f, int prn, int64_t ms, const uint8_t *bits, size_t n)
{
	struct entry *e;

	pthread_mutex_lock(&f->lock);
	e = &f->page[f->in % PAGES];
	if (f->in - f->out < PAGES) {
		e->prn = prn;
		e->ms = ms;
		memset(e->bits, 0, sizeof(e->bits));
		memcpy(e->bits, bits, n);
		f->in++;
	}
	pthread_mutex_unlock(&f->lock);
}
static void page(void *arg, int prn, int64_t ms, const uint8_t bits[29]) { put(arg, prn, ms, bits, 29); }
static void geo_message(void *arg, int prn, double tick, const uint8_t bits[32])
{
	struct kg_follow *f = arg;

	put(f, prn, (int64_t)f->first + (int64_t)floor(tick + 0.5), bits, 32);
}
static void irn_message(void *arg, int prn, double tick, const struct kg_irn_frame *m)
{
	struct kg_follow *f = arg;
	uint8_t b[112] = { m->toi >> 8, m->toi };

	memcpy(b + 2, m->orbit, 75);
	if (m->more)
		memcpy(b + 77, m->page, 35);
	put(f, KG_IRN + prn, (int64_t)f->first + (int64_t)floor(tick + 0.5), b, sizeof(b));
}
void (*kg_follow_spoil)(void *arg, uint8_t *ring, uint64_t mask, uint64_t from, uint64_t to, uint64_t first);
void *kg_follow_spoil_arg;
static void *run(void *arg)
{
	struct kg_follow *f = arg;
	uint32_t h[9] = { 0 }, at = 0;
	double t0 = seconds(CLOCK_BOOTTIME);
	bool behind;
	/* for research: KG_SAMPLES=FILE and KG_SAMPLES_MB (4.1 MB per second) keep the raw samples. Only the command line sets them */
	const char *file = getenv("KG_SAMPLES"), *mb = getenv("KG_SAMPLES_MB");
	int64_t room = (mb ? atoll(mb) : 250) << 20;
	int save = file ? open(file, O_WRONLY | O_CREAT | O_TRUNC, 0600) : -1;

	setpriority(PRIO_PROCESS, 0, -4);       /* the ring of the core lasts a quarter of a second */
	while (!f->stop) {
		if (!shared(f->fd, IOC_READ, HEAD, h, sizeof(h)) || h[0] != 0x57415247 || h[7] != 0xffffffff) {
			if (at || seconds(CLOCK_BOOTTIME) - t0 > 3)
				break;
			usleep(20000);
			continue;
		}
		if (h[3] || h[1] - at > BLOCKS - 16)
			break;
		f->behind = h[2];
		f->holes = h[8];                /* 20 ms each: the core was busy. The numbers go on with the time */
		if (!f->first && h[1])          /* see session.c */
			f->first = (((h[4] | (uint64_t)h[5] << 32) >> 7) + 1024) / 2048 * 2048 + LATE;
		while (at != h[1]) {
			uint32_t a = at % BLOCKS, k = h[1] - at < BLOCKS - a ? h[1] - at : BLOCKS - a, to = (uint32_t)(f->end & (SIZE - 1));

			if (k * 1024 > SIZE - to)
				k = (SIZE - to) / 1024;
			if (!shared(f->fd, IOC_READ, RING + a * 1024, f->ring + to, k * 1024))
				goto out;
			if (save >= 0 && (room -= k * 1024) >= 0 && write(save, f->ring + to, k * 1024) != (ssize_t)k * 1024)
				room = -1;
			if (kg_follow_spoil)
				kg_follow_spoil(kg_follow_spoil_arg, f->ring, SIZE - 1, f->end, f->end + k * 1024, f->first);
			at += k;
			__atomic_store_n(&f->end, f->end + k * 1024, __ATOMIC_RELEASE);
		}
		pthread_mutex_lock(&f->lock);
		for (int i = 0; i < KG_FOLLOW; i++)
			if (f->new[i].prn) {
				f->sat[i] = f->new[i];
				f->new[i].prn = 0;
			}
		for (int i = 0; i < KG_GEOS; i++)
			if (f->newgeo[i].prn) {
				f->geo[i].message = geo_message;
				f->geo[i].arg = f;
				kg_sbasnav_start(&f->geo[i], f->newgeo[i].prn, f->newgeo[i].tick, f->newgeo[i].freq);
				f->newgeo[i].prn = 0;
			}
		for (int i = 0; i < KG_IRNS; i++)
			if (f->newgeo[KG_GEOS + i].prn) {
				f->irn[i].message = irn_message;
				f->irn[i].arg = f;
				kg_irnnav_start(&f->irn[i], f->newgeo[KG_GEOS + i].prn - KG_IRN, f->newgeo[KG_GEOS + i].tick, f->newgeo[KG_GEOS + i].freq);
				f->newgeo[KG_GEOS + i].prn = 0;
			}
		pthread_mutex_unlock(&f->lock);
		behind = false;
		for (int i = 0; i < KG_FOLLOW; i++) {
			struct kg_galnav *s = &f->sat[i];
			uint64_t to = f->end;

			if (!s->prn)
				continue;
			if (4.0 * (double)f->end - s->at > 4.0 * (SIZE - (1 << 20))) {  /* too slow */
				s->prn = 0;
				continue;
			}
			if (4.0 * (double)to - s->at > BITE) {  /* a new one begins some seconds ago: in small pieces, or the ring of the core would run over */
				to = (uint64_t)((s->at + BITE) / 4);
				behind = true;
			}
			kg_galnav_feed(s, f->ring, SIZE - 1, to);
			if (s->n > 500 && s->cn0 < 15)
				s->prn = 0;
			f->cn0[i] = s->cn0;
		}
		for (int i = 0; i < KG_GEOS; i++) {
			struct kg_sbasnav *s = &f->geo[i];
			struct kg_geo g = { 0 };
			uint64_t to = f->end;

			if (!s->prn)
				continue;
			if (4.0 * (double)to - s->at > BITE) {
				to = (uint64_t)((s->at + BITE) / 4);
				behind = true;
			}
			if (4.0 * (double)f->end - s->at > 4.0 * (SIZE - (1 << 20)))
				s->lost = true;
			else
				kg_sbasnav_feed(s, f->ring, SIZE - 1, to);
			if (s->lost) {
				s->prn = 0;
			} else if (s->locked) {
				double at = kg_sbasnav_place(s);

				g.prn = s->prn;
				g.clock = f->first + (uint64_t)floor(at);
				g.part = at - floor(at);
				g.freq = s->freq;
				g.cn0 = s->cn0;
				if (s->epoch > 0) {
					g.epoch = f->first + (uint64_t)floor(s->epoch + 0.5);
					g.ms = s->n - s->epoch_n;
				}
			}
			pthread_mutex_lock(&f->lock);
			f->now[i] = g;
			pthread_mutex_unlock(&f->lock);
		}
		for (int i = 0; i < KG_IRNS; i++) {
			struct kg_irnnav *s = &f->irn[i];
			struct kg_geo g = { 0 };
			uint64_t to = f->end;

			if (!s->prn)
				continue;
			if (4.0 * (double)to - s->at > BITE) {
				to = (uint64_t)((s->at + BITE) / 4);
				behind = true;
			}
			if (4.0 * (double)f->end - s->at > 4.0 * (SIZE - (1 << 20)))
				s->lost = true;
			else
				kg_irnnav_feed(s, f->ring, SIZE - 1, to);
			if (s->lost) {
				s->prn = 0;
			} else if (s->locked) {
				double at = kg_irnnav_place(s);

				g.prn = KG_IRN + s->prn;
				g.clock = f->first + (uint64_t)floor(at);
				g.part = at - floor(at);
				g.freq = s->freq;
				g.cn0 = s->cn0;
				g.ms = s->place * 10;
			}
			pthread_mutex_lock(&f->lock);
			f->now[KG_GEOS + i] = g;
			pthread_mutex_unlock(&f->lock);
		}
		f->cpu = seconds(CLOCK_THREAD_CPUTIME_ID);
		if (!behind)
			usleep(30000);
	}
out:
	if (save >= 0)
		close(save);
	if (!f->stop)
		f->lost = true;
	return NULL;
}
struct kg_follow *kg_follow_new(int fd)
{
	struct kg_follow *f = calloc(1, sizeof(*f));

	if (!f)
		return NULL;
	f->fd = fd;
	f->ring = malloc(SIZE);
	f->began = seconds(CLOCK_BOOTTIME);
	pthread_mutex_init(&f->lock, NULL);
	if (!f->ring || pthread_create(&f->thread, NULL, run, f)) {
		free(f->ring);
		free(f);
		return NULL;
	}
	return f;
}
void kg_follow_free(struct kg_follow *f)
{
	if (!f)
		return;
	f->stop = true;
	pthread_join(f->thread, NULL);
	pthread_mutex_destroy(&f->lock);
	free(f->ring);
	free(f);
}
bool kg_follow_has(const struct kg_follow *f, int prn)
{
	for (int i = 0; i < KG_FOLLOW; i++)
		if (f->sat[i].prn == prn)
			return true;
	for (int i = 0; i < KG_GEOS; i++)
		if (f->geo[i].prn == prn || f->newgeo[i].prn == prn)
			return true;
	for (int i = 0; i < KG_IRNS; i++)
		if ((prn > KG_IRN && f->irn[i].prn == prn - KG_IRN) || f->newgeo[KG_GEOS + i].prn == prn)
			return true;
	return false;
}
bool kg_follow_lost(const struct kg_follow *f) { return f->lost; }
const uint8_t *kg_follow_ring(const struct kg_follow *f, uint64_t *mask, uint64_t *end, uint64_t *first)
{
	*end = __atomic_load_n(&f->end, __ATOMIC_ACQUIRE);
	*first = f->first;
	*mask = SIZE - 1;
	return *end >= 4900 * 1024 && !f->lost ? f->ring : NULL;
}
void kg_follow_add(struct kg_follow *f, int prn, uint64_t clock, double part, double freq, int64_t ms, double cn0)
{
	int free_ = -1;

	if (cn0 < 20 || clock < f->first)
		return;
	pthread_mutex_lock(&f->lock);
	for (int i = 0; i < KG_FOLLOW; i++) {
		if (f->sat[i].prn == prn || f->new[i].prn == prn)
			free_ = KG_FOLLOW;
		else if (!f->sat[i].prn && !f->new[i].prn && free_ < 0)
			free_ = i;
	}
	if (free_ >= 0 && free_ < KG_FOLLOW) {
		struct kg_galnav *s = &f->new[free_];

		s->page = page;
		s->arg = f;
		kg_galnav_start(s, prn, (double)(clock - f->first) + part, freq, ms);
	}
	pthread_mutex_unlock(&f->lock);
}
void kg_follow_geo(struct kg_follow *f, int prn, uint64_t clock, double part, double freq)
{
	if (clock < f->first || kg_follow_has(f, prn))
		return;
	pthread_mutex_lock(&f->lock);
	for (int i = prn > KG_IRN ? KG_GEOS : 0; i < (prn > KG_IRN ? KG_GEOS + KG_IRNS : KG_GEOS); i++)
		if (!(i < KG_GEOS ? f->geo[i].prn : f->irn[i - KG_GEOS].prn) && !f->newgeo[i].prn) {
			f->newgeo[i].tick = (double)(clock - f->first) + part;
			f->newgeo[i].freq = freq;
			f->newgeo[i].prn = prn;
			break;
		}
	pthread_mutex_unlock(&f->lock);
}
int kg_follow_geos(struct kg_follow *f, struct kg_geo out[KG_GEOS + KG_IRNS])
{
	int n = 0;

	pthread_mutex_lock(&f->lock);
	for (int i = 0; i < KG_GEOS + KG_IRNS; i++)
		if (f->now[i].prn)
			out[n++] = f->now[i];
	pthread_mutex_unlock(&f->lock);
	return n;
}
bool kg_follow_page(struct kg_follow *f, int *prn, int64_t *ms, uint8_t bits[112])
{
	bool r;

	pthread_mutex_lock(&f->lock);
	r = f->in != f->out;
	if (r) {
		const struct entry *e = &f->page[f->out++ % PAGES];

		*prn = e->prn;
		*ms = e->ms;
		memcpy(bits, e->bits, 112);
	}
	pthread_mutex_unlock(&f->lock);
	return r;
}
int kg_follow_text(struct kg_follow *f, char *b, size_t n)
{
	double t = seconds(CLOCK_BOOTTIME) - f->began;
	int o = snprintf(b, n, "following for %.0f s with %.0f %% of a processor, %u holes, up to %u of 80 behind:", t, 100 * f->cpu / t, f->holes, f->behind);

	for (int i = 0; i < KG_FOLLOW && o < (int)n - 40; i++)
		if (f->sat[i].prn)
			o += snprintf(b + o, n - o, " E%02d %.1f dB-Hz %u+%u pages", f->sat[i].prn, f->cn0[i], f->sat[i].pages, f->sat[i].bad);
	for (int i = 0; i < KG_GEOS && o < (int)n - 50; i++)
		if (f->geo[i].prn)
			o += snprintf(b + o, n - o, " S%d %.1f dB-Hz %u+%u messages", f->geo[i].prn, f->geo[i].cn0, f->geo[i].good, f->geo[i].bad);
	for (int i = 0; i < KG_IRNS && o < (int)n - 50; i++)
		if (f->irn[i].prn)
			o += snprintf(b + o, n - o, " I%02d %.1f dB-Hz %u+%u frames", f->irn[i].prn, f->irn[i].cn0, f->irn[i].good, f->irn[i].bad);
	return o;
}
