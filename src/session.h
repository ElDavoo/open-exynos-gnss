/* SPDX-License-Identifier: MIT */
#ifndef KG_SESSION_H
#define KG_SESSION_H
#include "kgnss.h"
#include "follow.h"
#include "osnma.h"
#include "sbas.h"
#include "navic.h"
#include <pthread.h>
#include <stdio.h>

/* Galileo: every few seconds the open firmware gives a second of raw samples, and a thread looks for the satellites in them. See gal.c */
struct kg_galileo {
	pthread_t thread;
	pthread_mutex_t lock;
	bool on, running, busy, stop;   /* wanted; the thread exists; it has a job */
	int fd;
	struct kg_engine eng;           /* what the engine knew when the samples were asked for */
	double asked, every, took;      /* CLOCK_BOOTTIME; s between two jobs; processor time of the last one */
	uint8_t *ring;
	struct kg_follow *follow;       /* the samples come from there */
	uint8_t found[16 + 116 * 36];   /* the result, as in a 0x49 message */
	bool fresh;
	/* SBAS: some of the satellites in each job, those that were found every time. Seen twice at the same place of the code: 'sure' */
	struct { double seen, cn0, part, freq; uint64_t clock; bool sure, fresh; } geo[SBAS_N + IRN_N];     /* the last ones: NavIC */
	struct kg_geo_search {
		uint8_t *raw;
		uint64_t end, first;
		double time, cpu, freq[4], irn_tried;
		int state, n, prn[4], steps[4];
		unsigned turn, likely, other, rounds, searches, irn;
		bool found[4];
		struct kg_sbas_hit hit[4];
	} search;
	unsigned jobs, lost;
	char text[300];                 /* about the last job, for people */
};
/* what is known about the signature of a satellite's orbit */
struct kg_trust { double good, wrong; int bits, bad; };        /* CLOCK_BOOTTIME of the last right one and of the last wrong one; bits checked; wrong ones since the last right one */
struct kg_session {
	struct kg_galileo raw;
	struct kg_follow *follow;       /* while the messages of Galileo are read */
	struct kg_osnma *osnma;
	struct kg_trust trust[37];
	bool sign;                      /* wanted */
	bool late;                      /* the time of the satellites is not that of the system */
	int forge;                      /* for tests: this Galileo satellite sends wrong orbits; 99: all */
	double geo_read;                /* CLOCK_BOOTTIME: when the last SBAS satellite was read for a while */
	double told, checking, checked; /* CLOCK_BOOTTIME: the last report; when this check began, 0: none; when the last one ended */
	bool (*reading)(void *);        /* does an app want the messages? Then without a pause. May be NULL */
	struct kg_engine eng;
	struct kg_parser ps;
	int fd;
	bool lost_clock;
	bool gnss;                      /* the device is the GNSS subsystem's: the kernel boots the core, no shared memory */
	bool ours, over;                /* our own firmware on the core; it has turned the radio off */
	bool right_week;                /* the system's clock is wrong by weeks: do not ask it again */
	bool ready, rough, again;       /* the core works; the time from the system is set; it has to be started again */
	uint8_t seq;
	int week;                       /* GPS week as a satellite has told it; 0: not yet */
	uint8_t *fw;
	size_t fwlen;
	uint64_t clock;                 /* the core's clock ... */
	double at;                      /* ... at this time of CLOCK_BOOTTIME */
	double started, sent, heard, corrected, predicted;
	int fails;
	gtime_t (*now)(void *);         /* GPS time of the system, .time = 0: unknown */
	void (*log)(void *, const char *);
	void (*epoch)(void *, struct kg_session *);     /* once per second, eng.fix may be invalid */
	void (*page)(void *, const struct kg_page *);   /* a part of a navigation message; may be NULL */
	void *arg;
	FILE *record;                   /* everything that comes from the core, for replay.c */
	bool chat;                      /* pass the core's own messages to log */
};
bool kg_session_firmware(struct kg_session *s, const char *path);
bool kg_session_start(struct kg_session *s);
bool kg_session_step(struct kg_session *s, int timeout_ms, int wake);  /* false: the core is gone, start again */
void kg_session_stop(struct kg_session *s);
void kg_session_galileo(struct kg_session *s, double every);      /* before the start: look for Galileo every so many seconds; 0: never; -1: every 5 or 30, as good as the position is. Needs our own firmware from 0.6 on */
void kg_session_osnma(struct kg_session *s, bool on);   /* read the messages of Galileo and check their signature; needs kg_session_galileo() */
void kg_session_list(struct kg_session *s);
bool kg_session_raw(struct kg_session *s, uint16_t mid, const void *d, size_t n);      /* for research */
bool kg_orbits_save(const struct kg_nav *n, const char *path);
int kg_orbits_load(struct kg_nav *n, const char *path, gtime_t now);     /* RINEX: our own, or public ones */
struct kg_orbits;
int kg_orbits_merge(struct kg_nav *n, const struct kg_orbits *o, gtime_t now);        /* from supl.c */
void kg_record(struct kg_session *s, int type, const void *d, size_t n);
double kg_boottime(void);
bool kg_hint_zone(struct kg_engine *e, const char *zone);       /* rough position from a time zone, "Europe/Rome" */
#endif
