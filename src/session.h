/* SPDX-License-Identifier: MIT */
#ifndef KG_SESSION_H
#define KG_SESSION_H
#include "kgnss.h"
#include <stdio.h>

struct kg_session {
	struct kg_engine eng;
	struct kg_parser ps;
	int fd;
	bool lost_clock;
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
void kg_session_list(struct kg_session *s);
bool kg_session_raw(struct kg_session *s, uint16_t mid, const void *d, size_t n);      /* for research */
bool kg_orbits_save(const struct kg_nav *n, const char *path);
int kg_orbits_load(struct kg_nav *n, const char *path, gtime_t now);     /* RINEX: our own, or public ones */
int kg_orbits_merge(struct kg_nav *n, const eph_t *eph, int count, const double *ion, gtime_t now);     /* from supl.c */
void kg_record(struct kg_session *s, int type, const void *d, size_t n);
double kg_boottime(void);
bool kg_hint_zone(struct kg_engine *e, const char *zone);       /* rough position from a time zone, "Europe/Rome" */
#endif
