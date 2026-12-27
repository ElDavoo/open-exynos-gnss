/* SPDX-License-Identifier: MIT */
#ifndef KG_GALNAV_H
#define KG_GALNAV_H
#include <stdbool.h>
#include <stdint.h>
/* Follows one Galileo satellite in raw samples (see gal.h) and reads its messages from E1-B, once gal.c has found it. Times in ticks of the core's clock, 4 per byte. */
struct kg_galnav {
	int prn;
	double at, freq, phase;         /* where the next period of 4 ms begins; frequency beside KG_IF, Hz; phase there, turns */
	int64_t ms;                     /* its time at the satellite, ms of the week */
	double rate, slip, early, late, pilot, noise, cn0;      /* of the loops */
	double pi, pq;
	int n;                          /* periods so far */
	bool lost;
	float sym[250];                 /* a second */
	int nsym;
	uint8_t part[2][15];            /* the last two seconds, decoded: 120 bits each */
	int64_t when[2];
	unsigned pages, bad;
	void (*page)(void *arg, int prn, int64_t ms, const uint8_t bits[29]);   /* 2 x 114 bits, with a right checksum; ms: when it began */
	void *arg;
};
void kg_galnav_start(struct kg_galnav *s, int prn, double tick, double freq, int64_t ms);       /* tick: when the satellite's time was ms, a multiple of 4 */
void kg_galnav_feed(struct kg_galnav *s, const uint8_t *raw, uint64_t mask, uint64_t end);      /* everything up to byte 'end' */
#endif
