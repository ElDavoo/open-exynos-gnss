/* SPDX-License-Identifier: MIT */
#ifndef KG_SUPL_H
#define KG_SUPL_H
#include <stdbool.h>
#include <stdint.h>
#include "rtklib.h"

struct kg_orbits {
	eph_t eph[160];                 /* GPS, Galileo, BeiDou */
	int n;
	geph_t geph[NSATGLO];           /* GLONASS by number, .sat = 0: none; .frq = KG_NOFRQ: channel unknown */
	double ion[8];                  /* zeros: none */
};
#define KG_NOFRQ -99
/*
 * Asks a SUPL server ("host" or "host:port") for the orbits of all satellites. Blocks for some seconds. now: to complete the week number.
 * Returns the number of orbits, or -1 with the reason in why.
 */
int kg_supl(const char *server, gtime_t now, struct kg_orbits *o, char *why, size_t whylen);
/* The same for one LPP message without a connection, for the tests: adds to o, returns how many or -1; last: nothing follows */
int kg_lpp_decode(const uint8_t *d, size_t len, gtime_t now, struct kg_orbits *o, bool *last);
#endif
