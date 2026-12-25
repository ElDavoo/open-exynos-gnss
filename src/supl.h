/* SPDX-License-Identifier: MIT */
#ifndef KG_SUPL_H
#define KG_SUPL_H
#include "rtklib.h"

/*
 * Asks a SUPL server ("host" or "host:port") for the orbits of all GPS satellites. Blocks for some seconds.
 * eph: room for MAXPRNGPS orbits; ion: 8 values, unchanged if the server sent none; now: to complete the week number.
 * Returns the number of orbits, or -1 with the reason in why.
 */
int kg_supl(const char *server, gtime_t now, eph_t *eph, double *ion, char *why, size_t whylen);
/* The same for one message without a connection, for the tests: adds to eph[n], returns the new number or -1 */
int kg_supl_decode(const uint8_t *rrlp, size_t len, gtime_t now, eph_t *eph, int n, double *ion, int *ref, bool *more);
#endif
