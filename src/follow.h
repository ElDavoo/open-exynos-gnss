/* SPDX-License-Identifier: MIT */
#ifndef KG_FOLLOW_H
#define KG_FOLLOW_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/* Raw samples without a gap (our firmware, message 0x55 without end) and up to KG_FOLLOW Galileo, KG_GEOS SBAS and KG_IRNS NavIC satellites that are followed in them for their messages */
enum { KG_FOLLOW = 5, KG_GEOS = 2, KG_IRNS = 2, KG_IRN = 300 };        /* KG_IRN + 1 to 14: NavIC in the functions below */
struct kg_follow;
extern void (*kg_follow_spoil)(void *arg, uint8_t *ring, uint64_t mask, uint64_t from, uint64_t to, uint64_t first);    /* for tests: changes new samples */
extern void *kg_follow_spoil_arg;
struct kg_follow *kg_follow_new(int fd);                /* a thread of its own; NULL: no memory. Before it: kg_follow_clear() and the message */
void kg_follow_clear(int fd);
void kg_follow_free(struct kg_follow *f);
bool kg_follow_has(const struct kg_follow *f, int prn);
bool kg_follow_lost(const struct kg_follow *f);         /* samples are missing: free it and begin again */
const uint8_t *kg_follow_ring(const struct kg_follow *f, uint64_t *mask, uint64_t *end, uint64_t *first);       /* as kg_gal_measure() wants it; NULL: less than wanted has come */
void kg_follow_add(struct kg_follow *f, int prn, uint64_t clock, double part, double freq, int64_t ms, double cn0);       /* found by gal.c: at this tick of the core's clock its time was ms of the week */
/* the next page of Galileo; ms: when it began; or (prn >= 120) message of SBAS, then ms is the core's clock when it began to arrive. It was sent at a full second. NavIC (prn > KG_IRN): the same, a frame of 18 s: 2 bytes toi, 75 and 35 of the subframes */
bool kg_follow_page(struct kg_follow *f, int *prn, int64_t *ms, uint8_t bits[112]);
void kg_follow_geo(struct kg_follow *f, int prn, uint64_t clock, double part, double freq);     /* found by sbas.c or navic.c: a period of its code begins there */
/* The SBAS satellites now: a period began at this tick of the core's clock, 'ms' after the message at 'epoch'; epoch 0: no message yet. NavIC: 'ms' in its 18 s. Returns how many */
struct kg_geo { int prn; uint64_t clock, epoch; double part, freq, cn0; int64_t ms; };
int kg_follow_geos(struct kg_follow *f, struct kg_geo out[KG_GEOS + KG_IRNS]);
int kg_follow_text(struct kg_follow *f, char *b, size_t n);     /* for people */
#endif
