/* SPDX-License-Identifier: MIT */
#ifndef KG_FOLLOW_H
#define KG_FOLLOW_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/* Raw samples without a gap (our firmware, message 0x55 without end) and up to KG_FOLLOW Galileo satellites that are followed in them for their messages */
enum { KG_FOLLOW = 5 };
struct kg_follow;
struct kg_follow *kg_follow_new(int fd);                /* a thread of its own; NULL: no memory. Before it: kg_follow_clear() and the message */
void kg_follow_clear(int fd);
void kg_follow_free(struct kg_follow *f);
bool kg_follow_has(const struct kg_follow *f, int prn);
bool kg_follow_lost(const struct kg_follow *f);         /* samples are missing: free it and begin again */
const uint8_t *kg_follow_ring(const struct kg_follow *f, uint64_t *mask, uint64_t *end, uint64_t *first);       /* as kg_gal_measure() wants it; NULL: less than wanted has come */
void kg_follow_add(struct kg_follow *f, int prn, uint64_t clock, double part, double freq, int64_t ms, double cn0);       /* found by gal.c: at this tick of the core's clock its time was ms of the week */
bool kg_follow_page(struct kg_follow *f, int *prn, int64_t *ms, uint8_t bits[29]);      /* the next page; ms: when it began */
int kg_follow_text(struct kg_follow *f, char *b, size_t n);     /* for people */
#endif
