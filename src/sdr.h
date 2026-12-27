/* SPDX-License-Identifier: MIT */
#ifndef KG_SDR_H
#define KG_SDR_H
#include "kgnss.h"

/*
 * GPS receiver in software: raw samples of the radio -> the same measurement and navigation messages as from the core, so that
 * the rest does not care where they come from.
 *
 * Samples: 8 per chip, one byte holds two, low half first; bits 0-1 I, 2-3 Q, each magnitude (1 or 3) and sign. The two of a byte
 * are added here. Times are in ticks of the core's clock: 4 per byte.
 */
struct kg_sdr;
struct kg_sdr *kg_sdr_new(void);
void kg_sdr_free(struct kg_sdr *s);
void kg_sdr_reset(struct kg_sdr *s);                            /* the stream starts again: forget everything */
void kg_sdr_feed(struct kg_sdr *s, const uint8_t *raw, size_t n);       /* track; from one thread only */
uint64_t kg_sdr_clock(const struct kg_sdr *s);                  /* of the newest sample */
/* one round of the search for satellites that are not tracked, over the last ms milliseconds; may run in another thread than
 * kg_sdr_feed. Returns the number found */
int kg_sdr_search(struct kg_sdr *s, int ms, int threads);
/* once per second, between two calls of kg_sdr_feed: what to look for, from the engine's knowledge */
void kg_sdr_plan(struct kg_sdr *s, const struct kg_engine *e);
const uint8_t *kg_sdr_raw(const struct kg_sdr *s, uint64_t *mask, uint64_t *end);      /* the ring of samples */
size_t kg_sdr_measure(struct kg_sdr *s, const struct kg_engine *e, uint8_t *out, size_t cap);   /* a 0x49 message */
bool kg_sdr_words(struct kg_sdr *s, uint8_t *out, size_t *len);  /* the next 0x51 message, if there is one */
int kg_sdr_state(struct kg_sdr *s, char *out, size_t cap);       /* for people */
#endif
