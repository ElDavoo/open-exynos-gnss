/* SPDX-License-Identifier: MIT */
#ifndef KG_OSNMA_H
#define KG_OSNMA_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/*
 * Galileo's signature of its navigation messages (OSNMA, interface document 1.1). Give it the pages of E1-B; it tells which data are genuine.
 * Times: Galileo weeks and seconds. The caller has to know the time from elsewhere to better than 15 s: with a wrong clock old keys could be used to forge data.
 */
enum { KG_OS_CED = 0, KG_OS_TIME = 4, KG_OS_SLOW = 12 };
struct kg_osnma_event {
	int prn, adkd;                  /* whose data, and which: orbit and clock, times, orbit and clock with a late key */
	bool genuine, whole;            /* whole: all words came in the half minute before the tag, so that a wrong tag is no mistake in putting them together */
	int64_t when;                   /* half minute of the tag, since the start of Galileo time */
	int bits;                       /* length of the tag */
	const uint8_t *data;            /* the bits that are signed: 549 or 141 */
};
struct kg_osnma_count { unsigned pages, bad_pages, keys, bad_keys, roots, bad_roots, tags, bad_tags, dummies, macseq_bad, publics; };
struct kg_osnma;
struct kg_osnma *kg_osnma_new(void (*event)(void *, const struct kg_osnma_event *), void *arg);
void kg_osnma_free(struct kg_osnma *o);
bool kg_osnma_key(struct kg_osnma *o, int id, const uint8_t *point, int len);   /* a public key that is known to be right: compressed, 33 bytes (P-256) or 67 (P-521) */
void kg_osnma_tree(struct kg_osnma *o, const uint8_t root[32]);                 /* the root of the Merkle tree: then new keys may come from the satellites */
void kg_osnma_page(struct kg_osnma *o, int prn, int week, int tow, const uint8_t page[29]);     /* tow: start of the page; 114 + 114 bits, the first one highest. Checks the checksum itself */
/* what was proven, for the next time: with it one key and one tag are enough, about a minute. Only for a place where nobody else can write */
size_t kg_osnma_save(const struct kg_osnma *o, uint8_t *b, size_t cap);
bool kg_osnma_load(struct kg_osnma *o, const uint8_t *b, size_t n);
int kg_osnma_status(const struct kg_osnma *o);          /* 0 nothing known, 1 test, 2 in operation, 3 do not use: signed by Galileo */
void kg_osnma_forge(uint8_t page[29]);  /* for tests: another orbit under a right checksum, as somebody would send it who has no key */
int kg_osnma_text(const struct kg_osnma *o, char *b, size_t n);  /* how far the root key is, for people */
const struct kg_osnma_count *kg_osnma_counts(const struct kg_osnma *o);
void kg_sha256(const uint8_t *d, size_t n, uint8_t out[32]);
#endif
