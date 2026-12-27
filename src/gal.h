/* SPDX-License-Identifier: MIT */
#ifndef KG_GAL_H
#define KG_GAL_H
#include "kgnss.h"
/*
 * Galileo from raw samples, with the help of the other satellites. raw: ring of mask + 1 bytes as in sdr.h; end: bytes written so far; the last 'tenths' + 1.6 tenths of a second have to be in it.
 * zero: the core's clock at byte 0. Adds a record for each satellite that it finds to the 0x49 message m. One thread.
 */
int kg_gal_measure(const struct kg_engine *e, const uint8_t *raw, uint64_t mask, uint64_t end, int tenths, uint64_t zero, uint8_t *m, size_t cap);
void kg_gal_reset(void);
double kg_gal_strength(int prn, double *cn0);           /* in sigma; for people */
void kg_gal_show(int prn);                               /* the energies, for people */
#endif
