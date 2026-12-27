/* The few things that sdr_ldpc.c needs. The file itself is that of https://github.com/tomojitakasu/PocketSDR (BSD 2-clause, see LICENSE.txt), not changed */
#ifndef POCKET_SDR_H
#define POCKET_SDR_H
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define sdr_malloc(n) calloc(1, n)
#define sdr_free free
int sdr_decode_LDPC(const char *type, const uint8_t *syms, int N, uint8_t *syms_dec);
/* the codes of BeiDou are not used here */
#define sdr_decode_NB_LDPC(...) (-1)
#endif
