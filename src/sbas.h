/* SPDX-License-Identifier: MIT */
#ifndef KG_SBAS_H
#define KG_SBAS_H
#include <stdbool.h>
#include <stdint.h>
/*
 * SBAS: satellites over the equator that send corrections for the others with the signal of GPS, but codes of their own (120 to 158) and symbols of 2 ms: EGNOS, WAAS, MSAS, GAGAN, SDCM, BDSBAS,
 * KASS, SouthPAN and more. The core only knows symbols of 20 ms, so they are looked for and read in raw samples, like Galileo (gal.h). Times in ticks of the core's clock, 4 per byte.
 */
/* And L1S of QZSS (Japan), codes 183 to 191: the same signal, but other messages (SLAS: corrections from stations in Japan; warnings of disasters) */
enum { SBAS_N = 48 };
static inline int kg_sbas_prn(int i) { return i < 39 ? 120 + i : 144 + i; }     /* 0 to 47 */
static inline int kg_sbas_index(int prn) { return prn >= 120 && prn <= 158 ? prn - 120 : prn >= 183 && prn <= 191 ? prn - 144 : -1; }
static inline bool kg_is_l1s(int prn) { return prn >= 183; }
const char *kg_sbas_name(int prn);                      /* the system */
double kg_sbas_longitude(int prn);                      /* about, degrees; > 360: not known */
double kg_sbas_elevation(int prn, const double *pos, double *az);       /* pos: ECEF; degrees, az may be NULL; 90: not known, so it has to be looked for everywhere */

/* one satellite in the last 'ms' milliseconds before byte 'end'. freq: where it would be if it stood still, Hz beside KG_IF (the clock's error). 'steps' (1, 3, ...) of 200 Hz are tried around it */
struct kg_sbas_hit { double sigma, cn0, tick, freq; };  /* a period of 1 ms begins at 'tick' */
bool kg_sbas_find(const uint8_t *raw, uint64_t mask, uint64_t end, int ms, int prn, double freq, int steps, struct kg_sbas_hit *h);

/* follows one and reads its messages */
enum { SBAS_FIRST = 512, SBAS_SYM = 2048 };
struct kg_sbasnav {
	int prn;
	double at, freq, phase, start;  /* the next period; beside KG_IF, Hz; turns */
	double early, late, side, power, noise, cn0;
	int64_t n;                      /* periods so far */
	int odd;                        /* a symbol begins with an odd period */
	bool locked, lost;
	float first[2 * SBAS_FIRST + 1][2];     /* the first second: frequency and symbols are found in it */
	float si, sq;
	float sym[SBAS_SYM];            /* ring of symbols, positive for 0 */
	double when[SBAS_SYM];          /* the tick when each of them began */
	int64_t nsym, next;             /* so many; where the next message begins, -1: unknown */
	int silent;
	unsigned good, bad;
	double epoch;                   /* the tick when the last right message began, 0: none */
	int64_t epoch_n;                /* and its period */
	void (*message)(void *arg, int prn, double tick, const uint8_t bits[32]);     /* 250 bits, with a right checksum; tick: when it began. It was sent at a full second */
	void *arg;
};
void kg_sbasnav_start(struct kg_sbasnav *s, int prn, double tick, double freq);
double kg_sbasnav_place(const struct kg_sbasnav *s);   /* the tick when period n begins, exactly */
void kg_sbasnav_feed(struct kg_sbasnav *s, const uint8_t *raw, uint64_t mask, uint64_t end);
void kg_sbas_code(int prn, int8_t code[1023]);          /* 1: 0, -1: 1 */
void kg_sbas_encode(uint8_t *state, const uint8_t bits[32], uint8_t sym[500]);          /* for tests */
uint32_t kg_sbas_crc(const uint8_t bits[32]);           /* over the first 226 */
#endif
