/* SPDX-License-Identifier: MIT */
#ifndef KG_NAVIC_H
#define KG_NAVIC_H
#include <stdbool.h>
#include <stdint.h>
/* NavIC (India), the signal on L1 that NVS-01 and the ones after it send. The older satellites only have L5 and S band, which the radio cannot receive. From raw samples, like SBAS (sbas.h) */
enum { IRN_N = 14, IRN_FIRST = 100 };
const int8_t *kg_irn_code(int prn, bool pilot);         /* 10230 chips, 1: 0, -1: 1 */
const int8_t *kg_irn_over(int prn);                     /* the second code of the pilot: 1800 of 10 ms */
void kg_irn_head(int toi, int8_t s[52]);                /* the first 52 symbols of a frame */

/* one satellite in the last periods of 10 ms before byte 'end'. freq: Hz beside KG_IF; span: up to so many Hz more or less. 'tick': a period begins there */
struct kg_irn_hit { double sigma, cn0, tick, freq; };
bool kg_irn_find(const uint8_t *raw, uint64_t mask, uint64_t end, int periods, int prn, double freq, double span, struct kg_irn_hit *h);

struct kg_irn_frame {
	int toi;                        /* the NEXT frame begins at toi * 18 s in the two hours of 'orbit' */
	uint8_t orbit[75], page[35];    /* subframes 2 (600 bits) and 3 (274 bits) with their checksums */
	bool more, turned;              /* subframe 3 is right, too */
	int errors;                     /* wrong symbols in subframe 2 that were corrected */
};
bool kg_irn_frame(const float *sym, struct kg_irn_frame *f);

struct kg_irnnav {
	int prn;
	double at, freq, phase, start, pull;    /* the next period; beside KG_IF, Hz; turns */
	double power, noise, cn0;
	int64_t n;
	int place, have;                /* the next period is this one of the 1800; so many symbols without a gap since the frame began */
	bool locked, lost;
	float first[IRN_FIRST][2][2], sym[1800];
	double begin;                   /* the tick when the frame began */
	unsigned good, bad;
	void (*message)(void *arg, int prn, double tick, const struct kg_irn_frame *f);       /* tick: when it began */
	void *arg;
};
void kg_irnnav_start(struct kg_irnnav *s, int prn, double tick, double freq);
double kg_irnnav_place(const struct kg_irnnav *s);     /* the tick when the next period begins */
void kg_irnnav_feed(struct kg_irnnav *s, const uint8_t *raw, uint64_t mask, uint64_t end);
#endif
