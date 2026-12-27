/* SPDX-License-Identifier: MIT */
#ifndef RAW_H
#define RAW_H
#include "kgnss.h"
/* The measurements as Android's GnssMeasurement wants them: every satellite with its own time of arrival, nothing corrected */
enum { RAW_CODE = 1 << 0, RAW_GAL_CODE = 1 << 10, RAW_GAL_SECOND_CODE = 1 << 11, RAW_BIT = 1 << 1, RAW_SUBFRAME = 1 << 2, RAW_TOW = 1 << 3, RAW_SYMBOL = 1 << 5, RAW_STRING = 1 << 6, RAW_TOD = 1 << 7,
       RAW_D2_BIT = 1 << 8, RAW_D2_SUBFRAME = 1 << 9, RAW_SBAS_SYNC = 1 << 13, RAW_TOW_KNOWN = 1 << 14, RAW_TOD_KNOWN = 1 << 15, RAW_SECOND_CODE = 1 << 16 };
struct kg_raw {
	int num;                        /* the satellite as the core numbers it */
	double offset;                  /* ns: received so long after the time of the clock below */
	int64_t sent;                   /* ns: time of the week (GPS, BeiDou) or of the day in Moscow (GLONASS) by the satellite's clock */
	double sent_unc;                /* ns */
	uint32_t state;                 /* RAW_... */
	bool phase;                     /* the next two are good */
	double range, range_unc;        /* m: change of the distance by the phase of the carrier. The unknown sign of the symbols leaves half a wavelength open */
	double cn0, rate, rate_unc, freq;       /* dB-Hz; m/s, positive: goes away, with the error of our clock in it; Hz */
};
struct kg_raw_clock {
	int64_t ns;                     /* our clock, runs on from the start of the core */
	bool full;                      /* the rest is known: GPS time (since 1980) = ns - full_bias - bias */
	int64_t full_bias;
	double bias, bias_unc;          /* ns */
	double drift, drift_unc;        /* ns per s, positive: our clock is fast */
	int leap;                       /* GPS - UTC, s; 0: unknown */
};
int kg_raw(const struct kg_engine *e, struct kg_raw_clock *c, struct kg_raw *out, int max);
#endif
