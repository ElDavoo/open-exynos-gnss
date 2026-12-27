/* SPDX-License-Identifier: MIT */
/*
 * Open host software for Samsung's K140 "KEPLER" GNSS core (Exynos 7870).
 * The protocol is described in PROTOCOL.md; orbits and atmosphere come from RTKLIB.
 */
#ifndef KGNSS_H
#define KGNSS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "rtklib.h"

#define KG_TICK 16369000.0              /* receiver clock, Hz */
#define KG_NCO (KG_TICK / 34359738368.0) /* unit of the frequency values, Hz */
#define KG_IF 96250.0                   /* frequency value without Doppler and clock error, Hz */
#define KG_MAXMEAS 40

/* ---- frames (betp.c) ---- */
struct kg_parser { uint8_t buf[16384]; size_t len, done; };      /* done: size of the message returned last */
struct kg_msg { uint16_t proto, mid; const uint8_t *data; size_t len; };
uint32_t kg_crc32(const uint8_t *p, size_t n);
size_t kg_frame(uint8_t *out, size_t cap, uint16_t mid, const void *data, size_t len);
void kg_push(struct kg_parser *p, const uint8_t *d, size_t n);
bool kg_next(struct kg_parser *p, struct kg_msg *m);    /* the message stays valid until the next call */

/* ---- navigation data (nav.c) ---- */
struct kg_words { uint32_t w[10]; uint16_t have, sure; };
struct kg_nav {
	nav_t nav;                      /* one orbit per satellite: eph[sat - 1], geph[slot - 1] */
	struct kg_words gps[NSATGPS][5], qzs[NSATQZS][5], bds[MAXPRNCMP][3];
	bool ours;                      /* the core runs the open firmware, which knows more satellites */
	uint32_t glo[14][4][4];
	double glo_t[14][4];
	eph_t *base;                    /* what the satellites have sent; nav may hold orbits calculated from that */
	geph_t *gbase;
	float sigma[MAXSAT];            /* 0: sent by the satellite; else: calculated, with this error in m */
	double tried[MAXSAT];
	bool pole;                      /* kg_pole is known */
	int glo_slot[14];               /* satellite of a frequency channel, 0 = unknown */
	unsigned good, bad;
	int sbas;                       /* the satellite whose corrections are in nav; 0: none */
	gtime_t sbas_heard;
	/* SLAS of QZSS: which satellites, their orbits, and what each station measured beside the truth */
	struct kg_slas {
		int n, iodp, iodi, prn;
		uint8_t sat[23], ill[23];
		int16_t iod[23];
		gtime_t t_mask, t_iod, heard;
		struct { gtime_t t; int iodp, iodi; bool ill; float prc[23]; } gms[15];         /* NAN: none */
		float where[15][3];             /* degrees, m */
	} slas;
};
/*
 * Numbers of satellites in here: GPS 1-32, NavIC 33-46 (navic.c, the core does not know them), GLONASS 70-83 (its channel + 77), Galileo 84-119 (gal.c, the core does not know them), SBAS 120-138 and 221-240 (sbas.c, neither), BeiDou 139-201, QZSS 211-220 (193-202 + 18). Those are the numbers of the
 * open firmware. The vendor's knows BeiDou only up to 175, and QZSS as 193 and 194
 */
/* SBAS: 120-138, 221-240 for the codes 139-158, 241-249 for 183-191 (L1S of QZSS) */
static inline bool kg_is_sbs(int num) { return (num >= 120 && num <= 138) || (num >= 221 && num <= 249); }
static inline int kg_sbs_prn(int num) { return num > 240 ? num - 58 : num > 138 ? num - 82 : num; }
static inline int kg_sbs_num(int prn) { return prn > 158 ? prn + 58 : prn > 138 ? prn + 82 : prn; }
static inline bool kg_is_irn(int num) { return num >= 33 && num <= 46; }
static inline bool kg_is_glo(int num) { return num >= 70 && num <= 83; }
static inline bool kg_is_gal(int num) { return num >= 84 && num <= 119; }
static inline bool kg_is_bds(int num) { return num >= 139 && num <= 201; }
static inline bool kg_is_qzs(int num) { return num >= 211 && num <= 220; }
static inline int kg_from_core(const struct kg_nav *n, int num) { return !n->ours && num >= 193 && num <= 202 ? num + 18 : num; }
static inline int kg_to_core(const struct kg_nav *n, int num) { return kg_is_gal(num) || kg_is_sbs(num) || kg_is_irn(num) ? 0 : n->ours || num <= 175 ? num : num == 211 || num == 212 ? num - 18 : 0; }      /* 0: it does not know it */
/* What the core adds to the frequency of the other systems, Hz. Measured with the tablet at rest: GPS shows 0 then. BeiDou is received at another place of the spectrum */
static inline double kg_offset(const struct kg_nav *n, int sys)
{
	return sys == SYS_CMP ? KG_IF * (1 - FREQ1_CMP / FREQL1) - (n->ours ? 0 : 5.9) : sys == SYS_GLO && n->ours ? 5.9 : 0;
}
void kg_nav_init(struct kg_nav *n);
void kg_nav_free(struct kg_nav *n);
/* one 0x51 message; now: about the current time. Returns the satellite (RTKLIB number) with a new orbit, or 0 */
void kg_propagate(gtime_t t, double *rs, double dt, double srp);     /* predict.c */
extern double kg_pole[2];
bool kg_find_pole(const eph_t *const *e, int n);
bool kg_state(const void *orbit, bool glo, gtime_t t0, double srp, double *rs);
/* a new orbit for nav.eph or nav.geph has come */
void kg_orbit_new(struct kg_nav *n, int sat);
/* calculates one orbit for now if there is one that has become too old: call it now and then. pos: only visible satellites. Returns the satellite or 0 */
int kg_predict_step(struct kg_nav *n, gtime_t t, const double *pos);
int kg_week(const uint8_t *d, size_t len, int after);
/* the same message as Android wants it, bit by bit as it was sent. False if a word is missing or wrong */
struct kg_page {
	int num;                        /* the satellite as in kg_sat() */
	int frame, sub;                 /* page (GPS and BeiDou: of the 4th and 5th subframe) or -1; subframe, GLONASS: string */
	uint8_t data[112];               /* GPS, QZSS, BeiDou: ten words of 30 bits in the last bits of 4 bytes; GLONASS: 85 bits */
	int len;
};
bool kg_page(const struct kg_nav *n, const uint8_t *d, size_t len, struct kg_page *p);
int kg_nav_message(struct kg_nav *n, const uint8_t *d, size_t len, gtime_t now);
int kg_sat(const struct kg_nav *n, int num);            /* number of the core -> RTKLIB, 0 = unknown */
int kg_num(const struct kg_nav *n, int sat);            /* RTKLIB -> number of the core */
/* two satellites share a GLONASS channel, on opposite sides of the Earth: find the visible one */
void kg_glo_slots(struct kg_nav *n, gtime_t t, const double *pos);
/* A message of an SBAS satellite (250 bits with a right checksum), sent at GPS time t. True if it was used */
bool kg_sbas_message(struct kg_nav *n, int prn, gtime_t t, const uint8_t bits[32]);
/*
 * Corrections of SBAS for the satellites of an epoch at x: moves rs and dts, sets var and ok[i] where there are any. The clocks of SBAS run beside GPS time by some m: what all have in common is
 * taken out, so that satellites with and without corrections fit together. Returns how many, 0: nothing was changed
 */
int kg_sbas_correct(const struct kg_nav *n, const obsd_t *obs, int num, const double *x, double *rs, double *dts, double *var, bool *ok);
/* SLAS of QZSS: what has to be added to the distances instead of the delays by ionosphere and troposphere, NAN: no correction. away: m to the station. Returns how many */
int kg_slas_correct(const struct kg_nav *n, const obsd_t *obs, int num, const double *x, const double *rs, double *prc, double *away);
/* The orbit in a frame of NavIC that began at GPS time t. Returns the satellite */
int kg_irn_orbit(struct kg_nav *n, int prn, gtime_t t, int toi, const uint8_t *orbit);
bool kg_sbas_delay(const struct kg_nav *n, gtime_t t, const double *pos, const double *azel, double *ion);       /* of the ionosphere at L1, m */
bool kg_orbit(const struct kg_nav *n, int sat, gtime_t t);      /* is there a usable orbit? */

/* ---- position (engine.c) ---- */
struct kg_meas {
	int num, sat;
	uint16_t flags;                 /* 0x01 tracked, 0x20 with time, 0x08 read from the satellite and not only assumed */
	double ttx, trx;                /* satellite time as sent; receiver time relative to the epoch; s */
	double freq, cn0;               /* Doppler including the clock error, Hz; dB-Hz */
	double cycles;                  /* carrier wavelengths to add for precise changes */
	double turns;                   /* phase of the carrier as wavelengths of distance, from an unknown start, half ones uncertain; NAN: not locked */
	uint8_t slips;                  /* counts how often it was lost */
	double az, el;                  /* degrees; el < -90: unknown */
	double res, sg;                 /* difference to the filter, and what is expected; m */
	double rr, rs;                  /* range rate left over if the tablet stands still, and what is expected; m/s */
	bool used;
};
struct kg_fix {
	bool valid;
	gtime_t time;                   /* GPS time */
	double lat, lon, alt;           /* degrees, m above the ellipsoid */
	double ve, vn, vu;
	double hacc, vacc, sacc;        /* 68 % */
	double drift;                   /* clock error, relative */
	int used;
	int sbas;                       /* so many with corrections of SBAS */
};
enum { X_P, X_V = 3, X_B = 6, X_D, X_G, X_C, X_N, X_M, KG_SLOTS = 32, KG_NX = X_M + KG_SLOTS };
/* what the filter remembers of a satellite; its error by echoes is the state X_M + slot */
struct kg_slot { int sat; double seen, range; int shift; double turns, rate; uint8_t slips; };     /* the last two: phase of the carrier, and the range rate expected at rest */
struct kg_engine {
	struct kg_nav nav;
	struct kg_meas meas[KG_MAXMEAS];
	int nmeas;
	uint64_t clock;                 /* of the epoch, ticks */
	int gain;                       /* of the receiver, 0 to 31 steps; -1: unknown */
	bool run;                       /* the filter runs */
	bool verified;                  /* a satellite has confirmed the time */
	double x[KG_NX], P[KG_NX][KG_NX];
	uint64_t t0;                    /* the clock and the GPS time that the clock error counts from */
	gtime_t g0;
	double prev, last;              /* time of this epoch and the one before, s since t0 */
	struct kg_slot slot[KG_SLOTS];
	double sa[4][4], sb[4];         /* velocity and clock error from the last seconds alone, to detect standing still */
	bool still;
	int bad, epochs, since;
	struct kg_fix fix;
	double tunc;                    /* before the first position: uncertainty of the time, s */
	double coff, cunc;              /* and of the clock: relative error, Hz at the GPS frequency */
	bool hinted;                    /* position from outside */
	double hint[3], hint_unc;
	double guess[3], guess_unc;     /* the hint narrowed down by the first satellites, for the search; 0: none */
};
void kg_engine_init(struct kg_engine *e);
void kg_engine_free(struct kg_engine *e);
/* the best knowledge of the position (ECEF) and its uncertainty in m; NULL: nothing */
const double *kg_where(const struct kg_engine *e, double *unc);
void kg_set_time(struct kg_engine *e, uint64_t clock, gtime_t t);       /* a rough time from the system */
void kg_set_position(struct kg_engine *e, double lat, double lon, double alt, double unc);
bool kg_engine_epoch(struct kg_engine *e, const uint8_t *d, size_t len);        /* one 0x49 message; true: new position */
/* a satellite seen from p (ECEF): direction, delay with its clock error, frequency without that of the receiver */
struct kg_view { int num; double az, el, delay, freq; };
bool kg_look(const struct kg_engine *e, int sat, gtime_t t, const double *p, struct kg_view *v);
gtime_t kg_time(const struct kg_engine *e, uint64_t clock);             /* .time == 0: unknown */

/* ---- search list (list.c) ---- */
size_t kg_list(const struct kg_engine *e, uint64_t clock, uint8_t seq, uint8_t *out, size_t cap);
#endif
