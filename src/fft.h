/* SPDX-License-Identifier: MIT */
#ifndef KG_FFT_H
#define KG_FFT_H
#include <stdbool.h>
enum { NFFT = 2048 };
extern float kg_fft_cos[NFFT], kg_fft_sin[NFFT];        /* of a turn in NFFT steps; sin: negative */
void kg_fft_init(void);
void kg_fft(float *xr, float *xi, float *yr, float *yi, bool inverse);        /* NFFT points, not scaled; x and y are both used, the result is in x */
void kg_fft_big(int size, const float *tc, const float *ts, float *xr, float *xi, float *yr, float *yi, bool inverse);     /* tc, ts: tables of the same kind with 'size' entries */
#endif
