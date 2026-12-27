/* SPDX-License-Identifier: MIT */
#include "fft.h"
#include <math.h>
#include <string.h>
#define tw_c kg_fft_cos
#define tw_s kg_fft_sin
float tw_c[NFFT], tw_s[NFFT];
void kg_fft_init(void)
{
	for (int i = 0; i < NFFT; i++) {
		tw_c[i] = cos(2 * M_PI * i / NFFT);
		tw_s[i] = -sin(2 * M_PI * i / NFFT);
	}
}
/* Stockham FFT, not scaled; x and y are both used, the result is in x. size: 2, 8, 32, ... 2048, ... 32768 */
void kg_fft_big(int size, const float *tc, const float *ts, float *xr, float *xi, float *yr, float *yi, bool inverse)
{
	float *ar = inverse ? xi : xr, *ai = inverse ? xr : xi, *br = inverse ? yi : yr, *bi = inverse ? yr : yi, *t;

	for (int n = size, s = 1; n > 1; n /= 2, s *= 2) {
		int m = n / 2;

		for (int p = 0; p < m; p++) {
			float c = tc[p * s], d = ts[p * s];
			const float *restrict pr = ar + s * p, *restrict pi = ai + s * p, *restrict qr = ar + s * (p + m), *restrict qi = ai + s * (p + m);
			float *restrict ur = br + 2 * s * p, *restrict ui = bi + 2 * s * p, *restrict vr = br + s * (2 * p + 1), *restrict vi = bi + s * (2 * p + 1);

			for (int q = 0; q < s; q++) {
				float dr = pr[q] - qr[q], di = pi[q] - qi[q];

				ur[q] = pr[q] + qr[q];
				ui[q] = pi[q] + qi[q];
				vr[q] = dr * c - di * d;
				vi[q] = dr * d + di * c;
			}
		}
		t = ar; ar = br; br = t;
		t = ai; ai = bi; bi = t;
	}
	/* an odd number of steps: the result is in the other pair */
	memcpy(xr, yr, size * sizeof(float));
	memcpy(xi, yi, size * sizeof(float));
}
void kg_fft(float *xr, float *xi, float *yr, float *yi, bool inverse) { kg_fft_big(NFFT, tw_c, tw_s, xr, xi, yr, yi, inverse); }
