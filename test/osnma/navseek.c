/* usage: navseek RAW PRN... : finds the satellites in a recording without help, then reads their messages */
#include "galnav.c"
#include <complex.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
enum { M = 32768, N4 = 16369 };
typedef float complex cf;
static cf W[M / 2];
static void fft(cf *a) { for (int i = 1, j = 0; i < M; i++) { int b = M >> 1; for (; j & b; b >>= 1) j ^= b; j ^= b; if (i < j) { cf t = a[i]; a[i] = a[j]; a[j] = t; } } for (int l = 2; l <= M; l <<= 1) for (int i = 0; i < M; i += l) for (int k = 0; k < l / 2; k++) { cf u = a[i + k], v = a[i + k + l / 2] * W[M / l * k]; a[i + k] = u + v; a[i + k + l / 2] = u - v; } }
static int show = 1, npage; static uint8_t raw[1 << 26];
static void page(void *a, int prn, int64_t ms, const uint8_t b[29]) { (void)a; unsigned long long o = 0; for (int i = 132; i < 172; i++) o = o << 1 | (b[i >> 3] >> (7 - (i & 7)) & 1); npage++; if (show) { printf("   E%02d at %6.2f s: word %2d, checksum right, OSNMA %010llx\n", prn, ms * 1e-3, b[0] & 63, o); } }
static int selftest(void) { /* a page part with known bits: encoded, spread, decoded */
	uint8_t in[15], out[15]; float y[240]; unsigned r = 1; for (int i = 0; i < 15; i++) in[i] = (r = r * 1103515245 + 12345) >> 16; in[14] &= 0xc0; int st = 0;
	for (int i = 0; i < 120; i++) { int u = in[i >> 3] >> (7 - (i & 7)) & 1, g = u << 6 | st, a = __builtin_parity(g & 0171), b = !__builtin_parity(g & 0133); y[2 * i % 8 * 30 + 2 * i / 8] = a ? -1 : 1; y[(2 * i + 1) % 8 * 30 + (2 * i + 1) / 8] = b ? -1 : 1; st = g >> 1; }
	viterbi(y, out); return memcmp(in, out, 15); }
int main(int c, char **v)
{
	if (selftest()) puts("DECODER WRONG");
	static const float lev[4] = { 1, 3, -1, -3 }; static cf x[M], y[M], R[M]; static float T[N4 + 1]; FILE *f = fopen(v[1], "rb"); int ch; size_t n;
	while ((ch = getc(f)) != '\n' && ch != EOF) ;
	n = fread(raw, 1, sizeof raw, f); for (int i = 0; i < M / 2; i++) W[i] = cexpf(-2 * (float)M_PI * I * i / M);
	int lo = atoi(getenv("LO")), hi = atoi(getenv("HI")); setvbuf(stdout, 0, _IOLBF, 0); for (int q = 2; q < c; q++) {
		int prn = atoi(v[q]), bi = 0, bf = 0; int8_t code[HALF]; double best = 0, per = PERIOD / 4; fill(code, e1c[prn - 1]);
		for (int i = 0; i < M; i++) R[i] = i < N4 ? code[(int)fmin(i / per * HALF, HALF - 1)] : 0;
		fft(R); for (int i = 0; i < M; i++) R[i] = conjf(R[i]);
		for (int d = lo; d <= hi; d += 125) {
			memset(T, 0, sizeof T); double L = per * (1 + d / FREQL1);
			for (int m = 0; m < 125; m++) {
				size_t a = (size_t)(m * L + .5); double st = (KG_IF + d) / FS;
				cf rot = cexp(-2 * M_PI * I * st), p = 1; for (int i = 0; i < M; i++) { uint8_t b = raw[a + i]; x[i] = (lev[b & 3] + lev[b >> 4 & 3] + I * (lev[b >> 2 & 3] + lev[b >> 6 & 3])) * p; p *= rot; if (!(i & 1023)) p /= cabsf(p); }
				fft(x); for (int i = 0; i < M; i++) y[i] = conjf(x[i] * R[i]); fft(y); for (int i = 0; i < N4; i++) T[i] += crealf(y[i]) * crealf(y[i]) + cimagf(y[i]) * cimagf(y[i]);
			}
			double s = 0, s2 = 0; int mi = 0; for (int i = 0; i < N4; i++) { s += T[i]; s2 += (double)T[i] * T[i]; if (T[i] > T[mi]) mi = i; }
			s /= N4; double z = (T[mi] - s) / sqrt(s2 / N4 - s * s); if (z > best) { best = z; bi = mi; bf = d; }
		}
		printf("E%02d: %.1f sigma at %d Hz, byte %d\n", prn, best, bf, bi); if (best < 6.5) continue;
		static float z[500][2]; double len = PERIOD * (1 + bf / FREQL1), at = 4.0 * bi; int K = 500, k0 = 0; double df = 0, top = 0;
		if (at < 100) at += len;
		{ double ph = 0; for (int k = 0; k < K; k++) { float o[4][2]; sums(raw, (1 << 26) - 1, prn, at + k * len, len, ph, KG_IF + bf, o); z[k][0] = o[1][0]; z[k][1] = o[1][1]; ph += (KG_IF + bf) / KG_TICK * len; ph -= floor(ph); } }
		for (int o = 0; o < 25; o++) for (double g = -100; g <= 100; g += 2) { double e = 0; for (int b = 0; b + 50 <= K; b += 25) { double complex s = 0; for (int j = 0; j < 25; j++) { int k = b + 25 - o + j; s += (z[k][0] + I * z[k][1]) * (CS25 >> (27 - j) & 1 ? -1 : 1) * cexp(-2 * M_PI * I * g * 4e-3 * j); } e += creal(s) * creal(s) + cimag(s) * cimag(s); } if (e > top) { top = e; k0 = o; df = g; } }
		printf("   finer: %.0f Hz, second code begins %d periods later\n", bf + df, (25 - k0) % 25);
		double fr = bf + df, l2 = PERIOD * (1 + fr / FREQL1), start = at + (25 - k0) * l2;
		int bt = 0, bn = -1; static struct kg_galnav s; show = 0;
		for (int t = 0; t < 10; t++) { npage = 0; s.page = page; kg_galnav_start(&s, prn, start, fr, t * 100); kg_galnav_feed(&s, raw, (1 << 26) - 1, n); if (npage > bn) { bn = npage; bt = t; } }
		/* SYNCSTAT: the pattern 0101100000 at each of the 250 places */
		{ static float d[4000]; int nd = 0; s.page = 0; kg_galnav_start(&s, prn, start, fr, 0); size_t e = 0; int64_t l = 0; for (; e <= n && nd < 3800; e += 16369) { kg_galnav_feed(&s, raw, (1 << 26) - 1, e); while (l < s.ms) { d[nd++] = s.sym[l / 4 % 250]; l += 4; } }
		  static const int pat[10] = { 1, -1, 1, -1, -1, 1, 1, 1, 1, 1 }; double bestm = 0, ss = 0, rms = 0; int bp = 0; for (int i = 0; i < nd; i++) rms += d[i] * d[i]; rms = sqrt(rms / nd); for (int o = 0; o < 250; o++) { double m = 0; int r = 0; for (int a = o; a + 10 <= nd; a += 250, r++) for (int j = 0; j < 10; j++) m += d[a + j] * pat[j]; m /= rms * sqrt(r * 10); ss += m * m; if (fabs(m) > fabs(bestm)) { bestm = m; bp = o; } } printf("   sync %+.1f sigma at symbol %d (rms of all %.1f), symbols rms %.0f\n", bestm, bp, sqrt(ss / 250), rms); }
		show = 1; s.page = page; kg_galnav_start(&s, prn, start, fr, bt * 100); clock_t t0 = clock(); kg_galnav_feed(&s, raw, (1 << 26) - 1, n);
		printf("   %d periods in %.2f s, C/N0 of the pilot %.1f, E/P/L %.0f %.0f %.0f, noise %.0f, %.1f Hz, pages %u right, %u wrong\n", s.n, (double)(clock() - t0) / CLOCKS_PER_SEC, s.cn0, s.early, s.pilot, s.late, sqrt(s.noise), s.freq, s.pages, s.bad);
	}
}
