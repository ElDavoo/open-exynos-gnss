/* usage: vec FILE.csv [-k ID POINT] [-m ROOT] [-f PRN WORD (forge)] */
#include "osnma.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned ok[37][3], bad[37][3], whole;
static void ev(void *a, const struct kg_osnma_event *e) { int k = e->adkd == 0 ? 0 : e->adkd == 4 ? 1 : 2; (void)a; e->genuine ? ok[e->prn][k]++ : (bad[e->prn][k]++, whole += e->whole); }
static int hex(const char *s, uint8_t *o, int n) { for (int i = 0; i < n; i++) { unsigned v; if (sscanf(s + 2 * i, "%2x", &v) != 1) return 0; o[i] = v; } return 1; }
int main(int c, char **v)
{
	struct kg_osnma *o = kg_osnma_new(ev, 0); char l[400]; FILE *f = fopen(v[1], "r"); uint8_t b[67], p[30]; int fp = 0, fw = 0, tow, wn, prn;
	for (int i = 2; i < c; i++) { if (!strcmp(v[i], "-k")) { int id = atoi(v[++i]), n = strlen(v[++i]) / 2; hex(v[i], b, n); if (!kg_osnma_key(o, id, b, n)) printf("key %d REFUSED\n", id); } else if (!strcmp(v[i], "-m")) { hex(v[++i], b, 32); kg_osnma_tree(o, b); } else if (!strcmp(v[i], "-f")) { fp = atoi(v[++i]); fw = atoi(v[++i]); } }
	while (fgets(l, sizeof l, f)) {
		char h[80]; uint8_t q[29] = { 0 };
		if (sscanf(l, "%d,%d,%d,%60s", &tow, &wn, &prn, h) != 4 || !hex(h, p, 30)) continue;
		for (int i = 0; i < 228; i++) { int k = i < 114 ? i : i + 6; if (p[k >> 3] >> (7 - (k & 7)) & 1) q[i >> 3] |= 0x80 >> (i & 7); }
		if (prn == fp && (q[0] & 63) == fw) { uint32_t r = 0; q[8] ^= 4; for (int i = 0; i < 196; i++) { r ^= (uint32_t)(q[i >> 3] >> (7 - (i & 7)) & 1) << 23; r = r & 0x800000 ? (r << 1 ^ 0x1864cfb) & 0xffffff : r << 1; } for (int i = 0; i < 24; i++) { int k = 196 + i; q[k >> 3] &= ~(0x80 >> (k & 7)); if (r >> (23 - i) & 1) q[k >> 3] |= 0x80 >> (k & 7); } }
		kg_osnma_page(o, prn, wn, tow - 1, q);
	}
	const struct kg_osnma_count *n = kg_osnma_counts(o);
	printf("status %d; pages %u + %u bad, roots %u + %u bad, keys %u + %u bad, new public %u, tags GOOD %u, bad %u (whole %u), dummies %u, macseq bad %u\n", kg_osnma_status(o), n->pages, n->bad_pages, n->roots, n->bad_roots, n->keys, n->bad_keys, n->publics, n->tags, n->bad_tags, whole, n->dummies, n->macseq_bad);
	if (fp) for (int i = 1; i <= 36; i++) if (bad[i][0] + bad[i][1] + bad[i][2]) printf("  E%02d: orbit %u good %u bad, times %u/%u, late key %u/%u\n", i, ok[i][0], bad[i][0], ok[i][1], bad[i][1], ok[i][2], bad[i][2]);
	return 0;
}
