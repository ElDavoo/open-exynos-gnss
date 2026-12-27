/* SPDX-License-Identifier: MIT */
/* Fuzzing (libFuzzer) of the check of Galileo's signature. usage: see scripts/fuzz.sh
 * Input: a stored state with 364 bytes, whose own checksum is made right, then pages: satellite, seconds later, 25 bytes; the checksum is made right, too */
#include "../src/osnma.c"

static unsigned sink;
static void event(void *a, const struct kg_osnma_event *e) { (void)a; for (int i = 0; e->adkd != 4 && i < 69; i++) sink += e->data[i]; }
int LLVMFuzzerTestOneInput(const uint8_t *d, size_t n)
{
	uint8_t state[SAVED] = { 0 }, pub[33] = { 2 };
	struct kg_osnma *o = kg_osnma_new(event, NULL);
	int64_t t = 1427 * 604800ll;
	char text[260];

	if (n >= SAVED) {
		memcpy(state, d, SAVED);
		memcpy(state, "KGO1", 4);
		for (int i = 0; i < 4; i++) {   /* near the pages, or the way from key to key is long */
			int64_t w = t / 30 - 1 - state[4 + i * ONE + 4] % 8;

			for (int k = 0; k < 8; k++)
				state[4 + i * ONE + 4 + k] = (uint64_t)w >> 8 * k;
		}
		kg_sha256(state, SAVED - 32, state + SAVED - 32);
		kg_osnma_load(o, state, SAVED);
		d += SAVED; n -= SAVED;
	}
	memcpy(pub + 1, state + 100, 32);
	kg_osnma_key(o, state[99] & 15, pub, 33);
	kg_osnma_tree(o, state + 60);
	for (; n >= 27; d += 27, n -= 27) {
		uint8_t p[29] = { 0 };
		uint32_t c;

		memcpy(p, d + 2, 25);
		p[0] &= 0x3f;
		p[14] = (p[14] & ~0x30) | 0x20;
		c = crc24q(p, 196);
		for (int i = 0; i < 24; i++) {
			p[(196 + i) >> 3] &= ~(0x80 >> ((196 + i) & 7));
			if (c >> (23 - i) & 1)
				p[(196 + i) >> 3] |= 0x80 >> ((196 + i) & 7);
		}
		t += d[1] & 63;
		kg_osnma_page(o, d[0] % 40, (int)(t / 604800), (int)(t % 604800), p);
	}
	kg_osnma_text(o, text, sizeof(text));
	sink += kg_osnma_status(o) + text[0] + kg_osnma_save(o, state, sizeof(state));
	kg_osnma_free(o);
	return 0;
}
