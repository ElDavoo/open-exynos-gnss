/* SPDX-License-Identifier: MIT */
/* Fuzzing (libFuzzer) of the answers of a SUPL server. First byte: bit 0: a whole message, else only the orbits. usage: see scripts/fuzz.sh */
#include "../src/supl.c"
int LLVMFuzzerTestOneInput(const uint8_t *d, size_t n)
{
	eph_t eph[MAXPRNGPS];
	double ion[8] = { 0 };
	int ref;
	bool more;
	gtime_t now = epoch2time((double[]){ 2026, 12, 24, 17, 5, 0 });

	if (!n)
		return 0;
	if (*d & 1) {
		struct bits b = { (uint8_t *)d + 1, (n - 1) * 8, 0, false };
		struct slp slp = { 0 };

		open_message(&b, &slp);
	} else {
		int k = kg_supl_decode(d + 1, n - 1, now, eph, 0, ion, &ref, &more);

		if (k > MAXPRNGPS)
			abort();
	}
	return 0;
}
