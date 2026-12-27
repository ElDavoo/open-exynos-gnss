/* SPDX-License-Identifier: MIT */
/* Fuzzing (libFuzzer) of the answers of a SUPL server. First byte: bit 0: a whole message, else only the orbits. usage: see scripts/fuzz.sh */
#include "../src/supl.c"
int LLVMFuzzerTestOneInput(const uint8_t *d, size_t n)
{
	static struct kg_orbits o;
	bool last;
	gtime_t now = epoch2time((double[]){ 2026, 12, 24, 17, 5, 0 });

	if (!n)
		return 0;
	memset(&o, 0, sizeof(o));
	if (*d & 1) {
		struct bits b = { (uint8_t *)d + 1, (n - 1) * 8, 0, false };
		struct slp slp = { 0 };

		open_message(&b, &slp);
	} else if (kg_lpp_decode(d + 1, n - 1, now, &o, &last) > 0) {
		for (int i = 0; i < o.n; i++)
			if (o.eph[i].sat < 1 || o.eph[i].sat > MAXSAT)
				abort();
	}
	return 0;
}
