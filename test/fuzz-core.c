/* SPDX-License-Identifier: MIT */
/* Fuzzing (libFuzzer) of everything that comes from the core: frames, measurements, navigation messages. usage: see scripts/fuzz.sh
 * Input: first byte: bit 0: raw bytes into the frame parser, else messages as (kind, length low, length high, data); bit 1: our own firmware; bit 2: with orbits, time and position */
#include <unistd.h>
#define usleep(us) ((void)(us))	/* the pauses for the core */
#include "../src/session.c"
#include "../src/raw.h"
#include <stddef.h>
static struct kg_session s;
static struct kg_nav orbits;
static struct kg_raw raw[KG_MAXMEAS];
static volatile unsigned sink;

static void page(void *arg, const struct kg_page *p) { (void)arg; for (int i = 0; i < p->len; i++) sink += p->data[i]; }
static void quiet(void *arg, const char *t) { (void)arg; sink += strlen(t); }
static gtime_t now(void *arg) { (void)arg; return epoch2time((double[]){ 2026, 12, 24, 17, 5, 0 }); }
/* only what messages change: RTKLIB's tables behind it are megabytes */
static void copy(struct kg_nav *to, const struct kg_nav *from)
{
	size_t own = offsetof(struct kg_nav, gps);
	eph_t *base = to->base;
	geph_t *gbase = to->gbase;

	memcpy((char *)to + own, (const char *)from + own, sizeof(*to) - own);
	to->base = base; to->gbase = gbase;
	memcpy(to->nav.eph, from->nav.eph, MAXSAT * sizeof(eph_t));
	memcpy(to->nav.geph, from->nav.geph, NSATGLO * sizeof(geph_t));
	memcpy(to->base, from->base, MAXSAT * sizeof(eph_t));
	memcpy(to->gbase, from->gbase, NSATGLO * sizeof(geph_t));
	memcpy(to->nav.ion_gps, from->nav.ion_gps, sizeof(to->nav.ion_gps));
}
int LLVMFuzzerInitialize(int *argc, char ***argv)
{
	(void)argc; (void)argv;
	kg_engine_init(&s.eng);
	kg_nav_init(&orbits);
	kg_orbits_load(&orbits, "test/orbits.rnx", now(NULL));
	return 0;
}
int LLVMFuzzerTestOneInput(const uint8_t *d, size_t n)
{
	static const uint16_t kinds[8] = { 0x49, 0x51, 0x49, 0x51, 0x34, 0x3e, 0x4d, 0x4e };
	static uint8_t frame[70000];
	struct kg_raw_clock c;
	struct kg_msg m;
	uint8_t how;

	if (!n)
		return 0;
	how = *d++; n--;
	{	/* everything but nav */
		size_t a = offsetof(struct kg_session, eng) + offsetof(struct kg_engine, nav), b = a + sizeof(s.eng.nav);

		memset(&s, 0, a);
		memset((char *)&s + b, 0, sizeof(s) - b);
	}
	s.eng.tunc = 1e9; s.eng.cunc = 2.5e-6 * FREQL1;
	copy(&s.eng.nav, &orbits);
	if (!(how & 4))
		memset(s.eng.nav.nav.eph, 0, MAXSAT * sizeof(eph_t));
	s.eng.nav.ours = s.ours = how & 2;
	s.fd = -1; s.now = now; s.log = quiet; s.page = page; s.chat = true;
	if (how & 4)
		kg_set_position(&s.eng, 45, 9, 100, 8000);
	while (n) {
		size_t k = n;

		if (how & 1) {
			k = k > 700 ? 700 : k;
			kg_push(&s.ps, d, k);
		} else {
			unsigned kind;

			if (n < 3)
				break;
			kind = d[0]; k = d[1] | d[2] << 8;
			d += 3; n -= 3;
			if (k > n)
				k = n;
			kg_push(&s.ps, frame, kg_frame(frame, sizeof(frame), kind < 8 ? kinds[kind] : kind, d, k));
		}
		d += k; n -= k;
		while (kg_next(&s.ps, &m)) {
			/* a copy of exactly that size: reading behind it is an error even if the buffer goes on */
			uint8_t *exact = malloc(m.len + !m.len);

			memcpy(exact, m.data, m.len);
			m.data = exact;
			message(&s, &m);
			if (m.mid == 0x49)
				sink += kg_raw(&s.eng, &c, raw, KG_MAXMEAS);
			free(exact);
		}
	}
	return 0;
}
