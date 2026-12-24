/* SPDX-License-Identifier: MIT */
/* kgnss: runs the core from the command line. Needs the modem started and nobody else on /dev/gnss_ipc.
 * usage: kgnss FIRMWARE [-t SECONDS] [-o ORBITS.rnx] [-p LAT LON ALT UNCERTAINTY | -z TIMEZONE] [-c] [-w SAVE.rnx] [-q] */
#include "session.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static bool quiet;
static double t0, first = -1;
static void out(void *a, const char *t) { (void)a; printf("%8.2f %s\n", kg_boottime() - t0, t); fflush(stdout); }
static gtime_t now(void *a)
{
	struct timespec t;
	gtime_t g;

	(void)a;
	clock_gettime(CLOCK_REALTIME, &t);
	g.time = t.tv_sec;
	g.sec = t.tv_nsec * 1e-9;
	return utc2gpst(g);
}
static void epoch(void *a, struct kg_session *s)
{
	char b[400];
	int n = 0, used = 0, known = 0;
	const struct kg_fix *f = &s->eng.fix;

	(void)a;
	for (int i = 0; i < s->eng.nmeas; i++) {
		used += s->eng.meas[i].used;
		known += (s->eng.meas[i].flags & 0x21) == 0x21;
	}
	n = snprintf(b, sizeof(b), "satellites %d, with time %d, used %d;", s->eng.nmeas, known, used);
	for (int i = 0; i < s->eng.nmeas && n < 330; i++)
		n += snprintf(b + n, sizeof(b) - n, " %d:%.0f%s", s->eng.meas[i].num, s->eng.meas[i].cn0, s->eng.meas[i].used ? "*" : "");
	if (!f->valid && n < 360) {
		double unc;

		if (kg_where(&s->eng, &unc))
			snprintf(b + n, sizeof(b) - n, " | position within %.0f km, clock %.0f Hz, time %.2g s", unc / 1000, s->eng.cunc, s->eng.tunc);
	}
	out(NULL, b);
	if (f->valid) {
		if (first < 0) {
			first = kg_boottime() - s->started;
			printf("FIRST POSITION after %.1f s\n", first);
		}
		if (quiet)
			printf("%8.2f position, accuracy %.1f m, height accuracy %.1f m, speed %.2f m/s, clock %.3f ppm%s\n", kg_boottime() - t0, f->hacc, f->vacc, hypot(f->ve, f->vn), f->drift * 1e6, s->eng.still ? ", still" : "");
		else
			printf("%8.2f POS %.7f %.7f %.1f accuracy %.1f m, height %.1f m, speed %.2f m/s, clock %.3f ppm%s\n", kg_boottime() - t0, f->lat, f->lon, f->alt, f->hacc, f->vacc, hypot(f->ve, f->vn), f->drift * 1e6, s->eng.still ? ", still" : "");
	}
	fflush(stdout);
}
int main(int argc, char **argv)
{
	static struct kg_session s = { .fd = -1, .now = now, .log = out, .epoch = epoch };
	const char *save = NULL, *extra = NULL;	/* -x MID:HEX@SECONDS, a raw message for research */
	double seconds = 60;

	t0 = kg_boottime();
	kg_engine_init(&s.eng);
	if (argc < 2 || !kg_session_firmware(&s, argv[1])) {
		fprintf(stderr, "usage: kgnss FIRMWARE [-t SECONDS] [-o ORBITS.rnx] [-p LAT LON ALT UNCERTAINTY | -z TIMEZONE] [-c] [-w SAVE.rnx] [-q]\n");
		return 1;
	}
	for (int i = 2; i < argc; i++) {
		if (!strcmp(argv[i], "-t") && i + 1 < argc) seconds = atof(argv[++i]);
		else if (!strcmp(argv[i], "-o") && i + 1 < argc) printf("%d orbits\n", kg_orbits_load(&s.eng.nav, argv[++i], now(NULL)));
		else if (!strcmp(argv[i], "-w") && i + 1 < argc) save = argv[++i];
		else if (!strcmp(argv[i], "-x") && i + 1 < argc) extra = argv[++i];
		else if (!strcmp(argv[i], "-c")) s.chat = true;
		else if (!strcmp(argv[i], "-q")) quiet = true;
		else if (!strcmp(argv[i], "-z") && i + 1 < argc) kg_hint_zone(&s.eng, argv[++i]);
		else if (!strcmp(argv[i], "-p") && i + 4 < argc) kg_set_position(&s.eng, atof(argv[i + 1]), atof(argv[i + 2]), atof(argv[i + 3]), atof(argv[i + 4])), i += 4;
	}
	for (int tries = 0; tries < 5 && kg_boottime() - t0 < seconds; tries++) {
		if (!kg_session_start(&s)) {
			sleep(1);
			continue;
		}
		while (kg_boottime() - t0 < seconds && kg_session_step(&s, 500, -1)) {
			unsigned mid, at = 5, x;
			uint8_t b[256];
			size_t n = 0;
			const char *p, *w;

			if (!extra || sscanf(extra, "%x:", &mid) != 1 || !(p = strchr(extra, ':')))
				continue;
			w = strchr(extra, '@');
			if (w)
				at = atoi(w + 1);
			if (kg_boottime() - s.started < at)
				continue;
			for (p++; n < sizeof(b) && *p != '@' && sscanf(p, "%2x", &x) == 1; p += 2)
				b[n++] = x;
			printf("message %#x with %zu bytes: %s\n", mid, n, kg_session_raw(&s, mid, b, n) ? "sent" : "not sent");
			extra = NULL;
		}
	}
	kg_session_stop(&s);
	if (save)
		printf("orbits %s\n", kg_orbits_save(&s.eng.nav, save) ? "saved" : "not saved");
	printf("first position: %.1f s\n", first);
	return first < 0;
}
