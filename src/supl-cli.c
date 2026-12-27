/* SPDX-License-Identifier: MIT */
/*
 * Assisted GPS as a program of its own, for ROMs that forbid the network to the GNSS service:   kgnss-supl [HOST[:PORT] [FILE]]
 * Asks for the current orbits of all satellites and leaves them in the file, by default where the library looks for them. See android/kgnss-supl.rc
 */
#include "session.h"
#include "supl.h"
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <time.h>
#ifdef __ANDROID__
#include <android/log.h>
#define LOG(...) __android_log_print(ANDROID_LOG_INFO, "kgnss-supl", __VA_ARGS__)
#else
#define LOG(...) (printf(__VA_ARGS__), printf("\n"))
#endif

int main(int argc, char **argv)
{
	const char *server = argc > 1 ? argv[1] : "supl.google.com:7275", *file = argc > 2 ? argv[2] : "/data/vendor/gps/download.rnx";
	static struct kg_nav nav;
	static struct kg_orbits o;
	char why[80] = "", tmp[256];
	struct timespec t;
	gtime_t now;
	int n;

	clock_gettime(CLOCK_REALTIME, &t);
	now = utc2gpst((gtime_t){ t.tv_sec, t.tv_nsec * 1e-9 });
	n = kg_supl(server, now, &o, why, sizeof(why));
	if (n <= 0) {
		LOG("no orbits: %s", why);
		return 1;
	}
	kg_nav_init(&nav);
	n = kg_orbits_merge(&nav, &o, now);
	snprintf(tmp, sizeof(tmp), "%s.new", file);
	umask(0007);
	if (!kg_orbits_save(&nav, tmp) || rename(tmp, file)) {
		LOG("%s cannot be written", file);
		return 1;
	}
	LOG("%d orbits", n);
	return 0;
}
