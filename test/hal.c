/* SPDX-License-Identifier: MIT */
/*
 * Loads gps.default.so as Android does and prints what apps get: the NMEA sentences (N), the measurements (M), the messages (P) and positions (L).
 * On the device, as root, while no app uses GPS:   hal LIBRARY SECONDS [-p: with the position]
 */
#include <dlfcn.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <hardware/gps.h>

static int open_position;
static int64_t start;
static void location(GpsLocation *l)
{
	const float *more = (const float *)(l + 1);

	printf("L flags %#x, %zu bytes; accuracy %.1f m, vertical %.1f m, speed %.2f m/s +- %.2f\n", l->flags, l->size, l->accuracy, more[0], l->speed, more[1]);
}
static void status(GpsStatus *s) { printf("S %d\n", s->status); }
static void sv(GnssSvStatus *s) { (void)s; }
static void nmea(GpsUtcTime t, const char *s, int n)
{
	char b[200];
	int comma = 0;

	(void)t;
	if (n > (int)sizeof(b) - 1)
		n = sizeof(b) - 1;
	memcpy(b, s, n);
	b[n] = 0;
	b[strcspn(b, "\r\n")] = 0;
	if (!open_position && (!strncmp(b + 3, "GGA", 3) || !strncmp(b + 3, "RMC", 3)))
		for (char *q = b; *q; q++) {
			int at = b[3] == 'G' ? comma - 2 : comma - 3;

			comma += *q == ',';
			if ((at == 0 || at == 2) && *q >= '0' && *q <= '9')
				*q = 'x';
		}
	printf("N %s\n", b);
}
static void caps(uint32_t c) { printf("C capabilities %#x\n", c); }
static void nothing(void) { }
static void info(const GnssSystemInfo *i) { printf("C hardware of %d\n", i->year_of_hw); }
struct job { void (*f)(void *); void *a; };
static void *run(void *p) { struct job j = *(struct job *)p; free(p); j.f(j.a); return NULL; }
static pthread_t thread(const char *n, void (*f)(void *), void *a)
{
	struct job *j = malloc(sizeof(*j));
	pthread_t t;

	(void)n;
	*j = (struct job){ f, a };
	pthread_create(&t, NULL, run, j);
	return t;
}
static void measurements(GnssData *d)
{
	double gain = d->size > sizeof(*d) ? *(double *)(d + 1) : -1;

	if (!start)
		start = d->clock.time_ns;
	for (size_t i = 0; i < d->measurement_count; i++) {
		const GnssMeasurement *m = &d->measurements[i];

		printf("M %.6f %d %d %.4f %#x %.4f %.4f %.3f %.1f %.0f %.0f %lld\n", (d->clock.time_ns - start + m->time_offset_ns) * 1e-9, m->constellation, m->svid, m->accumulated_delta_range_m,
		       m->accumulated_delta_range_state, m->accumulated_delta_range_uncertainty_m, m->pseudorange_rate_mps, m->pseudorange_rate_uncertainty_mps, m->c_n0_dbhz, m->carrier_frequency_hz,
		       gain, (long long)m->received_sv_time_in_ns);
	}
	fflush(stdout);
}
static void message(GnssNavigationMessage *m) { printf("P %d type %#x message %d part %d, %zu bytes\n", m->svid, m->type, m->message_id, m->submessage_id, m->data_length); }
int main(int argc, char **argv)
{
	static GpsCallbacks cb = { .size = sizeof(cb), .location_cb = location, .status_cb = status, .nmea_cb = nmea, .set_capabilities_cb = caps, .acquire_wakelock_cb = nothing,
		.release_wakelock_cb = nothing, .create_thread_cb = thread, .request_utc_time_cb = nothing, .set_system_info_cb = info, .gnss_sv_status_cb = sv };
	static GpsMeasurementCallbacks mc = { .size = sizeof(mc), .gnss_measurement_callback = measurements };
	static GpsNavigationMessageCallbacks nc = { .size = sizeof(nc), .gnss_navigation_message_callback = message };
	void *h = argc > 2 ? dlopen(argv[1], RTLD_NOW) : NULL;
	struct hw_module_t *mod = h ? dlsym(h, HAL_MODULE_INFO_SYM_AS_STR) : NULL;
	struct hw_device_t *dev;
	const GpsInterface *g;

	if (!mod || mod->methods->open(mod, GPS_HARDWARE_MODULE_ID, &dev)) {
		fprintf(stderr, "usage: hal gps.default.so SECONDS [-p]   (%s)\n", h ? "does not open" : argc > 2 ? dlerror() : "no library");
		return 1;
	}
	open_position = argc > 3;
	g = ((struct gps_device_t *)dev)->get_gps_interface((struct gps_device_t *)dev);
	if (g->init(&cb))
		return 1;
	((const GpsMeasurementInterface *)g->get_extension(GPS_MEASUREMENT_INTERFACE))->init(&mc);
	if (argc > 4)
		((const GpsNavigationMessageInterface *)g->get_extension(GPS_NAVIGATION_MESSAGE_INTERFACE))->init(&nc);
	g->set_position_mode(GPS_POSITION_MODE_STANDALONE, GPS_POSITION_RECURRENCE_PERIODIC, 1000, 0, 0);
	g->start();
	sleep(atoi(argv[2]));
	g->stop();
	sleep(1);
	g->cleanup();
	return 0;
}
