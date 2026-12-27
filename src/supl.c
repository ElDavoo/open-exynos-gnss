// SPDX-License-Identifier: MIT
/*
 * A small SUPL 2.0 client (OMA-TS-ULP-V2_0, with LPP, 3GPP TS 37.355) that only wants the orbits of the satellites: GPS, Galileo, GLONASS and BeiDou in one answer of 8 KB.
 *
 * Privacy: the usual clients send the mobile phone cell and the number of the SIM card. Servers send the orbits of all satellites whatever the cell is, so this one
 * always sends the same invented cell and number, and never the position. The server only sees the IP address.
 *
 * The messages are in ASN.1 with unaligned packed encoding (UPER): bit fields without any names or lengths, so a reader needs only the order and the ranges.
 * TLS comes from the libssl of the device (BoringSSL on Android, OpenSSL elsewhere), loaded when it is needed.
 */
#include <dlfcn.h>
#include <errno.h>
#include <math.h>
#include <netdb.h>
#include <poll.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include "supl.h"

#define TIMEOUT 10                      /* s, for each step */
#define MAXMSG  32768
#define P2_34 (P2_33 / 2)
#define P2_46 (P2_40 / 64)
#define P2_59 (P2_55 / 16)
#define P2_66 (P2_55 / 2048)

struct bits { uint8_t *d; size_t n, at; bool bad; };    /* n and at in bits */

static uint32_t get(struct bits *b, int n)
{
	uint32_t v = 0;

	if (b->bad || b->n - b->at < (size_t)n) {
		b->bad = true;
		return 0;
	}
	for (; n; n--, b->at++)
		v = v << 1 | (b->d[b->at / 8] >> (7 - b->at % 8) & 1);
	return v;
}
static double get_signed(struct bits *b, int n) { return (double)get(b, n) - (double)(1ull << (n - 1)); }   /* sent as the distance from the lowest value */
static void put(struct bits *b, uint32_t v, int n)
{
	if (b->n - b->at < (size_t)n) {
		b->bad = true;
		return;
	}
	for (n--; n >= 0; n--, b->at++)
		if (v >> n & 1)
			b->d[b->at / 8] |= 0x80 >> b->at % 8;
}
static void copy(struct bits *to, struct bits *from, size_t n)
{
	for (; n && !from->bad && !to->bad; n--)
		put(to, get(from, 1), 1);
}

/* ---- the messages to the server ---- */
struct slp { uint8_t d[256]; size_t n; };                /* the number of the session on the server, as it came, in bits */

/* What follows the head never changes, made with tools/supl-request.py: START and POS INIT say "GNSS with LPP, the device calculates" and the invented cell, POS INIT also what we want */
static const uint8_t start[25] = {
	0x14, 0x00, 0x20, 0xc8, 0x80, 0x5e, 0x00, 0x42, 0xf0, 0x0c, 0x00, 0x82, 0x06, 0x0c, 0x04, 0x00, 0x00, 0x00, 0x40, 0x10, 0x00, 0x10, 0x00, 0x12,
	0x00,
};
static const uint8_t posinit[81] = {
	0x12, 0x80, 0x04, 0x19, 0x10, 0x0b, 0xc0, 0x08, 0x5e, 0x01, 0x80, 0x10, 0x40, 0xc1, 0x80, 0x80, 0x00, 0x00, 0x08, 0x02, 0x00, 0x02, 0x00, 0x02,
	0x48, 0x03, 0x64, 0x00, 0x19, 0x69, 0x01, 0x00, 0x08, 0x11, 0x89, 0x06, 0x10, 0x00, 0x87, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xf8, 0x40,
	0x1a, 0x1f, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xe1, 0x04, 0x88, 0x7f, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x82, 0x02, 0x01, 0x0f,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xf0, 0x00,
};

static size_t make(uint8_t *d, size_t room, const struct slp *slp, int message)
{
	struct bits b = { d, room * 8, 0, false }, s = { (uint8_t *)slp->d, slp->n, 0, false }, body = { (uint8_t *)(message == 1 ? start : posinit), 0, 0, false };
	size_t n;

	memset(d, 0, room);
	put(&b, 0, 16);                 /* the length, at the end */
	put(&b, 2, 8); put(&b, 0, 8); put(&b, 0, 8);    /* version 2.0.0 */
	put(&b, 1, 1);
	put(&b, slp->n > 0, 1);
	put(&b, 1, 16);                 /* our number of the session */
	put(&b, 3, 4);                  /* "IMSI": invented */
	for (int i = 0; i < 8; i++)
		put(&b, i < 2 ? 0x00 : 0x11, 8);
	copy(&b, &s, slp->n);
	put(&b, message, 4);
	body.n = message == 1 ? sizeof(start) * 8 : message == 3 ? sizeof(posinit) * 8 : 0;
	copy(&b, &body, body.n);
	if (message == 5)               /* END */
		put(&b, 0, 4);
	n = (b.at + 7) / 8;
	d[0] = n >> 8;
	d[1] = n;
	return b.bad ? 0 : n;
}

/* ---- the messages from the server ---- */
static int address(struct bits *b)      /* skips an SLPAddress */
{
	if (get(b, 1))
		return -1;
	if (!get(b, 1)) {
		for (int n = get(b, 1) ? 16 : 4; n; n--)
			get(b, 8);
	} else {
		for (int n = get(b, 8) + 1; n; n--)
			get(b, 6);
	}
	return b->bad ? -1 : 0;
}
static int open_message(struct bits *b, struct slp *slp)        /* returns its kind */
{
	bool set, server;

	get(b, 16); get(b, 24);
	set = get(b, 1);
	server = get(b, 1);
	if (set) {
		get(b, 16);
		if (get(b, 1))
			return -1;
		switch (get(b, 3)) {
		case 0: case 1: case 3: get(b, 32); get(b, 32); break;
		case 2: get(b, 32); get(b, 2); break;
		default: return -1;
		}
	}
	if (server) {
		struct bits from = *b, to = { slp->d, sizeof(slp->d) * 8, 0, false };

		get(b, 32);
		if (address(b))
			return -1;
		memset(slp->d, 0, sizeof(slp->d));
		copy(&to, &from, b->at - from.at);
		slp->n = to.bad ? 0 : to.at;
	}
	if (get(b, 1))
		return -1;
	return b->bad ? -1 : (int)get(b, 3);
}
/*
 * LPP. A SEQUENCE with room for later versions begins with a bit that says whether something new is at its end. That comes with its length and can be skipped: so what this program does not
 * know does no harm.
 */
static size_t length(struct bits *b)
{
	if (!get(b, 1))
		return get(b, 7);
	if (!get(b, 1))
		return get(b, 14);
	b->bad = true;                  /* in parts of 16 KB: not here */
	return 0;
}
static void skip(struct bits *b, size_t n)
{
	if (b->bad || b->n - b->at < n)
		b->bad = true;
	else
		b->at += n;
}
static void later(struct bits *b, bool some)
{
	int n;
	uint32_t have[2] = { 0 };

	if (!some)
		return;
	if (get(b, 1)) {                /* more than 64 */
		b->bad = true;
		return;
	}
	n = get(b, 6) + 1;
	for (int i = 0; i < n; i++)
		have[i / 32] |= get(b, 1) << i % 32;
	for (int i = 0; i < n && !b->bad; i++)
		if (have[i / 32] >> i % 32 & 1)
			skip(b, length(b) * 8);
}
static int number(struct bits *b)       /* of something that came with a later version */
{
	if (get(b, 1))
		b->bad = true;
	return get(b, 6);
}
#define S(n, scale) (get_signed(b, n) * (scale))
#define U(n, scale) (get(b, n) * (scale))

static void times(eph_t *e, double toc, double toe, gtime_t now, bool bds)
{
	gtime_t t = bds ? gpst2bdt(now) : now;
	int week;
	double tow = bds ? time2bdt(t, &week) : time2gpst(t, &week);

	/* no week comes with an orbit: the nearest one to now */
	week += toe - tow > 302400 ? -1 : toe - tow < -302400 ? 1 : 0;
	e->week = week;
	e->toes = toe;
	e->toe = bds ? bdt2gpst(bdt2time(week, toe)) : gpst2time(week, toe);
	e->toc = bds ? bdt2gpst(bdt2time(week, toc)) : gpst2time(week, toc);
	if (timediff(e->toc, e->toe) > 302400)
		e->toc = timeadd(e->toc, -604800);
	else if (timediff(e->toc, e->toe) < -302400)
		e->toc = timeadd(e->toc, 604800);
	e->ttr = now;
}
/* clock and orbit of a satellite, in the order and with the scales of its own navigation message. True: usable */
static bool satellite(struct bits *b, int sys, struct kg_orbits *o, gtime_t now)
{
	const double sc = PI;
	eph_t e = { 0 };
	geph_t g = { 0 };
	bool x = get(b, 1), y = get(b, 1), z;
	int prn = get(b, 6) + 1, health, iod, kind;
	double toc = -1, toe = -1, a;
	size_t end = 0;

	later(b, y);
	health = get(b, 8);
	iod = get(b, 11);
	/* the clock */
	if (get(b, 1)) {
		kind = 8 + number(b);
		end = length(b) * 8;
		end += b->at;
	} else {
		kind = get(b, 3);
	}
	if (kind == 0) {                /* Galileo: for the pairs E1/E5b (I/NAV, 0) and E1/E5a (F/NAV, 1) */
		for (int n = get(b, 1) + 1; n && !b->bad; n--) {
			bool tgd, id;
			double t, f2, f1, f0, d = 0;
			int sisa, model = 0;

			z = get(b, 1); tgd = get(b, 1); id = get(b, 1);
			t = U(14, 60); f2 = S(6, P2_59); f1 = S(21, P2_46); f0 = S(31, P2_34);
			if (tgd)
				d = S(10, P2_32);
			sisa = get(b, 8);
			if (id)
				model = get(b, 1);
			later(b, z);
			e.tgd[!model] = d;
			if (!model) {
				toc = t; e.f2 = f2; e.f1 = f1; e.f0 = f0; e.sva = sisa;
			}
		}
		e.code = 1 << 0 | 1 << 9;
	} else if (kind == 1) {         /* GPS */
		z = get(b, 1);
		toc = U(16, 16); e.f2 = S(8, P2_55); e.f1 = S(16, P2_43); e.f0 = S(22, P2_31); e.tgd[0] = S(8, P2_31);
		later(b, z);
	} else if (kind == 3) {         /* GLONASS */
		bool delta;

		z = get(b, 1); delta = get(b, 1);
		g.taun = S(22, P2_30); g.gamn = S(11, P2_40);
		if (delta)
			g.dtaun = S(5, P2_30);
		later(b, z);
	} else if (kind == 8) {         /* BeiDou */
		get(b, 1);
		e.iodc = get(b, 5); toc = U(17, 8); e.f0 = S(24, P2_33); e.f1 = S(22, P2_50); e.f2 = S(11, P2_66); e.tgd[0] = S(10, 1e-10);
	} else if (!end) {
		b->bad = true;
	}
	if (end && !b->bad)
		skip(b, end > b->at ? end - b->at : 0);
	/* the orbit */
	end = 0;
	if (get(b, 1)) {
		kind = kind << 4 | (8 + number(b));
		end = length(b) * 8;
		end += b->at;
	} else {
		kind = kind << 4 | get(b, 3);
	}
	if (kind == 0x00) {
		z = get(b, 1);
		toe = U(14, 60); e.omg = S(32, P2_31 * sc); e.deln = S(16, P2_43 * sc); e.M0 = S(32, P2_31 * sc); e.OMGd = S(24, P2_43 * sc); e.e = U(32, P2_33); e.idot = S(14, P2_43 * sc); a = U(32, P2_19);
		e.i0 = S(32, P2_31 * sc); e.OMG0 = S(32, P2_31 * sc); e.crs = S(16, P2_5); e.cis = S(16, P2_29); e.cus = S(16, P2_29); e.crc = S(16, P2_5); e.cic = S(16, P2_29); e.cuc = S(16, P2_29);
		e.A = a * a; e.iode = e.iodc = iod;
		later(b, z);
	} else if (kind == 0x11) {
		bool more;

		z = get(b, 1); more = get(b, 1);
		e.sva = get(b, 4); e.fit = get(b, 1) ? 0 : 4;
		toe = U(16, 16); e.omg = S(32, P2_31 * sc); e.deln = S(16, P2_43 * sc); e.M0 = S(32, P2_31 * sc); e.OMGd = S(24, P2_43 * sc); e.e = U(32, P2_33); e.idot = S(14, P2_43 * sc); a = U(32, P2_19);
		e.i0 = S(32, P2_31 * sc); e.OMG0 = S(32, P2_31 * sc); e.crs = S(16, P2_5); e.cis = S(16, P2_29); e.cus = S(16, P2_29); e.crc = S(16, P2_5); e.cic = S(16, P2_29); e.cuc = S(16, P2_29);
		e.A = a * a; e.iodc = iod; e.iode = iod & 0xff;
		if (more) {
			e.code = get(b, 2); e.flag = get(b, 1);
			skip(b, 23 + 24 + 24 + 16 + 5);
		}
		later(b, z);
	} else if (kind == 0x33) {
		z = get(b, 1);
		g.age = get(b, 5); get(b, 2); get(b, 1); get(b, 2);
		for (int i = 0; i < 3; i++) {
			g.pos[i] = S(27, P2_11 * 1e3); g.vel[i] = S(24, P2_20 * 1e3); g.acc[i] = S(5, P2_30 * 1e3);
		}
		later(b, z);
	} else if (kind == 0x88) {
		get(b, 1);
		e.iode = get(b, 5); e.sva = get(b, 4); toe = U(17, 8); a = U(32, P2_19); e.e = U(32, P2_33); e.omg = S(32, P2_31 * sc); e.deln = S(16, P2_43 * sc); e.M0 = S(32, P2_31 * sc);
		e.OMG0 = S(32, P2_31 * sc); e.OMGd = S(24, P2_43 * sc); e.i0 = S(32, P2_31 * sc); e.idot = S(14, P2_43 * sc); e.cuc = S(18, P2_31); e.cus = S(18, P2_31); e.crc = S(18, P2_6); e.crs = S(18, P2_6);
		e.cic = S(18, P2_31); e.cis = S(18, P2_31); e.A = a * a;
	} else if (!end) {
		b->bad = true;          /* its length is not known */
	}
	if (end && !b->bad)
		skip(b, end > b->at ? end - b->at : 0);
	later(b, x);
	if (b->bad)
		return false;
	if (sys == SYS_GLO && kind == 0x33) {
		/* iod: the time, in quarters of an hour of the day in Moscow */
		double tow, day, tod = (iod & 0x7f) * 900 - 10800;
		int week, sat = satno(SYS_GLO, prn);
		gtime_t utc = gpst2utc(now);

		tow = time2gpst(utc, &week);
		day = floor(tow / 86400) * 86400;
		tow -= day;
		tod += tod < tow - 43200 ? 86400 : tod > tow + 43200 ? -86400 : 0;
		g.toe = utc2gpst(gpst2time(week, day + tod));
		g.tof = now;
		g.iode = iod & 0x7f;
		g.svh = health >> 7;
		g.sat = sat;
		g.frq = KG_NOFRQ;
		if (!sat || norm(g.pos, 3) < 2.4e7 || norm(g.pos, 3) > 2.7e7)
			return false;
		o->geph[prn - 1] = g;
		return true;
	}
	if ((sys == SYS_GPS && kind == 0x11) || (sys == SYS_GAL && kind == 0x00) || (sys == SYS_CMP && kind == 0x88)) {
		if (toc < 0 || toe < 0 || toc >= 604800 || toe >= 604800 || e.A < 2.4e7 || e.A > 4.4e7 || e.e > 0.1 || !(e.sat = satno(sys, prn)) || o->n >= (int)(sizeof(o->eph) / sizeof(*o->eph)))
			return false;
		times(&e, toc, toe, now, sys == SYS_CMP);
		e.svh = sys == SYS_CMP ? health >> 7 : sys == SYS_GPS ? health >> 2 : health;
		o->eph[o->n++] = e;
		return true;
	}
	return false;
}
int kg_lpp_decode(const uint8_t *d, size_t len, gtime_t now, struct kg_orbits *o, bool *last)
{
	static const int systems[8] = { SYS_GPS, SYS_SBS, SYS_QZS, SYS_GAL, SYS_GLO };
	struct bits bits = { (uint8_t *)d, len * 8, 0, false }, *b = &bits;
	uint32_t have = get(b, 4), parts, all, c;
	bool x, y, z, xa;
	int got = 0;

	if (have & 8) {                 /* number of the transaction */
		x = get(b, 1);
		get(b, 1); get(b, 1); get(b, 8);
		later(b, x);
	}
	*last = get(b, 1);
	if (have & 4)
		get(b, 8);
	if (have & 2)
		skip(b, get(b, 1) ? 9 : 1);
	if (!(have & 1))
		return b->bad ? -1 : 0;
	if (get(b, 1) || get(b, 4) != 3 || get(b, 1) || get(b, 2))
		return -1;              /* not ProvideAssistanceData */
	get(b, 1);
	parts = get(b, 4);
	if (parts & 8)
		later(b, get(b, 1));
	if (!(parts & 4))
		return b->bad ? -1 : 0;
	get(b, 1);
	all = get(b, 3);
	if (all & 4) {
		x = get(b, 1);
		c = get(b, 4);
		if (c & 0xd)
			return -1;      /* time, place, rotation of the Earth: not asked for */
		if (c & 2) {
			y = get(b, 1);
			c = get(b, 2);
			if (c & 2) {
				static const double k[8] = { P2_30, 7.450580596923828e-09, 5.960464477539063e-08, 5.960464477539063e-08, 2048, 16384, 65536, 65536 };
				double v[8];

				z = get(b, 1);
				get(b, 2);
				for (int i = 0; i < 8; i++)
					v[i] = S(8, k[i]);
				later(b, z);
				if (!b->bad)
					memcpy(o->ion, v, sizeof(v));
			}
			if (c & 1) {    /* NeQuick */
				int flags = 0;

				z = get(b, 1);
				for (int i = 0; i < 5; i++)
					flags += get(b, 1);
				skip(b, 11 + 11 + 14 + flags);
				later(b, z);
			}
			later(b, y);
		}
		later(b, x);
	}
	for (int n = all & 2 ? get(b, 4) + 1 : 0; n && !b->bad; n--) {
		int sys, i;

		xa = get(b, 1);
		c = get(b, 10);
		x = get(b, 1);
		sys = get(b, 1) ? (number(b) == 0 ? SYS_CMP : 0) : systems[get(b, 3)];
		later(b, x);
		if (c & 0x3be)
			return -1;      /* not asked for */
		if (c & 0x40) {
			y = get(b, 1);
			get(b, 1);
			for (i = get(b, 6) + 1; i && !b->bad; i--)
				got += satellite(b, sys, o, now);
			later(b, y);
		}
		if (c & 1) {            /* the channels of GLONASS; GPS: which signals */
			int kind = get(b, 1) ? -1 : (int)get(b, 1);

			if (kind < 0) {
				number(b);
				skip(b, length(b) * 8);
			}
			for (i = kind < 0 ? 0 : get(b, 6) + 1; i && !b->bad; i--) {
				bool chan = false;
				int prn, k = 0;

				x = get(b, 1);
				if (kind)
					chan = get(b, 1);
				y = get(b, 1);
				prn = get(b, 6) + 1;
				later(b, y);
				z = get(b, 1);
				get(b, 8);
				later(b, z);
				if (chan)
					k = (int)get(b, 5) - 7;
				later(b, x);
				if (chan && !b->bad && prn <= NSATGLO && o->geph[prn - 1].sat && k >= -7 && k <= 6)
					o->geph[prn - 1].frq = k;
			}
		}
		later(b, xa);
	}
	return b->bad ? -1 : got;
}
#undef S
#undef U

/* ---- the connection ---- */
struct tls {
	void *lib, *ctx, *ssl;
	int fd;
	int (*read)(void *, void *, int), (*write)(void *, const void *, int);
	void (*free)(void *), (*ctx_free)(void *);
};
static int dial(const char *host, const char *port)
{
	struct addrinfo hint = { .ai_socktype = SOCK_STREAM }, *all, *a;
	struct timeval t = { TIMEOUT, 0 };
	int fd = -1;

	if (getaddrinfo(host, port, &hint, &all))
		return -1;
	for (a = all; a && fd < 0; a = a->ai_next) {
		fd = socket(a->ai_family, a->ai_socktype | SOCK_CLOEXEC, a->ai_protocol);
		if (fd < 0)
			continue;
		setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &t, sizeof(t));         /* for connect(), too */
		setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &t, sizeof(t));
		if (connect(fd, a->ai_addr, a->ai_addrlen)) {
			close(fd);
			fd = -1;
		}
	}
	freeaddrinfo(all);
	return fd;
}
static void hang_up(struct tls *t)
{
	if (t->ssl)
		t->free(t->ssl);
	if (t->ctx)
		t->ctx_free(t->ctx);
	if (t->fd >= 0)
		close(t->fd);
	/* the library stays loaded: it does not like to be unloaded */
}
static const char *tls_open(struct tls *t, const char *host)
{
	static const char *const libs[] = { "libssl.so", "libssl.so.3" }, *const certs[] = { "/vendor/etc/supl-ca.pem", "/apex/com.android.conscrypt/cacerts", "/system/etc/security/cacerts", "/etc/ssl/certs/ca-certificates.crt" };
	void *(*method)(void), *(*ctx_new)(void *), *(*ssl_new)(void *);
	int (*verify_from)(void *, const char *, const char *), (*set_fd)(void *, int), (*set_host)(void *, const char *), (*do_connect)(void *), (*sni)(void *, const char *);
	long (*ctrl)(void *, int, long, void *);
	void (*set_verify)(void *, int, void *);
	bool trust = false;

	for (size_t i = 0; !t->lib && i < sizeof(libs) / sizeof(*libs); i++)
		t->lib = dlopen(libs[i], RTLD_NOW | RTLD_LOCAL);
	if (!t->lib)
		return "no libssl";
#define F(p, name) (*(void **)&(p) = dlsym(t->lib, name))
	F(sni, "SSL_set_tlsext_host_name");
	F(ctrl, "SSL_ctrl");
	if (!F(method, "TLS_client_method") || !F(ctx_new, "SSL_CTX_new") || !F(ssl_new, "SSL_new") || !F(verify_from, "SSL_CTX_load_verify_locations") || !F(set_fd, "SSL_set_fd") ||
	    !F(set_host, "SSL_set1_host") || !F(do_connect, "SSL_connect") || !F(set_verify, "SSL_CTX_set_verify") || !F(t->read, "SSL_read") || !F(t->write, "SSL_write") ||
	    !F(t->free, "SSL_free") || !F(t->ctx_free, "SSL_CTX_free") || (!sni && !ctrl))
		return "libssl without the needed functions";
#undef F
	t->ctx = ctx_new(method());
	if (!t->ctx)
		return "no TLS";
	for (size_t i = 0; !trust && i < sizeof(certs) / sizeof(*certs); i++) {
		bool file = strrchr(certs[i], '.') > strrchr(certs[i], '/');

		if (!access(certs[i], R_OK))
			trust = verify_from(t->ctx, file ? certs[i] : NULL, file ? NULL : certs[i]) == 1;
	}
	if (!trust)
		return "no certificates";
	set_verify(t->ctx, 1, NULL);
	t->ssl = ssl_new(t->ctx);
	if (!t->ssl || set_host(t->ssl, host) != 1 || (sni ? sni(t->ssl, host) : ctrl(t->ssl, 55, 0, (void *)host)) != 1 || set_fd(t->ssl, t->fd) != 1)
		return "no TLS";
	return do_connect(t->ssl) == 1 ? NULL : "TLS refused, or a wrong certificate";
}
static bool tell(struct tls *t, const uint8_t *d, size_t n) { return n && t->write(t->ssl, d, n) == (int)n; }
static size_t hear(struct tls *t, uint8_t *d)
{
	size_t have = 0, want = 2;

	while (have < want) {
		int n = t->read(t->ssl, d + have, want - have);

		if (n <= 0)
			return 0;
		have += n;
		if (have == 2 && want == 2) {
			want = d[0] << 8 | d[1];
			if (want < 8 || want > MAXMSG)
				return 0;
		}
	}
	return have;
}
int kg_supl(const char *server, gtime_t now, struct kg_orbits *o, char *why, size_t whylen)
{
	struct tls t = { .fd = -1 };
	struct slp slp = { .n = 0 };
	char host[128], *port;
	uint8_t *in = malloc(MAXMSG), *pay = malloc(MAXMSG), out[512];
	const char *e = NULL;
	bool last = false;
	int n = 0;

	memset(o, 0, sizeof(*o));
	snprintf(host, sizeof(host), "%s", server);
	port = strrchr(host, ':');
	if (port)
		*port++ = 0;
	if (!in || !pay)
		e = "no memory";
	else if ((t.fd = dial(host, port ? port : "7275")) < 0)
		e = "no connection";
	else
		e = tls_open(&t, host);
	if (!e && !tell(&t, out, make(out, sizeof(out), &slp, 1)))
		e = "sending failed";
	for (int i = 0; !e && !last && i < 20; i++) {
		size_t len = hear(&t, in);
		struct bits b = { in, len * 8, 0, false };
		int kind = len ? open_message(&b, &slp) : -1;

		if (kind == 2) {                /* RESPONSE */
			if (!tell(&t, out, make(out, sizeof(out), &slp, 3)))
				e = "sending failed";
		} else if (kind == 4) {         /* POS */
			get(&b, 2);
			if (get(&b, 1) != 1 || number(&b) != 0) {       /* what version 2 has added: LPP */
				e = "unknown answer";
				break;
			}
			length(&b);
			get(&b, 1);
			if (get(&b, 2) != 2) {
				e = "an answer without LPP";
				break;
			}
			for (int m = get(&b, 2) + 1; m && !e; m--) {
				size_t l = get(&b, 16) + 1;
				int got = -1;

				if (l <= MAXMSG && !b.bad) {
					for (size_t k = 0; k < l; k++)
						pay[k] = get(&b, 8);
					got = b.bad ? -1 : kg_lpp_decode(pay, l, now, o, &last);
				}
				if (got < 0)
					e = "unknown assistance data";
				else
					n += got;
			}
			if (last && !e)
				tell(&t, out, make(out, sizeof(out), &slp, 5));
		} else if (kind == 5) {
			break;                  /* END */
		} else {
			e = len ? "unknown message" : "no answer";
		}
	}
	hang_up(&t);
	free(in);
	free(pay);
	if (!e && !n)
		e = "the server has no orbits";
	if (e)
		snprintf(why, whylen, "%s", e);
	return n ? n : -1;
}
