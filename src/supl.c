// SPDX-License-Identifier: MIT
/*
 * A small SUPL 1.0 client (OMA-TS-ULP-V1_0, with RRLP, 3GPP TS 44.031) that only wants the orbits of the GPS satellites.
 *
 * Privacy: the usual clients send the mobile phone cell and the number of the SIM card. Servers send the orbits of all satellites whatever the cell is, so this one
 * always sends the same invented cell and number, and never the position. The server only sees the IP address.
 *
 * The messages are in ASN.1 with unaligned packed encoding (UPER): bit fields without any names or lengths, so a reader needs only the order and the ranges.
 * TLS comes from the libssl of the device (BoringSSL on Android, OpenSSL elsewhere), loaded when it is needed.
 */
#include <dlfcn.h>
#include <errno.h>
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
#define MAXMSG  16384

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

static void head(struct bits *b, const struct slp *slp, int message)
{
	struct bits s = { (uint8_t *)slp->d, slp->n, 0, false };

	put(b, 0, 16);                  /* the length, at the end */
	put(b, 1, 8); put(b, 0, 8); put(b, 0, 8);       /* version 1.0.0 */
	put(b, 1, 1);
	put(b, slp->n > 0, 1);
	put(b, 1, 16);                  /* our number of the session */
	put(b, 3, 4);                   /* "IMSI": invented */
	for (int i = 0; i < 8; i++)
		put(b, i < 2 ? 0x00 : 0x11, 8);
	copy(b, &s, slp->n);
	put(b, message, 4);
}
static void capabilities(struct bits *b)
{
	put(b, 0, 1);
	put(b, 0, 1); put(b, 0x20, 7);  /* technology: A-GPS, the device calculates */
	put(b, 1, 2);                   /* and prefers it */
	put(b, 0, 1); put(b, 2, 3);     /* protocol: RRLP */
}
static void cell(struct bits *b)
{
	put(b, 0, 1);
	put(b, 0, 3);                   /* GSM */
	put(b, 0, 3);
	put(b, 1, 10); put(b, 1, 10); put(b, 1, 16); put(b, 1, 16);     /* country 1, network 1, area 1, cell 1: none that exists */
	put(b, 0, 1); put(b, 1, 2);     /* current */
}
static size_t finish(struct bits *b)
{
	size_t n = (b->at + 7) / 8;

	b->d[0] = n >> 8;
	b->d[1] = n;
	return b->bad ? 0 : n;
}
static size_t make(uint8_t *d, size_t room, const struct slp *slp, int message, int ref)
{
	struct bits b = { d, room * 8, 0, false };

	memset(d, 0, room);
	head(&b, slp, message);
	switch (message) {
	case 1:                         /* START */
		put(&b, 0, 2);
		capabilities(&b);
		cell(&b);
		break;
	case 3:                         /* POS INIT */
		put(&b, 0, 1); put(&b, 8, 4);   /* only with the list of what we want */
		capabilities(&b);
		put(&b, 0, 2);
		put(&b, 0x49, 9);       /* ionosphere, time, orbits */
		cell(&b);
		break;
	case 4:                         /* POS: "got it, go on" */
		put(&b, 0, 2);
		put(&b, 2, 3);
		put(&b, 0, 13);         /* one byte */
		put(&b, ref, 3); put(&b, 3, 4); put(&b, 0, 1);
		break;
	case 5:                         /* END */
		put(&b, 0, 4);
		break;
	}
	return finish(&b);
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
static void orbit(struct bits *b, eph_t *e, gtime_t now)
{
	const double sc = PI;

	memset(e, 0, sizeof(*e));
	e->code = get(b, 2);
	e->sva = get(b, 4);
	e->svh = get(b, 6);
	e->iodc = get(b, 10);
	e->iode = e->iodc & 0xff;
	e->flag = get(b, 1);
	get(b, 23); get(b, 24); get(b, 24); get(b, 16);
	e->tgd[0] = get_signed(b, 8) * P2_31;
	double toc = get(b, 16) * 16.0;
	e->f2 = get_signed(b, 8) * P2_55;
	e->f1 = get_signed(b, 16) * P2_43;
	e->f0 = get_signed(b, 22) * P2_31;
	e->crs = get_signed(b, 16) * P2_5;
	e->deln = get_signed(b, 16) * P2_43 * sc;
	e->M0 = get_signed(b, 32) * P2_31 * sc;
	e->cuc = get_signed(b, 16) * P2_29;
	e->e = get(b, 32) * P2_33;
	e->cus = get_signed(b, 16) * P2_29;
	double a = get(b, 32) * P2_19;
	e->A = a * a;
	e->toes = get(b, 16) * 16.0;
	e->fit = get(b, 1) ? 0 : 4;
	get(b, 5);
	e->cic = get_signed(b, 16) * P2_29;
	e->OMG0 = get_signed(b, 32) * P2_31 * sc;
	e->cis = get_signed(b, 16) * P2_29;
	e->i0 = get_signed(b, 32) * P2_31 * sc;
	e->crc = get_signed(b, 16) * P2_5;
	e->omg = get_signed(b, 32) * P2_31 * sc;
	e->OMGd = get_signed(b, 24) * P2_43 * sc;
	e->idot = get_signed(b, 14) * P2_43 * sc;
	/* no week comes with an orbit: the nearest one to now */
	int week;
	double tow = time2gpst(now, &week);

	week += e->toes - tow > 302400 ? -1 : e->toes - tow < -302400 ? 1 : 0;
	e->week = week;
	e->toe = gpst2time(week, e->toes);
	e->toc = gpst2time(week, toc);
	if (timediff(e->toc, e->toe) > 302400)
		e->toc = timeadd(e->toc, -604800);
	else if (timediff(e->toc, e->toe) < -302400)
		e->toc = timeadd(e->toc, 604800);
	e->ttr = now;
}
int kg_supl_decode(const uint8_t *rrlp, size_t len, gtime_t now, eph_t *eph, int n, double *ion, int *ref, bool *more)
{
	struct bits b = { (uint8_t *)rrlp, len * 8, 0, false };
	uint32_t have, c;

	*more = false;
	*ref = get(&b, 3);
	if (get(&b, 4) != 2)            /* AssistanceData */
		return -1;
	get(&b, 1);
	have = get(&b, 6);
	if (have & 0x38)                /* data of the mobile phone network */
		return -1;
	if (have & 4) {
		c = get(&b, 9);
		if (c & 0x100) {        /* time */
			bool gsm = get(&b, 1), tow = get(&b, 1);

			get(&b, 23); get(&b, 10);
			if (gsm)
				get(&b, 24), get(&b, 24);
			for (int i = tow ? get(&b, 4) + 1 : 0; i; i--)
				get(&b, 24);
		}
		if (c & 0x80)           /* place */
			for (int i = get(&b, 5) + 1; i; i--)
				get(&b, 8);
		if (c & 0x40)
			return -1;      /* corrections: not asked for */
		if (c & 0x20)
			for (int i = get(&b, 4) + 1; i; i--) {
				int prn = get(&b, 6) + 1, kind = get(&b, 3);
				eph_t e;

				if (kind == 1)
					continue;
				if (kind > 2)
					return -1;
				orbit(&b, &e, now);
				if (b.bad)
					return -1;
				e.sat = satno(SYS_GPS, prn);
				if (e.sat && e.A > 2.4e7 * 1.0 && e.A < 2.9e7 && e.e < 0.1 && n < MAXPRNGPS)
					eph[n++] = e;
			}
		if (c & 0x10) {
			static const double k[8] = { P2_30, 7.450580596923828e-09, 5.960464477539063e-08, 5.960464477539063e-08, 2048, 16384, 65536, 65536 };
			double v[8];

			for (int i = 0; i < 8; i++)
				v[i] = get_signed(&b, 8) * k[i];
			if (!b.bad)
				memcpy(ion, v, sizeof(v));
		}
		/* anything behind this was not asked for; "more" would be behind it */
		if (c & 0x0f)
			return b.bad ? -1 : n;
	}
	if (have & 2)
		*more = get(&b, 1);
	return b.bad ? -1 : n;
}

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
int kg_supl(const char *server, gtime_t now, eph_t *eph, double *ion, char *why, size_t whylen)
{
	struct tls t = { .fd = -1 };
	struct slp slp = { .n = 0 };
	char host[128], *port;
	uint8_t *in = malloc(MAXMSG), out[512];
	const char *e = NULL;
	int n = 0;

	snprintf(host, sizeof(host), "%s", server);
	port = strrchr(host, ':');
	if (port)
		*port++ = 0;
	if (!in)
		e = "no memory";
	else if ((t.fd = dial(host, port ? port : "7275")) < 0)
		e = "no connection";
	else
		e = tls_open(&t, host);
	if (!e && !tell(&t, out, make(out, sizeof(out), &slp, 1, 0)))
		e = "sending failed";
	for (int i = 0; !e && i < 20; i++) {
		size_t len = hear(&t, in);
		struct bits b = { in, len * 8, 0, false };
		int kind = len ? open_message(&b, &slp) : -1;

		if (kind == 2) {                /* RESPONSE */
			if (!tell(&t, out, make(out, sizeof(out), &slp, 3, 0)))
				e = "sending failed";
		} else if (kind == 4) {         /* POS */
			static __thread uint8_t pay[8192];
			bool more;
			int ref, got;
			size_t l;

			if (get(&b, 1) | get(&b, 1) << 1 | (get(&b, 3) != 2) << 2) {
				e = "unknown answer";
				break;
			}
			l = get(&b, 13) + 1;
			for (size_t k = 0; k < l; k++)
				pay[k] = get(&b, 8);
			got = b.bad ? -1 : kg_supl_decode(pay, l, now, eph, n, ion, &ref, &more);
			if (got < 0) {
				e = "unknown assistance data";
				break;
			}
			n = got;
			if (!more) {
				tell(&t, out, make(out, sizeof(out), &slp, 5, 0));
				break;
			}
			if (!tell(&t, out, make(out, sizeof(out), &slp, 4, ref)))
				e = "sending failed";
		} else if (kind == 5) {
			break;                  /* END */
		} else {
			e = len ? "unknown message" : "no answer";
		}
	}
	hang_up(&t);
	free(in);
	if (!e && !n)
		e = "the server has no orbits";
	if (e)
		snprintf(why, whylen, "%s", e);
	return n ? n : -1;
}
