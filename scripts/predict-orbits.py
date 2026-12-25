# SPDX-License-Identifier: MIT
"""usage: predict-orbits.py BROADCAST.rnx PREDICTION.sp3 OUT.rnx [HOURS]
Adds predicted orbits for the next HOURS (24) to a file of broadcast orbits (RINEX 3). The prediction (SP3, for example the ultra rapid orbits of GFZ or IGS: GPS and
GLONASS) is put into the form of broadcast orbits: Kepler elements for GPS every two hours, positions and velocities for GLONASS every half hour. The clocks are those
of the prediction plus the difference to the satellite's own clock where both exist. Prints how well the result fits."""
import datetime, math, os, sys
import numpy as np

MU = 3.986005e14; OE = 7.2921151467e-5; C = 299792458.0; EPOCH = datetime.datetime(1980, 1, 6); F = -4.442807633e-10
MUG = 3.9860044e14; J2 = 1.0826257e-3; RE = 6378136.0; OEG = 7.292115e-5; LEAP = 18


def gps(y, m, d, h, mi, s): return (datetime.datetime(y, m, d, h, mi) - EPOCH).total_seconds() + s
def f(t): return f'{t:19.12e}'.replace('e', 'e')


def read_nav(name):
    body = open(name).read().split('END OF HEADER')[1].split('\n')[1:]; recs = []; i = 0
    while i < len(body):
        l = body[i]
        if len(l) < 23 or l[0] not in 'GRCEJSI': i += 1; continue
        n = {'G': 8, 'C': 8, 'E': 8, 'J': 8, 'I': 8}.get(l[0], 4)
        try: v = [float(x.replace('D', 'e')) for x in (l[23:42], l[42:61], l[61:80])]
        except ValueError: i += n; continue
        for k in range(1, n):
            q = body[i + k].ljust(80)
            v += [float(q[4 + 19 * j:23 + 19 * j].replace('D', 'e') or 0) if q[4 + 19 * j:23 + 19 * j].strip() else 0.0 for j in range(4)]
        recs.append((l[:3], gps(*(int(x) for x in l[4:23].split())), v, body[i:i + n])); i += n
    return recs


def read_sp3(name):
    out = {}; t = None
    for l in open(name):
        if l[0] == '*': p = l.split(); t = gps(*(int(x) for x in p[1:6]), float(p[6]))
        elif l[0] == 'P' and l[1] in 'GR':
            x = [float(l[4 + 14 * k:18 + 14 * k]) for k in range(4)]
            if abs(x[0]) > 1 and abs(x[3]) < 999999: out.setdefault(l[1:4].replace(' ', '0'), []).append((t, *(1e3 * a for a in x[:3]), 1e-6 * x[3]))
    return {k: np.array(v) for k, v in out.items()}


def interpolate(a, t, n=10):
    """position, velocity, acceleration by a polynomial through n+1 points"""
    i = int(np.searchsorted(a[:, 0], t)); i = max(0, min(len(a) - n - 1, i - n // 2)); w = a[i:i + n + 1]; s = 300.0
    if abs(t - w[:, 0].mean()) > 3000 or w[-1, 0] - w[0, 0] > 300 * n + 1: return None
    u = (w[:, 0] - t) / s; V = np.vander(u, n + 1, increasing=True); c = np.linalg.solve(V, w[:, 1:4])
    return c[0], c[1] / s, 2 * c[2] / s**2


def clock(a, t):
    i = np.abs(a[:, 0] - t) <= 3700; w = a[i]
    if len(w) < 6: return None
    p = np.polyfit(w[:, 0] - t, w[:, 4], 1); return p[1], p[0]


def kepler(p, t):
    """p: sqrtA, e, i0, W0, w, M0, dn, idot, Wdot, cuc, cus, crc, crs, cic, cis; t: seconds since toe; toe in the week in p[15]"""
    A = p[0]**2; M = p[5] + (math.sqrt(MU) / p[0]**3 + p[6]) * t; E = M.copy() if isinstance(M, np.ndarray) else np.array([M])
    for _ in range(12): E = M + p[1] * np.sin(E)
    v = np.arctan2(np.sqrt(1 - p[1]**2) * np.sin(E), np.cos(E) - p[1]); ph = v + p[4]; s, c = np.sin(2 * ph), np.cos(2 * ph)
    u = ph + p[9] * c + p[10] * s; r = A * (1 - p[1] * np.cos(E)) + p[11] * c + p[12] * s; i = p[2] + p[7] * t + p[13] * c + p[14] * s; W = p[3] + (p[8] - OE) * t - OE * p[15]
    x, y = r * np.cos(u), r * np.sin(u); return np.stack([x * np.cos(W) - y * np.cos(i) * np.sin(W), x * np.sin(W) + y * np.cos(i) * np.cos(W), y * np.sin(i)], 1)


SCALE = np.array([1e-3, 1e-8, 1e-8, 1e-8, 1e-6, 1e-6, 1e-12, 1e-12, 1e-11, 1e-7, 1e-7, 1.0, 1.0, 1e-8, 1e-8])


def fit(a, toe, start):
    w = a[np.abs(a[:, 0] - toe) <= 7200]
    if len(w) < 40: return None
    t = w[:, 0] - toe; p = np.append(start, toe % 604800); X = w[:, 1:4]
    for _ in range(12):
        r = (X - kepler(p, t)).ravel(); H = np.empty((len(r), 15))
        for k in range(15): q = p.copy(); q[k] += SCALE[k]; H[:, k] = ((kepler(q, t) - kepler(p, t)) / SCALE[k]).ravel()
        n = np.linalg.norm(H, axis=0); d = np.linalg.lstsq(H / n, r, rcond=1e-13)[0] / n; p[:15] += d
        if np.abs(d * n).max() < 1e-3: break
    return p[:15], np.sqrt(((X - kepler(p, t))**2).sum(1).mean())


def glonass_force(x, v):
    r = np.linalg.norm(x); a = 1.5 * J2 * MUG * RE**2 / r**5; b = 5 * x[2]**2 / r**2; c = -MUG / r**3 - a * (1 - b)
    return np.array([(c + OEG**2) * x[0] + 2 * OEG * v[1], (c + OEG**2) * x[1] - 2 * OEG * v[0], (c - 2 * a) * x[2]])


def main():
    nav = read_nav(sys.argv[1]); sp3 = read_sp3(sys.argv[2]); hours = float(sys.argv[4]) if len(sys.argv) > 4 else 24; out = []; worst = []
    now = float(os.environ["NOW"]) if "NOW" in os.environ else (datetime.datetime.now(datetime.timezone.utc).replace(tzinfo=None) - EPOCH).total_seconds() + LEAP; last = {}
    for sat, toc, v, lines in nav: last.setdefault(sat, []).append((toc, v, lines))
    for sat, a in sorted(sp3.items()):
        if sat not in last or sat[0] not in 'GR': continue
        toc0, v0, l0 = max(last[sat], key=lambda x: x[0]); own = []
        if sat[0] == 'G':
            if v0[24] != 0: continue                        # the satellite says that it is not healthy
            for toc, v, _ in last[sat]:                     # its own clock against the prediction's
                c = clock(a, toc)
                if c: own.append(v[0] - c[0])
            if not own: continue
            diff = float(np.median(own)); p = np.array([v0[10], v0[8], v0[15], v0[13], v0[17], v0[6], v0[5], v0[19], v0[18], v0[7], v0[9], v0[16], v0[4], v0[12], v0[14]]); toe0 = toc0 - toc0 % 604800 + v0[11]
            for toe in np.arange(math.ceil(now / 7200) * 7200, now + hours * 3600, 7200):
                dt = toe - toe0; s = p.copy(); s[5] += (math.sqrt(MU) / p[0]**3 + p[6]) * dt; s[2] += p[7] * dt; s[3] += p[8] * dt - OE * 0; s[3] = s[3] + OE * (toe % 604800 - toe0 % 604800 - dt) * 1
                q = fit(a, toe, s); c = clock(a, toe)
                if not q or not c: break
                p, e = q; toe0 = toe; worst.append(e)
                if e > 3: break
                d = EPOCH + datetime.timedelta(seconds=float(toe)); wk = int(toe // 604800); P = p
                o = [[c[0] + diff, c[1], 0.0], [255, P[12], P[6], math.remainder(P[5], 2 * math.pi)], [P[9], P[1], P[10], P[0]], [toe % 604800, P[13], math.remainder(P[3], 2 * math.pi), P[14]], [P[2], P[11], math.remainder(P[4], 2 * math.pi), P[8]],
                     [P[7], 1, wk, 0], [2.0, 0, v0[25], 1023], [toe % 604800 - 3600, 4, 0, 0]]
                out += [f'{sat} {d:%Y %m %d %H %M %S}' + ''.join(f(x) for x in o[0])] + ['    ' + ''.join(f(x) for x in r) for r in o[1:]]
        else:
            if v0[6] != 0: continue
            for toc, v, _ in last[sat]:
                c = clock(a, toc + LEAP)
                if c: own.append(v[0] - c[0])
            if not own: continue
            diff = float(np.median(own))
            for tb in np.arange(math.ceil((now - LEAP - 900) / 1800) * 1800 + 900, now + hours * 3600, 1800):      # UTC, as in RINEX
                q = interpolate(a, tb + LEAP); c = clock(a, tb + LEAP)
                if not q or not c: break
                x, v, acc = q; m = acc - glonass_force(x, v); d = EPOCH + datetime.timedelta(seconds=float(tb))
                if np.abs(m).max() > 1.5e-5: continue
                o = [[c[0] + diff, 0.0, tb % 604800], [x[0], v[0], m[0], 0], [x[1], v[1], m[1], v0[10]], [x[2], v[2], m[2], 0]]
                out += [f'{sat} {d:%Y %m %d %H %M %S}' + ''.join(f(z) for z in o[0])] + ['    ' + ''.join(f(z / 1e3) if k < 3 else f(z) for k, z in enumerate(r)) for r in o[1:]]
    text = open(sys.argv[1]).read().rstrip('\n'); open(sys.argv[3], 'w').write(text + '\n' + '\n'.join(out) + '\n')
    print(f'{sum(l[0] == "G" for l in out)} predicted sets for GPS, {sum(l[0] == "R" for l in out)} for GLONASS; Kepler elements fit within {max(worst or [0]):.2f} m (rms); {len(text) + sum(len(l) + 1 for l in out)} bytes')


main()
