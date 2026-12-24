# SPDX-License-Identifier: MIT
"""Writes src/zones.h from the time zone database (public domain). usage: make-zones.py ZONEINFO_DIR > src/zones.h"""
import os, re, sys
d = sys.argv[1]; deg = lambda s: (-1 if s[0] == '-' else 1) * (int(s[1:-2]) + int(s[-2:]) / 60 if len(s) <= 6 else int(s[1:-4]) + int(s[-4:-2]) / 60); z = {}
for tab in ('zone1970.tab', 'zone.tab'):
    for l in open(os.path.join(d, tab)):
        if l[0] != '#':
            f = l.rstrip('\n').split('\t'); m = re.match(r'([+-]\d+)([+-]\d+)$', f[1]); z.setdefault(f[2], (deg(m[1]), deg(m[2])))
print('/* Made by scripts/make-zones.py from the time zone database, which is in the public domain */\nstatic const struct { const char *name; short lat, lon; } zones[] = {')
for n, (a, o) in sorted(z.items()): print(f'\t{{ "{n}", {round(a)}, {round(o)} }},')
print('};')
