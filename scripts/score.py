# SPDX-License-Identifier: MIT
"""Distance of the positions in a log of kgnss to a known place. usage: score.py LOG "LAT LON ALT" """
import math, re, sys
la, lo, al = map(float, sys.argv[2].split()); d = []; k = 111320.0
for l in open(sys.argv[1], errors='replace'):
    m = re.match(r'\s*([\d.]+) POS (\S+) (\S+) (\S+) accuracy (\S+)', l)
    if m: d.append((float(m[1]), math.hypot((float(m[2]) - la) * k, (float(m[3]) - lo) * k * math.cos(math.radians(la))), float(m[4]) - al, float(m[5])))
if d:
    s = sorted(x[1] for x in d); print(f'{len(d)} positions, first after {d[0][0]:.1f} s: median {s[len(s) // 2]:.1f} m, 68 % {s[len(s) * 68 // 100]:.1f} m, 95 % {s[len(s) * 95 // 100]:.1f} m; reported accuracy {d[0][3]:.0f} m at first, {d[-1][3]:.0f} m at the end')
    for x in d[::max(1, len(d) // 12)]: print(f'  {x[0]:7.1f} s: {x[1]:6.1f} m, height {x[2]:6.1f} m, reported accuracy {x[3]:.1f} m')
