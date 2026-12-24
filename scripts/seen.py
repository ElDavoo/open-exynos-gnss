# SPDX-License-Identifier: MIT
"""Satellites over time, for a fair comparison of two programs at the same place. usage: seen.py LOG_OF_KGNSS | CAPTURE.bin"""
import os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
rows = []
if sys.argv[1].endswith('.bin'):
    import struct
    from meas import unpack
    from capture import messages
    t0 = None
    for t, k, p, m, d in messages(sys.argv[1]):
        if k == 'reset': t0 = t; rows = []          # the last start counts
        if m == 0x49 and t0 is not None:
            r = unpack(d)[2]; rows.append((t - t0, [(x[0], struct.unpack_from('<H', x, 0x42)[0] / 10) for x in r if struct.unpack_from('<H', x, 2)[0] & 0x21 == 0x21]))
else:
    for l in open(sys.argv[1], errors='replace'):
        m = re.match(r'\s*([\d.]+) satellites \d+, with time (\d+), used \d+;(.*)', l)
        if m: rows.append((float(m[1]), [(int(a), float(b)) for a, b in re.findall(r'(\d+):(\d+)', m[3])][:int(m[2])]))
for a in range(0, int(rows[-1][0]) + 1, 15):
    q = [r for r in rows if a <= r[0] < a + 15]
    if q: print(f'{a:4}-{a + 15:<4} s: {sum(len(r[1]) for r in q) / len(q):4.1f} satellites with time;', ' '.join(f'{s}:{c:.0f}' for s, c in sorted(q[-1][1], key=lambda x: -x[1])))
