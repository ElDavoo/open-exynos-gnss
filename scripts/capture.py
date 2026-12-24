# SPDX-License-Identifier: MIT
"""Reads a capture of the GNSS core's traffic (debugfs exynos-kepler/capture).

usage: capture.py FILE [summary | text | messages [MID...]]"""
import struct, sys, zlib, collections
TYPES = ['rx', 'tx', 'bcmd', 'load', 'reset']
def records(path):
    d = open(path, 'rb').read(); o = 0
    while o + 16 <= len(d):
        magic, t, lost, n, ns = struct.unpack_from('<HBBIQ', d, o)
        if magic != 0x4b50: raise SystemExit(f'bad record at {o}')
        yield ns / 1e9, TYPES[t], d[o + 16:o + 16 + n]; o += 16 + n
def messages(path):
    """time, direction, protocol, message number, payload; other records with the message number None"""
    left = {'rx': b'', 'tx': b''}
    for t, k, d in records(path):
        if k not in left: yield t, k, None, None, d; continue
        b = left[k] + d; i = 0
        while i + 8 <= len(b):
            if b[i:i + 2] != b'\xa0\xa3': i += 1; continue
            n, proto, mid = struct.unpack_from('<HHH', b, i + 2); end = i + 8 + n; crc = proto >> 15
            if end + 4 * crc + 2 > len(b): break
            if b[end + 4 * crc:end + 4 * crc + 2] != b'\xb0\xb3': i += 2; continue
            yield t, k, proto & 0x7fff, mid, b[i + 8:end]; i = end + 4 * crc + 2
        left[k] = b[i:]
if __name__ == '__main__':
    path, what, only = sys.argv[1], (sys.argv + ['summary'])[2], [int(x, 0) for x in sys.argv[3:]]
    if what == 'summary':
        c = collections.OrderedDict(); t0 = t1 = None
        for t, k, p, m, d in messages(path):
            t0 = t0 or t; t1 = t; c.setdefault((k, p, m), []).append(len(d))
        print(f'{t1 - t0:.0f} s')
        for (k, p, m), n in sorted(c.items(), key=lambda x: (x[0][0], x[0][2] or 0)):
            print(f'{k:5} proto {p} mid {"-" if m is None else hex(m):>6}: {len(n):5} messages, {min(n)}-{max(n)} bytes')
    else:
        t0 = None
        for t, k, p, m, d in messages(path):
            t0 = t0 or t
            if what == 'text':
                if m == 0x3e: print(f'{t - t0:9.3f} {d[16:].decode("latin1").rstrip(chr(0))}')
                elif m is None: print(f'{t - t0:9.3f} -- {k} {d[:16].hex(" ", 4)}')
            elif (not only or m in only) and m is not None: print(f'{t - t0:9.3f} {k} {m:04x} {len(d):4} {d.hex()}')
