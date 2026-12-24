# SPDX-License-Identifier: MIT
"""Unpacks the measurement message (mid 0x49): time, clock, [record of 116 bytes, ...]"""
import struct, sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from capture import messages
def unpack(d):
    size = struct.unpack_from('<H', d)[0]; b = d[4:] + bytes(size - len(d) + 4)     # zeros at the end are not sent
    clock, hi, n = struct.unpack_from('<IIB', b)
    return clock, hi, [b[12 + 116 * i:12 + 116 * (i + 1)] for i in range(n)]
if __name__ == '__main__':
    t0 = None
    for t, k, p, m, d in messages(sys.argv[1]):
        t0 = t0 or t
        if m != 0x49: continue
        clock, hi, r = unpack(d)
        for x in r: print(f'{t - t0:8.3f} {clock:10} {hi} sv{x[0]:3} | ' + ' '.join(f'{v:08x}' for v in struct.unpack('<29I', x)))
