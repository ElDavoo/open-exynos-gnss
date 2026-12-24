# SPDX-License-Identifier: MIT
"""Takes the firmware of the K140 core out of the vendor's gpsd (Galaxy Tab A 10.1 2016 LTE, SM-T585).

usage: extract-firmware.py GPSD kepler-k140.bin

gpsd holds the images of several chips, each followed by a label. The firmware belongs to Samsung: extract it from your own
device, do not publish it."""
import re, struct, sys
d = open(sys.argv[1], 'rb').read(); start = None
for m in re.finditer(rb'(K1\d\d)-0{4,}\d+', d):
    head = d.rfind(struct.pack('<III', 26000000, 2500, 96250), 0, m.start()) - 4
    if m[1] != b'K140' or head < 0: continue
    im = bytearray(d[head:m.start()])
    # the settings at the start; the vendor's program changes these
    for offset, value in ((0x10, 0x3ff), (0x50, 0x203b), (0x1b4, 0x16)): struct.pack_into('<I', im, offset, value)
    open(sys.argv[2], 'wb').write(im); print(f'{len(im)} bytes from {head:#x}'); break
else: raise SystemExit('no K140 firmware in this file')
