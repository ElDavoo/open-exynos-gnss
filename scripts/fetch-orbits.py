# SPDX-License-Identifier: MIT
"""Makes a small RINEX file with the current broadcast orbits of GPS, GLONASS and BeiDou.

usage: fetch-orbits.py OUTPUT.rnx

Source: the merged broadcast ephemerides of the International GNSS Service (IGS), from the BKG data centre."""
import datetime, gzip, re, sys, urllib.request
URL = 'https://igs.bkg.bund.de/root_ftp/IGS/BRDC/{0:%Y}/{0:%j}/BRDC00WRD_S_{0:%Y%j}0000_01D_MN.rnx.gz'
now = datetime.datetime.now(datetime.timezone.utc).replace(tzinfo=None); best = {}; head = []
for day in (now - datetime.timedelta(days=1), now):
    try: text = gzip.decompress(urllib.request.urlopen(urllib.request.Request(URL.format(day), headers={'User-Agent': 'open-exynos-gnss'}), timeout=60).read()).decode('ascii', 'replace')
    except Exception as e: print(day.date(), e); continue
    lines = text.split('\n'); end = next(i for i, l in enumerate(lines) if 'END OF HEADER' in l); head = lines[:end + 1]; i = end + 1
    while i < len(lines):
        m = re.match(r'([GRC]\d\d) (\d{4} \d\d \d\d \d\d \d\d \d\d)', lines[i]); j = i + 1
        while j < len(lines) and lines[j].startswith('    '): j += 1
        if m:
            t = datetime.datetime.strptime(m[2], '%Y %m %d %H %M %S'); age = (now - t).total_seconds()
            if abs(age) < (3600 if m[1][0] == 'R' else 3 * 3600): best.setdefault(m[1], {})[t] = lines[i:j]
        i = max(j, i + 1)
out = head
for sat in sorted(best):
    for t in sorted(best[sat])[-(3 if sat[0] == 'R' else 2):]: out += best[sat][t]
count = {c: sum(s[0] == c for s in best) for c in 'GRC'}
print('satellites', count, 'of', now.strftime('%Y-%m-%d %H:%M'), 'UTC')
if count['G'] < 20: raise SystemExit('too few: keep the old file')
open(sys.argv[1], 'w').write('\n'.join(out) + '\n')
