#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# usage: all.sh DIRECTORY   - the official test vectors through src/osnma.c, and how many tags the authors of the directory expect.
# DIRECTORY: a clone of https://github.com/Algafix/OSNMA, which has the vectors of the GSC (they need a login there) as one file each. Nothing of it is copied here
set -e; W=$(mktemp -d); trap 'rm -r "$W"' EXIT; S=$(cd "$(dirname "$(realpath "$0")")/../.." && pwd)
V=$1/tests/icd_test_vectors; T=$V.py; [ -d "$V" ] || { sed -n 3,4p "$0"; exit 1; }
"${CC:-cc}" -O2 -Wall -Wextra -DuECC_SUPPORT_COMPRESSED_POINT=1 -I"$S/src" -I"$S/third_party/micro-ecc" -o "$W/vec" "$S/test/osnma/vec.c" "$S/src/osnma.c" "$S/src/p521.c" "$S/third_party/micro-ecc/uECC.c"
for d in "$V"/*/; do
	n=$(basename "$d"); f=$(ls "$d"*_fixed.csv 2>/dev/null | head -1); [ -n "$f" ] || continue; k=()
	for x in "$d"*ublicKey*.xml; do [ -e "$x" ] && k+=(-k "$(grep -oE '<PKID>[0-9]+' "$x" | head -1 | cut -c7-)" "$(grep -oE '<point>[0-9A-F]+' "$x" | head -1 | cut -c8-)"); done
	m=$(cat "$d"OSNMA_Merkle*.xml 2>/dev/null | tr -d '\n ' | grep -oE '<j>4</j><i>0</i><lengthInBits>256</lengthInBits><x_ji>[0-9A-F]+' | head -1 | grep -oE '[0-9A-F]{64}' || true)
	w=$(grep -A14 "icd_test_vectors/$n/" "$T" | grep -oE '"tags_auth": [0-9]+' | head -1 | cut -d' ' -f2 || true)
	echo "$n (expected $w): $("$W/vec" "$f" "${k[@]}" ${m:+-m "$m"} | sed -E 's/pages [^,]*, //; s/, macseq.*//')"
done
