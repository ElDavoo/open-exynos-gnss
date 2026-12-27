#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# usage: fuzz.sh core|supl|osnma [SECONDS] [SEEDS...]   - random and changed input with address and undefined behaviour checks; needs clang with libFuzzer. Finds go to out/fuzz/
# JOBS=N: that many processes at the same time
set -e; cd "$(dirname "$(realpath "$0")")/.."; T=$1; S=${2:-60}; shift; shift || true; O=out/fuzz; mkdir -p $O/$T $O/$T.o; R=third_party/RTKLIB/src
export C="${CLANG:-clang} -std=gnu11 -O2 -g -DENAGLO -DENACMP -DENAQZS -DENAGAL -I$R -Ithird_party/android/include -Ithird_party/micro-ecc -DuECC_SUPPORT_COMPRESSED_POINT=1 -w -ffunction-sections -fdata-sections -fsanitize=fuzzer-no-link,address,undefined -fno-sanitize-recover=undefined" D=$O/$T.o
L=(); for f in betp nav predict engine list supl session raw gal follow galnav osnma p521; do case $T-$f in core-session|supl-supl|osnma-osnma) ;; *) L+=(src/$f.c);; esac; done
for f in test/fuzz-$T.c "${L[@]}" third_party/micro-ecc/uECC.c $R/{rtkcmn,ephemeris,pntpos,rcvraw,preceph,sbas,ionex,rinex}.c; do o=$D/$(basename $f .c).o; [ $o -nt $f ] && [ "$f" != test/fuzz-$T.c ] && [ $o -nt src/kgnss.h ] || echo "$f"; done |
	xargs -r -P 12 -I{} sh -c '$C -c {} -o $D/$(basename {} .c).o'
# rcvraw.c names readers of other receivers that nobody calls: with address checks the linker keeps those references
${CLANG:-clang} -fsanitize=fuzzer,address,undefined $D/*.o -Wl,--gc-sections -Wl,-z,now -Wl,-z,norelro -Wl,--unresolved-symbols=ignore-all -lm -o $O/$T.bin
# independent processes that share their inputs: the -fork mode of libFuzzer reads all of them again and again
for j in $(seq ${JOBS:-1}); do $O/$T.bin -max_total_time=$S -max_len=${LEN:-2500} -timeout=10 -reload=5 -print_final_stats=1 -artifact_prefix=$O/$T- $O/$T "$@" > $O/$T.log$j 2>&1 & done; wait || true
grep -hE 'runtime error|ERROR: |SUMMARY' $O/$T.log* | sort | uniq -c | sort -rn | head -20 || true
echo "$(cat $O/$T.log* | grep -oE 'executed_units: [0-9]+' | awk '{n += $2} END {print n + 0}') inputs, $(cat $O/$T.log* | grep -oE 'cov: [0-9]+' | cut -d' ' -f2 | sort -n | tail -1) places reached"
