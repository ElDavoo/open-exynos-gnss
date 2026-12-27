#!/usr/bin/env bash
# builds the command line program (and the Android library) for arm64 with an Android NDK. usage: NDK=... build-android.sh
cd "$(dirname "$(realpath "$0")")"; NDK=${NDK:-$PWD/../../gpu/ndk/android-ndk-r30}; N=$(echo $NDK/toolchains/llvm/prebuilt/*/bin)
${MAKE:-make} OUT=out/android THREADS= CC=$N/aarch64-linux-android35-clang CFLAGS="-O2 -fPIC -fstack-protector-strong -D_FORTIFY_SOURCE=2" out/android/kgnss out/android/gps.default.so || exit 1
for f in kgnss gps.default.so; do $N/llvm-strip -o out/$f out/android/$f; done; ls -l out/kgnss out/gps.default.so
