# SPDX-License-Identifier: MIT
R = third_party/RTKLIB/src
RTK = rtkcmn ephemeris pntpos rcvraw preceph sbas ionex rinex geoid
CFLAGS ?= -O2 -g
DEF = -std=gnu11 -DENAGLO -DENAGAL -DENACMP -DENAQZS -I$(R) -Ithird_party/android/include -fvisibility=hidden -ffunction-sections -fdata-sections
OUT ?= out/pc
THREADS ?= -lpthread
KG = betp nav predict engine list session supl raw gal follow galnav osnma p521 uecc sbas geo fft
all: $(OUT)/replay $(OUT)/kgnss
$(OUT)/rtk_%.o: $(R)/%.c ; @mkdir -p $(OUT); $(CC) $(CFLAGS) $(DEF) -w -c $< -o $@
$(OUT)/%.o: src/%.c src/kgnss.h src/session.h src/supl.h src/gal.h src/follow.h src/osnma.h src/sbas.h ; @mkdir -p $(OUT); $(CC) $(CFLAGS) $(DEF) -Wall -Wextra -c $< -o $@
$(OUT)/gal.o: src/gal.c src/gal.h src/e1c.h src/kgnss.h ; @mkdir -p $(OUT); $(CC) $(CFLAGS) -O3 -ffast-math $(DEF) -Wall -Wextra -c $< -o $@
$(OUT)/galnav.o: src/galnav.c src/galnav.h src/e1b.h src/e1c.h src/kgnss.h ; @mkdir -p $(OUT); $(CC) $(CFLAGS) -O3 -ffast-math $(DEF) -Wall -Wextra -c $< -o $@
$(OUT)/sbas.o: src/sbas.c src/sbas.h src/fft.h src/kgnss.h ; @mkdir -p $(OUT); $(CC) $(CFLAGS) -O3 -ffast-math $(DEF) -Wall -Wextra -c $< -o $@
$(OUT)/fft.o: src/fft.c src/fft.h ; @mkdir -p $(OUT); $(CC) $(CFLAGS) -O3 -ffast-math $(DEF) -Wall -Wextra -c $< -o $@
$(OUT)/osnma.o: src/osnma.c src/osnma.h src/p521.h ; @mkdir -p $(OUT); $(CC) $(CFLAGS) $(DEF) -DuECC_SUPPORT_COMPRESSED_POINT=1 -Ithird_party/micro-ecc -Wall -Wextra -c $< -o $@
$(OUT)/uecc.o: third_party/micro-ecc/uECC.c ; @mkdir -p $(OUT); $(CC) $(CFLAGS) $(DEF) -DuECC_SUPPORT_COMPRESSED_POINT=1 -w -c $< -o $@
$(OUT)/sdr.o: src/sdr.c src/sdr.h src/kgnss.h ; @mkdir -p $(OUT); $(CC) $(CFLAGS) -O3 -ffast-math $(DEF) -Wall -Wextra -c $< -o $@
$(OUT)/sdr-file: $(OUT)/sdr-file.o $(OUT)/sdr.o $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(LDFLAGS) -Wl,--gc-sections $^ -lm $(THREADS) -o $@
$(OUT)/replay: $(OUT)/replay.o $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) -Wl,--gc-sections $^ -lm $(THREADS) -o $@
$(OUT)/kgnss: $(OUT)/kgnss-cli.o $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(LDFLAGS) -Wl,--gc-sections $^ -lm $(THREADS) -o $@
$(OUT)/test: $(OUT)/test.o $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(LDFLAGS) -Wl,--gc-sections $^ -lm $(THREADS) -o $@
$(OUT)/sbas-file: test/sbas-file.c $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(DEF) -Isrc $(LDFLAGS) -Wl,--gc-sections $^ -lm $(THREADS) -o $@
$(OUT)/sbas-real: test/sbas-real.c $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(DEF) -Isrc $(LDFLAGS) -Wl,--gc-sections $^ -lm $(THREADS) -o $@
$(OUT)/sbas-test: test/sbas.c $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(DEF) -Isrc $(LDFLAGS) -Wl,--gc-sections $^ -lm $(THREADS) -o $@
$(OUT)/supl-test: test/supl.c $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(DEF) -Isrc $(LDFLAGS) -Wl,--gc-sections $^ -lm -ldl -o $@
$(OUT)/kgnss-supl: src/supl-cli.c $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(DEF) -Isrc $(LDFLAGS) -Wl,--gc-sections $^ -lm $(LIBLOG) -ldl -o $@
test: $(OUT)/test $(OUT)/sbas-test ; $(OUT)/test test/orbits.rnx '2026 12 24 18 45 0'
	$(OUT)/sbas-test 32 5 123
	$(OUT)/sbas-test 29 5 158
.PHONY: all test clean
# for Android only
$(OUT)/gps.default.so: $(OUT)/hal.o $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) -shared -Wl,--gc-sections -Wl,--exclude-libs,ALL -Wl,-soname,gps.default.so -Wl,-z,relro,-z,now $^ -llog -ldl -lm -o $@
clean: ; rm -rf $(OUT)
