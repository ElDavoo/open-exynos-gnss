# SPDX-License-Identifier: MIT
R = third_party/RTKLIB/src
RTK = rtkcmn ephemeris pntpos rcvraw preceph sbas ionex rinex
CFLAGS ?= -O2 -g
DEF = -std=gnu11 -DENAGLO -DENACMP -DENAQZS -I$(R) -Ithird_party/android/include -fvisibility=hidden -ffunction-sections -fdata-sections
OUT ?= out/pc
KG = betp nav predict engine list session supl raw
all: $(OUT)/replay $(OUT)/kgnss
$(OUT)/rtk_%.o: $(R)/%.c ; @mkdir -p $(OUT); $(CC) $(CFLAGS) $(DEF) -w -c $< -o $@
$(OUT)/%.o: src/%.c src/kgnss.h src/session.h src/supl.h ; @mkdir -p $(OUT); $(CC) $(CFLAGS) $(DEF) -Wall -Wextra -c $< -o $@
$(OUT)/sdr.o: src/sdr.c src/sdr.h src/kgnss.h ; @mkdir -p $(OUT); $(CC) $(CFLAGS) -O3 -ffast-math $(DEF) -Wall -Wextra -c $< -o $@
$(OUT)/sdr-file: $(OUT)/sdr-file.o $(OUT)/sdr.o $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(LDFLAGS) -Wl,--gc-sections $^ -lm -lpthread -o $@
$(OUT)/replay: $(OUT)/replay.o $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) -Wl,--gc-sections $^ -lm -o $@
$(OUT)/kgnss: $(OUT)/kgnss-cli.o $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(LDFLAGS) -Wl,--gc-sections $^ -lm -o $@
$(OUT)/test: $(OUT)/test.o $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(LDFLAGS) -Wl,--gc-sections $^ -lm -o $@
$(OUT)/supl-test: test/supl.c $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) $(DEF) -Isrc $(LDFLAGS) -Wl,--gc-sections $^ -lm -ldl -o $@
test: $(OUT)/test ; $(OUT)/test test/orbits.rnx '2026 12 24 18 45 0'
.PHONY: all test clean
# for Android only
$(OUT)/gps.default.so: $(OUT)/hal.o $(KG:%=$(OUT)/%.o) $(RTK:%=$(OUT)/rtk_%.o) ; $(CC) $(CFLAGS) -shared -Wl,--gc-sections -Wl,--exclude-libs,ALL -Wl,-soname,gps.default.so -Wl,-z,relro,-z,now $^ -llog -ldl -lm -o $@
clean: ; rm -rf $(OUT)
