# Open GNSS (GPS) software for Samsung's "KEPLER" core in the Exynos 7870

An open source replacement for Samsung's **`gpsd`** daemon and **`gps.default.so`** library on phones and tablets that use the GNSS core inside the Exynos chip instead of a separate GPS chip. Developed on the **Samsung Galaxy Tab A 10.1 2016 LTE (SM-T585, `gtaxllte`)** with LineageOS 24 (Android 17) and a mainline Linux kernel.

The core (`K140`, firmware `K140_TRK_RAM_4.0.28.a2`, device `/dev/gnss_ipc`) only searches and measures the satellites. The position is calculated on the main processor, by this software.

| | Samsung's files | This project |
|---|---|---|
| Programs | `gpsd` 4.8 MB, `gps.default.so` 240 KB, both closed | `gps.default.so` 635 KB, open; no daemon |
| Satellites | GPS, GLONASS, BeiDou | GPS, GLONASS, BeiDou |
| Orbits before the satellites have sent them | from Samsung's/SiRF's server, closed format | calculated on the device from the last ones received; no server, no network |
| Position | closed | Kalman filter on top of [RTKLIB](https://github.com/rtklibexplorer/RTKLIB) |

The **firmware of the core** has an open replacement, too: [open-exynos-gnss-firmware](https://github.com/ElDavoo/open-exynos-gnss-firmware) (21 KB, MIT). The vendor's firmware works as well; it is not included, `scripts/extract-firmware.py` takes it out of the `gpsd` of your own device.

## State

Tested on one SM-T585, indoors at a window, in December 2026, with the open firmware on the core and no file of Samsung's:

- GPSTest shows a position 28 s after the start, with 10 of 11 satellites (GPS and BeiDou), without any download: most orbits were calculated from those of some hours before
- Command line runs with current orbits: first position after 10 to 30 s, 12 to 16 satellites, scatter 3 to 6 m. The mean positions are within about 10 m of those with Samsung's firmware at the same window; at another window with strong reflections both kinds of runs differed among themselves by 25 to 40 m
- Orbits calculated forward by the device (`src/predict.c`), against what the satellites sent later: GPS and BeiDou 45 m after 16 hours and 200 to 250 m after 2.5 days (3D, median), clocks 1 to 3 m. GLONASS 110 m and 500 m. The position of the Earth's pole, which this needs, is found from four received orbits to 0.01 seconds of arc
- Works again after deep sleep, 3 of 3 times, with a position after 17 to 20 s
- The week of GPS (1024 weeks, next rollover in 2038) is completed with BeiDou's full week number or, without it, with the date of the software. A wrong clock of the system does not matter: tested with one hour off (first position after 34 s) and without any clock (time and week found, but too few satellites for a position in that test)
- Runs in Android's GNSS service with SELinux enforcing

**Versions before 25 December 2026 had a rounding error of up to 71 m in every single measurement.** Please update.

Not tested or missing:

- Outdoors, moving (only simulated), and over many hours; battery use
- Heights can be wrong by 40 m at a window, where most satellites are on one side
- Other devices. The Galaxy A3 2017 (SM-A320F) and other Exynos 7870 devices should have the same core. `gpsd` also contains firmware for its siblings K100, K102, K103, K141, K142, K146 and K148 (other Exynos chips); those will need changes
- Galileo, QZSS and SBAS; raw measurements for apps (`GnssMeasurement`); SUPL/A-GNSS

## Devices with this chip

The Exynos 7870 (`universal7870`) is in the Samsung Galaxy Tab A 10.1 2016 (SM-T580, **SM-T585**), J7 2016 (SM-J710), J7 Prime (SM-G610), A3 2017 (SM-A320), J5 2017 (SM-J530), J7 2017 / J7 Pro (SM-J730), J7 Nxt / Core (SM-J701), J6 (SM-J600), A6 2018 (SM-A600) and M10 (SM-M105). **Only the SM-T585 was tested.** The others should have the same GNSS core, if they do not use a separate GPS chip (as the SM-T580 does, from Broadcom). Reports are welcome.

## Parts

- [`PROTOCOL.md`](PROTOCOL.md): how to talk to the core: start, frames ("BETP"), search list, measurements, navigation data
- `src/betp.c`, `session.c`, `list.c`: the protocol
- `src/nav.c`, `engine.c`: orbits and position
- `src/hal.c`: the Android library with the classic `hardware/gps.h` interface
- `src/kgnss-cli.c`: a command line program for Linux and Android
- `src/test.c`: tests with simulated satellites
- `scripts/capture.py`, `meas.py`: decoders for recordings of the traffic (debugfs of the kernel driver)
- `src/predict.c`: orbits for later days, by numerical integration
- `scripts/predict-orbits.py`: the predicted orbits of the IGS (SP3) as broadcast orbits, for those who want to offer downloads

## Building

```sh
git clone --recursive https://github.com/ElDavoo/open-exynos-gnss
cd open-exynos-gnss
make test                              # on any Linux PC
NDK=/path/to/android-ndk ./build-android.sh   # out/gps.default.so, out/kgnss
python3 scripts/extract-firmware.py gpsd kepler-k140.bin
```

On the device: `gps.default.so` goes to `/vendor/lib64/hw/`, the firmware to `/vendor/firmware/open-gnss-k140.bin` (or the vendor's as `kepler-k140.bin`), `android/gps_debug.conf` to `/vendor/etc/`, and the SELinux rules are in `android/sepolicy.rule`. The kernel needs the driver for the core ([linux-exynos7870](https://github.com/alessandro-fontana/linux-exynos7870/pull/2)) and a running modem, as the core uses the modem's radio chip.

## Related projects

- [open-exynos-gnss-firmware](https://github.com/ElDavoo/open-exynos-gnss-firmware): open firmware for the core itself
- [open-exynos-mfc](https://github.com/ElDavoo/open-exynos-mfc): open firmware for the video codec of the same chip
- [exynos-modem](https://github.com/Trijal08/exynos-modem) has an open service for the newer KEPLER core in the Pixel 9, which calculates the position by itself
- [shannond](https://github.com/a3y17lte-mainline/hardware_samsung_shannond): open radio service for the modem of the same chip

## Licence

MIT. RTKLIB (submodule) is BSD-2-Clause, the Android headers in `third_party/android` are Apache-2.0.

This is interoperability work, not connected to Samsung. It was written with the help of an LLM (Claude), from recordings on the author's own tablet.
