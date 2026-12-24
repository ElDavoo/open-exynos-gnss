# Open GNSS (GPS) software for Samsung's "KEPLER" core in the Exynos 7870

An open source replacement for Samsung's **`gpsd`** daemon and **`gps.default.so`** library on phones and tablets that use the GNSS core inside the Exynos chip instead of a separate GPS chip. Developed on the **Samsung Galaxy Tab A 10.1 2016 LTE (SM-T585, `gtaxllte`)** with LineageOS 24 (Android 17) and a mainline Linux kernel.

The core (`K140`, firmware `K140_TRK_RAM_4.0.28.a2`, device `/dev/gnss_ipc`) only searches and measures the satellites. The position is calculated on the main processor, by this software.

| | Samsung's files | This project |
|---|---|---|
| Programs | `gpsd` 4.8 MB, `gps.default.so` 240 KB, both closed | `gps.default.so` 620 KB, open; no daemon |
| Satellites | GPS, GLONASS, BeiDou | GPS, GLONASS, BeiDou |
| Orbits before the satellites have sent them | from Samsung's/SiRF's server, closed format | public [IGS](https://igs.org) broadcast orbits; no position or identifier is sent |
| Position | closed | Kalman filter on top of [RTKLIB](https://github.com/rtklibexplorer/RTKLIB) |

The **firmware of the core itself is still Samsung's**. It is not included: `scripts/extract-firmware.py` takes it out of the `gpsd` of your own device.

## State

Tested on one SM-T585, indoors at a window, in December 2026:

- First position 11, 15 and 14 seconds after the start in three live runs with downloaded orbits, twice knowing only the time zone of the device. Median distance to a reference averaged from all measurements: 28, 17 and 20 m, with 4 to 9 satellites
- Recordings of the same signals, replayed: 12.5, 12.1 and 14.2 m. Samsung's software in the same recordings: 4.1, 27.0 and 9.1 m
- Up to 16 satellites tracked at the same time
- The reported accuracy fits the real error (68 % of the errors are within 0.7 to 1.3 times the reported value)
- Works again after sleep, 3 of 3 times. With only 3 or 4 usable satellites a position took 50 to 100 seconds, and errors up to 113 m were seen
- Runs in Android's GNSS service with SELinux enforcing, with 7 MB of memory for the whole service

Not tested or missing:

- Outdoors, moving (only simulated), and over many hours; battery use
- Heights can be wrong by 40 m at a window, where most satellites are on one side
- Other devices. The Galaxy A3 2017 (SM-A320F) and other Exynos 7870 devices should have the same core. `gpsd` also contains firmware for its siblings K100, K102, K103, K141, K142, K146 and K148 (other Exynos chips); those will need changes
- Galileo, QZSS and SBAS; raw measurements for apps (`GnssMeasurement`)

## Parts

- [`PROTOCOL.md`](PROTOCOL.md): how to talk to the core: start, frames ("BETP"), search list, measurements, navigation data
- `src/betp.c`, `session.c`, `list.c`: the protocol
- `src/nav.c`, `engine.c`: orbits and position
- `src/hal.c`: the Android library with the classic `hardware/gps.h` interface
- `src/kgnss-cli.c`: a command line program for Linux and Android
- `src/test.c`: tests with simulated satellites
- `scripts/capture.py`, `meas.py`: decoders for recordings of the traffic (debugfs of the kernel driver)
- Branch [`orbits`](../../tree/orbits): current orbits in RINEX format, refreshed every half hour, for a fast first position

## Building

```sh
git clone --recursive https://github.com/ElDavoo/open-exynos-gnss
cd open-exynos-gnss
make test                              # on any Linux PC
NDK=/path/to/android-ndk ./build-android.sh   # out/gps.default.so, out/kgnss
python3 scripts/extract-firmware.py gpsd kepler-k140.bin
```

On the device: `gps.default.so` goes to `/vendor/lib64/hw/`, the firmware to `/vendor/firmware/kepler-k140.bin`, `android/gps_debug.conf` to `/vendor/etc/`, and the SELinux rules are in `android/sepolicy.rule`. The kernel needs the driver for the core ([linux-exynos7870](https://github.com/alessandro-fontana/linux-exynos7870/pull/2)) and a running modem, as the core uses the modem's radio chip.

## Related projects

- [exynos-modem](https://github.com/Trijal08/exynos-modem) has an open service for the newer KEPLER core in the Pixel 9, which calculates the position by itself
- [shannond](https://github.com/a3y17lte-mainline/hardware_samsung_shannond): open radio service for the modem of the same chip

## Licence

MIT. RTKLIB (submodule) is BSD-2-Clause, the Android headers in `third_party/android` are Apache-2.0. The orbits are data of the International GNSS Service, from the BKG data centre.

This is interoperability work, not connected to Samsung. It was written with the help of an LLM (Claude), from recordings on the author's own tablet.
