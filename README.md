# Open GNSS (GPS) software for Samsung's "KEPLER" core in the Exynos 7870

An open source replacement for Samsung's **`gpsd`** daemon and **`gps.default.so`** library on phones and tablets that use the GNSS core inside the Exynos chip instead of a separate GPS chip. Developed on the **Samsung Galaxy Tab A 10.1 2016 LTE (SM-T585, `gtaxllte`)** with LineageOS 24 (Android 17) and a mainline Linux kernel.

The core (`K140`, firmware `K140_TRK_RAM_4.0.28.a2`, device `/dev/gnss_ipc`) only searches and measures the satellites. The position is calculated on the main processor, by this software.

| | Samsung's files | This project |
|---|---|---|
| Programs | `gpsd` 4.8 MB, `gps.default.so` 240 KB, both closed | `gps.default.so` 635 KB, open; no daemon |
| Satellites | GPS, GLONASS, BeiDou. `gpsd` also contains code for SBAS and QZSS; we have not seen it in use | GPS, GLONASS, BeiDou, and with the open firmware **Galileo**, **SBAS** (EGNOS, WAAS, MSAS, GAGAN and all others), **QZSS** (L1 C/A and L1S) and **NavIC L1**. [The last three only in recordings and simulations so far](#sbas-egnos-waas-msas-gagan-), not on the tablet |
| Forged satellites | not noticed | Galileo's signatures (**OSNMA**) are checked on the device; a satellite with a wrong one is not used |
| Orbits before the satellites have sent them | from Samsung's/SiRF's server, closed format | calculated on the device from the last ones received, without a network; or, if assisted GPS is switched on in Android, current ones from a SUPL server |
| Position | closed | Kalman filter on top of [RTKLIB](https://github.com/rtklibexplorer/RTKLIB) |

The **firmware of the core** has an open replacement, too: [open-exynos-gnss-firmware](https://github.com/ElDavoo/open-exynos-gnss-firmware) (21 KB, MIT). The vendor's firmware works as well; it is not included, `scripts/extract-firmware.py` takes it out of the `gpsd` of your own device.

## State

Tested on one SM-T585, indoors at a window, in December 2026, with the open firmware on the core and no file of Samsung's:

- GPSTest shows a position 28 s after the start, with 10 of 11 satellites (GPS and BeiDou), without any download: most orbits were calculated from those of some hours before
- Command line runs with current orbits: first position after 6 to 30 s, 7 to 16 satellites. Median error in 25 recordings of about a minute at two windows and outdoors: 12 m with the vendor's firmware on the core (11 recordings, 4 to 37 m), 14 m with the open one (14 recordings, 5 to 68 m). The large errors are at a window with only three or four strong satellites, all on one side
- Power: if a position is wanted every 10 s or less often, Android switches the receiver off in between (tested with [`android/Every.java`](android/Every.java): asked every 70 s without satellites in view, it went off after 105 s; before 27 December it stayed on all the time).
- The system's clock from the satellites: Android has a service for it, switched on by an overlay for `android` with `config_enableGnssTimeUpdateService` = true and `gnss` in `config_autoTimeSourcesPriority`.
- Raw measurements and the satellites' original messages for apps (`GnssMeasurement`, `GnssNavigationMessage`): in Android, 45 events in 50 s with up to 8 satellites, and GPS subframes 1 to 5 of three satellites, tried with [`android/Nav.java`](android/Nav.java). Positions calculated from nothing but these values agree with the library's own (`replay -a`)
- Orbits calculated forward by the device (`src/predict.c`), against what the satellites sent later: GPS and BeiDou 45 m after 16 hours and 200 to 250 m after 2.5 days (3D, median), clocks 1 to 3 m. GLONASS 110 m and 500 m. The position of the Earth's pole, which this needs, is found from four received orbits to 0.01 seconds of arc
- Assisted GPS (SUPL 2 with LPP, `src/supl.c`): the current orbits of **all four systems** in one answer of 8 KB, 121 in 0.4 s over LTE. Compared with the public orbits of the IGS: GPS and BeiDou identical, Galileo and GLONASS within 2 m of the neighbouring set. (Until 27 December it asked with RRLP and got GPS only; then the first position came after 28, 45 and 58 s, and once not within 110 s, without assistance never within 110 s.) With older orbits of its own the library needs 25 to 33 s without any network
- **Galileo** (`src/gal.c`): the correlation engine of the core cannot make its codes, so the open firmware hands over 1.2 s of raw samples every 5 s, or every 30 s when the position is good, and the main processor looks for the pilot signal E1-C where it has to be. 1.6 s of processor time for each, at low priority. At a window 3 to 6 satellites from 12 dB-Hz on, up to 5 of them used; Android's apps see them as Galileo, with raw measurements. In three rounds in turns 9.0 to 11.5 satellites were used with it and 7.5 to 8.6 without; whether positions get better cannot be told from so few. Its orbits come only through SUPL or from a file
- **OSNMA, the signature of Galileo's messages** (`src/osnma.c`, `galnav.c`, `follow.c`): see [below](#galileos-signature-osnma)
- The phase of the carrier for apps (accumulated delta range, half a wavelength uncertain) with the open firmware since 0.7: the difference between two satellites lies within 0.7 to 1.5 cm of a smooth curve. The library takes its own speed from it, too: at rest 0.11 instead of 0.16 m/s
- NMEA 4.11: GGA, RMC, GSA and GSV of every system; real DOP values, and the height above sea level (geoid of RTKLIB, EGM96)
- Works again after deep sleep, 3 of 3 times, with a position after 17 to 20 s
- The week of GPS (1024 weeks, next rollover in 2038) is completed with BeiDou's full week number or, without it, with the date of the software. A wrong clock of the system does not matter: tested with one hour off (first position after 34 s) and without any clock (time and week found, but too few satellites for a position in that test)
- Runs in Android's GNSS service with SELinux enforcing

**Please update** if your version is older than 26 December 2026:

- Before 25 December every single measurement had a rounding error of up to 71 m.
- Before 26 December, **with the vendor's firmware on the core**, the speed of BeiDou and GLONASS satellites was taken 1.1 m/s wrong, and the messages of BeiDou satellites were not understood. Median error in eleven recordings at two windows,
  before and after the correction: 36.7 → 16.2 m, 11.0 → 6.7, 78.4 → 24.9, 35.6 → 14.1, 20.4 → 14.5, 208 → 9.5, 36.7 → 10.8, 22.9 → 19.5, 413 → 103 (only 30 positions), 24.8 → 11.0, 28.2 → 11.2. With the open firmware nothing changes.
- Later on 26 December: weak signals count much less. Behind walls they often are only reflections, 15 to 75 m too long, and pulled the position to one side. The delays between the systems are now known within 5 m instead of 15. Median error with the open firmware 24 → 14 m in the same 13 recordings.

Not tested or missing:

- Outdoors, moving (only simulated), and over many hours; battery use
- Heights can be wrong by 40 m at a window, where most satellites are on one side
- Other devices. The Galaxy A3 2017 (SM-A320F) and other Exynos 7870 devices should have the same core. `gpsd` also contains firmware for its siblings K100, K102, K103, K141, K142, K146 and K148 (other Exynos chips); those will need changes
- QZSS (Japan and its neighbours) is written, but was never received: no such satellite can be seen from Europe. Tested are only the codes (calculated in two ways), the messages (packed and read again) and a simulated position in Tokyo
- SBAS, QZSS L1S and NavIC on the tablet itself: nothing of these satellites arrived where it was until now, and L1S and NavIC's NVS-01 stand below Italy's horizon. The software is tested with recordings of others and by simulation, see [below](#sbas-egnos-waas-msas-gagan-)

## Devices with this chip

The Exynos 7870 (`universal7870`) is in the Samsung Galaxy Tab A 10.1 2016 (SM-T580, **SM-T585**), J7 2016 (SM-J710), J7 Prime (SM-G610), A3 2017 (SM-A320), J5 2017 (SM-J530), J7 2017 / J7 Pro (SM-J730), J7 Nxt / Core (SM-J701), J6 (SM-J600), A6 2018 (SM-A600) and M10 (SM-M105). **Only the SM-T585 was tested.** The others should have the same GNSS core, if they do not use a separate GPS chip (as the SM-T580 does, from Broadcom). Reports are welcome.

## SBAS: EGNOS, WAAS, MSAS, GAGAN, ...

Satellites that stand still above the equator and send corrections for GPS: orbits, clocks and the ionosphere. The firmware hands over raw samples as for Galileo, the main processor does the rest (`src/sbas.c`, `geo.c`):

- **All 39 codes, 120 to 158**, so every system: EGNOS (Europe), WAAS (North America), MSAS (Japan), GAGAN (India), SDCM (Russia), BDSBAS (China, once called SNAS), KASS (Korea), SouthPAN (Australia, New Zealand), ANGA (Africa), A-SBAS (Algeria), Pak-SBAS, UK SBAS, and what may come: SACCSA (Latin America) has no code yet. The codes agree with the [official list](https://www.gps.gov/sites/default/files/2026-02/L1CA-PRN-code-assignments-2026-Jan_2.pdf) of January 2026. The satellites that should be above the horizon are tried first, the others now and then, because they are moved sometimes. If nothing is there, it searches less often
- One that was found twice at the same place of its code is followed in the endless samples. Its messages go to the position, and to apps (`GnssNavigationMessage` of type SBS; NMEA: GSV with numbers 33 to 64, quality 2 in GGA when four satellites or more are corrected)
- Fast and long term corrections, the ionosphere's grid, and the distance to the SBAS satellite itself. Four minutes every ten bring the ionosphere, which stays good for ten minutes. The corrections of clocks are only good for half a minute, so they count while the satellite is followed
- SBAS messages have no signature, unlike Galileo's

**No real one was received on the tablet yet**: seen from Italy the satellites stand in the south, 30 to 40 degrees high, and nothing of them came through its window. What was tested instead:

| Tested | Result |
|---|---|
| A real signal: [recording of the CTTC in Barcelona](https://gnss-sdr.org/my-first-fix/) of 2013, made into samples of this receiver (`test/l1-file.c`) | EGNOS 120 found at 39 dB-Hz, 52 of 52 messages in 55 s right |
| Real messages: MSAS on 21 January 2011 (log of a Furuno GW-10, from RTKLIB) with the GPS orbits of that hour (`test/sbas-real.c`) | 160 messages right. Orbits and clocks change by up to 13 m, but in the distance only 0.1 to 0.7 m are left, as it has to be |
| Simulated samples of this receiver (`test/sbas.c`) | all 39 codes found at 32 dB-Hz, none taken for its neighbour, every message right; at 27 dB-Hz 12 messages in 16 s, all right; distance within 1 to 6 m |
| On the tablet: an artificial satellite of 36 dB-Hz, mixed into the live samples (`test/fake-sbas.h`) | found, confirmed 23 s later, followed, 87 of 87 messages right in 87 s; GPSTest shows S123. Each search takes 1.2 s of processor time, at low priority |
| Simulated position with wrong GPS clocks that only the messages know (`make test`) | four runs: worst error 11.7, 2.5, 4.5 and 23.1 m without, 4.5, 2.9, 3.0 and 5.4 m with SBAS |

If you receive one: `logcat -s kgnss` shows `SBAS: S123 34.5`, and a report is very welcome.

## QZSS L1S: corrections and warnings for Japan

The satellites of QZSS send a second signal on L1 that is built like SBAS, with codes 183 to 191 ([IS-QZSS-L1S](https://qzss.go.jp/en/technical/ps-is-qzss/ps-is-qzss.html)). It is received in the same way. Different is what it says:

- **SLAS**: 13 ground stations from Hokkaido to Ishigaki measure how wrong the distance to each satellite of GPS and QZSS is at their place. With the nearest station's numbers the position needs no model of the air. Used up to 60 s after they were sent, instead of SBAS
- **Warnings** of earthquakes, tsunamis and so on (DC Report, messages 43 and 44) go to apps as raw messages, as Android has it for SBAS

| Tested | Result |
|---|---|
| Real signals: [recording of T. Takasu](https://gpspp.sakura.ne.jp/pocketsdr/), Tokyo, 27 March 2025, its L1 channel made into samples of this receiver (`test/l1-file.c`) | L1S 184, 185, 186 and 189 followed at 32 to 45 dB-Hz, and MSAS 129 and 137; each 33 of 33 messages right |
| What the messages say (`test/sbas-real.c`) | corrections of 13 stations for 7 to 10 satellites each. Beside the broadcast orbits and models of the air of that hour 1.5 to 4.3 m are left on average, at one station 6.5 m: that is about what the models are wrong |
| Simulated position with wrong clocks (`make test`) | worst error 13.2 m without, 4.2 m with SLAS |

## NavIC (IRNSS) on L1

The Indian satellites from NVS-01 (2023) on send a civil signal on 1575.42 MHz ([ISRO-NAVIC-ICD-SPS-L1-1.0](https://www.isro.gov.in/media_isro/pdf/SateliteNavigation/NavIC_SPS_ICD_L1_final.pdf)). The older ones only send on L5 and in the S band, which this radio cannot receive. So today this adds one or two satellites, visible from Asia, the Indian Ocean, Australia and the east of Africa.

- Codes for all 14 numbers; the pilot is followed, its second code gives the place within 18 s; the messages come from the other half of the signal (BCH, interleaver, LDPC decoder of [PocketSDR](https://github.com/tomojitakasu/PocketSDR), checksum) (`src/navic.c`)
- The orbit counts for the position, with the difference between NavIC's and GPS' time as one more unknown. Apps get the raw measurements and messages (IRNSS, type IRN L1), NMEA has `$GIGSV`
- The document leaves open in which direction the interleaver works: the symbols are written by rows of 46 and sent by columns of 38. This was decided by the checksum of a real frame

| Tested | Result |
|---|---|
| A real signal: NVS-01 (I10) in the same recording from Tokyo | found at 107 σ, no other of the 14 codes above 6.8 σ (limit 8.5); followed at 40 dB-Hz; the one whole frame in it is right, without a wrong symbol. Its orbit is 0.21 m and its clock less than 0.01 m beside the one that was published for L5 |
| Simulated samples of this receiver (`test/navic.c`) | found and followed at 28 dB-Hz, 98 % of the symbols right; at 26 dB-Hz 92 %, still enough for the decoder |
| Simulated frames with noise, and a position in Bangalore (`make test`) | about 100 wrong symbols of 1200 corrected; both satellites used |
| On the tablet: an artificial NavIC 6 above 32.5 degrees east, mixed into the live samples (`test/fake-sbas.h`) | found at 30 dB-Hz, confirmed 14 s later, followed beside five Galileo satellites, every frame right; used in the position; GPSTest shows it with elevation and azimuth |

## Galileo's signature (OSNMA)

Anybody with a cheap transmitter can pretend to be a satellite. Galileo signs its messages since 2025, and this library checks that **on the device, without a network**, after the [ICD 1.1](https://www.gsc-europa.eu/sites/default/files/sites/all/files/Galileo_OSNMA_SIS_ICD_v1.1.pdf):

1. The firmware hands over all raw samples without an end. `src/galnav.c` follows up to five Galileo satellites in them (pilot E1-C for the carrier, E1-B for the message), `src/osnma.c` collects the pages.
2. The root key has an ECDSA signature (P-256 or P-521). The public key is built in (number 2, in use since December 2025), and new ones are accepted from the satellites if they fit the built-in Merkle tree.
3. Every 30 s the satellites publish the key of the half minute before. With it the tags of the orbits are checked.
4. A right signature: the signed orbit takes the place of the one from the internet if it is newer, or if that one is more than 30 m off. A wrong one twice (four times if the message had to be put together): **the satellite is not used** for ten minutes, or until a right one comes.

| Tested | Result |
|---|---|
| all 19 official test vectors of the ICD | up to 13,680 tags in each, no false alarm; new keys, a revoked key and "do not use" are understood |
| the same with one bit of an orbit changed under a right checksum | 142 of 142 checks wrong |
| live at a window, 27 December 2026 | root key after 6.5 minutes, 6 signatures of it, 4 keys and 25 tags right, none wrong |
| these pages again with one satellite forged | all 9 checks of E34 wrong, or 4 of E05; the others stay right |
| live on the tablet, one bit of every received orbit changed before the check (`kgnss -F 99`) | E15 after 6 minutes and E05 half a minute later: "WRONG SIGNATURE, not used any more" |
| pages lost by weak signals (1 h of a test vector) | 0 / 10 / 20 / 40 / 60 % lost: 11303 / 8765 / 6748 / 3164 / 1091 tags |

What it needs and what it cannot do:

- About 23 dB-Hz. Below that the pages have errors, and a satellite counts as *not checked*, not as forged. The first time the root key needs up to ten minutes; later it is known (`osnma.bin`), and one to two minutes are enough if the satellites in view send signatures: not all of them do all the time.
- 13 % of one Cortex-A53 at 1.6 GHz for each satellite and 4 % for the stream. So without a pause only while an app reads navigation messages; else at most four minutes twice per hour.
- GPS, GLONASS and BeiDou do not sign anything. They can only be compared with the others.
- A recorded signal that is sent again a little later has right signatures. That is only noticed if the clock of the system is right.
- Apps get the original pages (`TYPE_GAL_I`), so [GPSTest](https://github.com/barbeau/gpstest) can check them once more by itself.

Other implementations: [daniestevez/galileo-osnma](https://github.com/daniestevez/galileo-osnma) (Rust), [Algafix/OSNMA](https://github.com/Algafix/OSNMA) (Python, has the test vectors in a handy format). No code was taken from them.

## Assisted GPS and privacy

Usual SUPL clients send the mobile phone cell and the number of the SIM card (IMSI) to the server. This one sends the same invented cell and number from every device, and never the position: Google's server delivers the orbits of all satellites anyway. The server sees the IP address, as with every connection. The connection is encrypted, and the certificate of the server is checked.

It asks only while an app uses GPS, only if "assisted GPS" is on (`settings get global assisted_gps_enabled`), and at most every two hours. Android tells this to the library only if the GPS service declares the capability `MSB`, and the service needs the group `inet` and network rights in SELinux, see `android/sepolicy.rule` and `android/lineageos-gnss-service.patch` (for the service of the LineageOS port).

**In a ROM build** a GNSS HAL may not use the network at all (`hal_neverallows.te` of Android's sepolicy), so there the library works without this and the first position takes longer, until somebody writes a small service of its own for it. A Magisk module can allow it, see `android/sepolicy.rule`. The rest of what a ROM needs is in [this pull request](https://github.com/alessandro-fontana/android_device_samsung_gtaxlwifi/pull/1).

## Parts

- [`PROTOCOL.md`](PROTOCOL.md): how to talk to the core: start, frames ("BETP"), search list, measurements, navigation data
- `src/betp.c`, `session.c`, `list.c`: the protocol
- `src/nav.c`, `engine.c`: orbits and position
- `src/supl.c`: the SUPL client with its own LPP decoder, 640 lines, no other dependency than the device's `libssl`
- `src/gal.c`, `e1c.h`: Galileo E1-C from raw samples, and its codes (from the public ICD)
- `src/sdr.c`, `sdr-file.c`: GPS and Galileo from a recording of raw samples, on a PC
- `src/follow.c`, `galnav.c`: follows Galileo satellites in the endless stream and reads their messages
- `src/osnma.c`, `p521.c`: Galileo's signature; P-256 is from [micro-ecc](https://github.com/kmackay/micro-ecc)
- `test/osnma`: runs the official test vectors; `test/hal.c`: loads the library as Android does and prints what apps get
- `src/hal.c`: the Android library with the classic `hardware/gps.h` interface
- `src/kgnss-cli.c`: a command line program for Linux and Android
- `src/test.c`: tests with simulated satellites
- `scripts/capture.py`, `meas.py`: decoders for recordings of the traffic (debugfs of the kernel driver)
- `src/predict.c`: orbits for later days, by numerical integration
- `scripts/predict-orbits.py`: the predicted orbits of the IGS (SP3) as broadcast orbits, for those who want to offer downloads

## Security

The library runs in a system service and takes data from outside: from the core (whose messages follow what the radio receives) and, with assisted GPS, from a server. `scripts/fuzz.sh core` and `scripts/fuzz.sh supl` run this code with random and changed input under address and undefined behaviour checks (clang, libFuzzer). On 26 December that found four faults, now corrected: a version message shorter than four bytes was read beyond its end, and a senseless clock, time or frequency of the core was calculated with instead of refused. After that 120,000 inputs made from real recordings, and 380,000 for the server's answers, found nothing more, nor did 434,000 for the new LPP decoder on 27 December. Not covered: orbit files, which only the library itself writes.

## Building

```sh
git clone --recursive https://github.com/ElDavoo/open-exynos-gnss
cd open-exynos-gnss
make test                              # on any Linux PC
NDK=/path/to/android-ndk ./build-android.sh   # out/gps.default.so, out/kgnss
python3 scripts/extract-firmware.py gpsd kepler-k140.bin
```

On the device: `gps.default.so` goes to `/vendor/lib64/hw/`, the firmware to `/vendor/firmware/open-gnss-k140.bin` (or the vendor's as `kepler-k140.bin`), `android/gps_debug.conf` to `/vendor/etc/`, and the SELinux rules are in `android/sepolicy.rule`. The kernel needs the driver for the core ([linux-exynos7870](https://github.com/alessandro-fontana/linux-exynos7870/pull/2)) and a running modem, as the core uses the modem's radio chip.

This branch also works with the driver in the kernel's GNSS subsystem ([linux-exynos7870](https://github.com/ElDavoo/linux-exynos7870/tree/upstream/sx9500-gnss), `drivers/gnss/exynos7870.c`), where the core is `/dev/gnss0` with protocol `BETP` and the kernel loads the firmware and boots it. That interface gives no access to the raw samples, so Galileo from samples, OSNMA, SBAS and NavIC are not available with it. Tried indoors on an SM-T585: search list, symbols and signal strength as with the other driver; no position was waited for.

## Related projects

- [open-exynos-gnss-firmware](https://github.com/ElDavoo/open-exynos-gnss-firmware): open firmware for the core itself
- [open-exynos-mfc](https://github.com/ElDavoo/open-exynos-mfc): open firmware for the video codec of the same chip
- [open-qca9377-firmware](https://github.com/ElDavoo/open-qca9377-firmware): open firmware for the Wi-Fi chip of the same tablet (Qualcomm QCA9377, ath10k)
- [exynos-modem](https://github.com/Trijal08/exynos-modem) has an open service for the newer KEPLER core in the Pixel 9, which calculates the position by itself
- [shannond](https://github.com/a3y17lte-mainline/hardware_samsung_shannond): open radio service for the modem of the same chip

## Licence

MIT. RTKLIB (submodule) and the LDPC decoder of PocketSDR (`third_party/PocketSDR`) are BSD-2-Clause, the Android headers in `third_party/android` are Apache-2.0.

This is interoperability work, not connected to Samsung. It was written with the help of an LLM (Claude), from recordings on the author's own tablet.
