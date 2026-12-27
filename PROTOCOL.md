# Samsung K140 "KEPLER" GNSS core (Exynos 7870): host protocol

Written from recordings of the traffic on an SM-T585, from the text messages of the chip's own firmware (`K140_TRK_RAM_4.0.28.a2`), and from a disassembly of the vendor's `gpsd`, which was only used to understand the messages. Numbers are little endian. "Tick" is one period of the receiver clock, nominal 16.369 MHz.

The core only searches, tracks and measures. **The host calculates the position**, decodes the orbits and tells the core what to search for.

## Starting the core (`/dev/gnss_ipc`)

The modem has to be running: it owns the radio chip.

1. Reset (`GNSS_IOCTL_RESET`).
2. Boot commands (`GNSS_IOCTL_REQ_BCMD`: flags, command, parameter 1, parameter 2): `0x21`, then `0x22`, which returns the chip id `0x03440411`. Command 5 reads a word of the core's memory, command 6 writes one.
3. Load the firmware: `0x2a350` bytes at 0. The 512 bytes from offset 4 are settings (26 MHz clock, its error in ppb, 96250 Hz, 1023, ...). The vendor program changes three of the defaults: 0x10 = `0x3ff`, 0x50 = `0x203b`, 0x1b4 = `0x16`.
4. Command 1 with flags 4 and parameters `0x50000000`, `0x2a350` starts it.
5. After about 10 ms the core sends `0x34` and `0x3d`. Send `0x2b` and `0x07`. After about 0.1 s it reports the version (`0x4d`), then `0x4e`: ready. Send the first search list.

## Frames ("BETP")

`a0 a3`, u16 length, u16 protocol (5; bit 15: with checksum), u16 message, payload, CRC-32 (IEEE, over length to payload) if bit 15 is set, `b0 b3`. The host has to send the checksum; the core does not.

## Core to host

| Message | Content |
|---|---|
| `0x34` | power status: u32 size, u32 32768 Hz counter, u32 0, u64 clock (ticks), u32 state, u16. The clock here connects the core's time to the host's |
| `0x3d` | calibration and noise values, for information |
| `0x3e` | log text from byte 16 |
| `0x49` | measurements, once per second |
| `0x4d` | version text |
| `0x4e` | ready |
| `0x51` | navigation data |
| `0x52` | 9 bytes, once per second |

### `0x49` measurements

u16 full size (`0x15d0`), u16 0, then a structure whose trailing zeros are not sent: u32 clock, u32 clock high, u32 count (low byte), records of 116 bytes:

| Offset | Type | Meaning |
|---|---|---|
| 0x00 | u8 | satellite, see below |
| 0x02 | u16 | flags: 0x01 tracked, 0x20 satellite time given, 0x08 the time was read from the satellite, 0x200 carrier locked. **Without 0x08 the time is the one of the search list**: right within the data bit of 20 ms, but off by the error of the host's clock |
| 0x04 | u32 | clock at the time of the measurement, ticks |
| 0x08 | u32 | bits 0-6: fraction of a tick in 1/128 |
| 0x10 | s64 | carrier phase |
| 0x18 | s32 | intermediate frequency in 16.369 MHz / 2^35: Doppler = 96250 Hz + clock error * carrier frequency - value |
| 0x1e | u8 | satellite time: milliseconds, 0-19 |
| 0x20 | u32 | satellite time in 20 ms: GPS week time, BeiDou week time, GLONASS day time (Moscow) |
| 0x24 | s32 | carrier wavelengths to add to the pseudorange. The sum is offset by an unknown constant, but its changes per second have a noise of 0.4 m at 24 dB-Hz and 1 to 3 m at 15 to 18 dB-Hz, instead of 5 to 10 m |
| 0x28 | s32 | the same in 1/1024 |
| 0x2c, 0x30 | s32, u16 | open firmware since 0.7, valid if u8 0x33 = 0xa5: phase of the carrier, whole wavelengths and 1/65536, growing with the distance. Unknown start, and half a wavelength uncertain. 0.02 to 0.05 m/s from one second to the next |
| 0x32 | u8 | the same: counts how often the phase was lost |
| 0x42 | u16 x n | signal strength in 0.1 dB-Hz, newest first |

Byte 13 of the message (after the count): with the open firmware since 0.7 0x80 + gain of the receiver, 0 to 31 steps.

The frequency (`0x18`) of the other systems has a constant error against GPS, measured with the device at rest in ten recordings:

| | vendor's firmware | open firmware |
|---|---|---|
| BeiDou: the value is lower by | 875.0 - 5.9 Hz | 875.0 Hz |
| GLONASS: lower by | 0 | 5.9 Hz |

875 Hz is 96250 * (1 - 1561.098 / 1575.42). 5.9 Hz seems little, but it is 1.1 m/s: with a wrong value the position of a resting device drifts away.

Pseudorange = c * (time of the measurement - satellite time). Compared with public orbits this is right within 10 to 15 m (one sigma, at a window).

### `0x51` navigation data

u32 size, u8 satellite, u8 subframe or string, u16 one bit per valid word, u32, u32 time in 20 ms (GLONASS: 10 ms), then ten u32 words, then flags. `0x01010101` marks a missing word.

- GPS: 30 bits, with the last two bits of the word before in bits 31 and 30, as the parity needs them.
- GLONASS: 85 bits in words of 25, 25, 25 and 10 bits; the last one is shifted left by 15.
- BeiDou, the vendor's firmware: sorted, the 22 bits of information first, then 4 check bits of the first and 4 of the second code word. The first word is as transmitted. In about half of the messages all ten words are
  inverted: then the first 11 bits are 0x0ed instead of 0x712. The check bits do not show this, because an inverted code word is a valid one, too.
- BeiDou, the open firmware: 30 bits as transmitted, the two code words bit by bit in turns, and never inverted.

### Satellite numbers

| Number | Satellite |
|---|---|
| 1-32 | GPS |
| 70-83 | GLONASS **frequency channel** + 77 (channels -7 to 6). The satellite itself is only known from its navigation data |
| 120-138 | SBAS (this software uses 221-240 for 139 to 158; the core knows none of them) |
| 139-175 | BeiDou + 138 |
| 193, 194 | QZSS |

### Only with the open firmware ([open-exynos-gnss-firmware](https://github.com/ElDavoo/open-exynos-gnss-firmware))

| Message | Direction | Content |
|---|---|---|
| `0x4f` | to the host | the core has lost its clock, please start it again |
| `0x50` | both | the end: the firmware turns its radio off, answers with the same message and sleeps. The host waits for it for up to 1.3 s |
| `0x54` | to the core, with each search list | u32 size 12, u32 uncertainty of our position in m, u8 1 if there is a position. The size of the search windows follows from it |

It reports its version as `open-exynos-gnss firmware ...`, and uses other numbers for some satellites, because those of the vendor's leave no room for all of BeiDou:

| Number | Satellite |
|---|---|
| 176-201 | BeiDou C38 to C63 |
| 211-220 | QZSS 193 to 202 (J01 to J10), since version 0.4 |

Inside the library only, never sent to the core: 33-46 are NavIC I01 to I14, 241-249 the L1S signals 183 to 191 of QZSS, 84-119 are Galileo E01 to E36 (`src/gal.c` adds such records to message `0x49`).

The bits of the QZSS mask in the search list mean the same with both: bit 0 is QZSS 193.

## Host to core

| Message | Content |
|---|---|
| `0x07` | `01 00 84 ff`: log settings |
| `0x2b` | `03 00 00 00 01 00 01` |
| `0x12` | u32 16, u64 clock, u32 clock offset in Hz (15 bytes sent): the frequency error found by the position solution |
| `0x13` | search list |
| `0x54` | only the open firmware: u32 12, u32 uncertainty of the position in m, u32 1: there is a position |
| `0x50` | only the open firmware: the end, it switches the radio off and answers with the same |
| `0x55` | only the open firmware, since 0.6: u32 8, u16 number of blocks of 1 KB of raw samples, then into the shared memory, see `HARDWARE.md` there. Since 0.7 also with u32 12 and the number of blocks as u32 at 8; 0xffffffff: without an end, 0: stop |

### `0x13` search list

Header (76 bytes): u32 size of the rest without the list (`0x9a8`), u8 sequence, u8, u16 flags (0x4001 nothing known, 0x7001 or more: position known), satellite masks: u32 GPS 1-32, u32 GLONASS from 70, u32 QZSS from 193, u32 SBAS from 120, u32, u32, u32 0x1f: BeiDou 139-143, u32 BeiDou from 144.

Then entries of 48 bytes. All start with the u64 clock they are valid for.

1. The clock: u32 GPS time of week, u32 nanoseconds, u32 GPS week, u32 0x3b, u32 0, u32 time uncertainty, u32 0x1ff, u32 clock offset in Hz (96250 = nothing known), u32 0xf63, u32 0x31c10648.
2. Satellite 0, the default search: as below, with +-8456 Hz.
3. One per satellite:

| Offset | Type | Meaning |
|---|---|---|
| 0x08 | u8 | satellite |
| 0x09 | u8 | 1: position in the code is known, 2: search |
| 0x0a | u16 | 1: search everything (the rest is zero), 3: with a prediction |
| 0x0c | u32 | expected satellite time in 20 ms |
| 0x10 | u32 | position within the millisecond, in 2^-21 ms |
| 0x14 | u32 | uncertainty of the time in ms: 0 when known, 10, or 2510 with a time from the system |
| 0x18 | u16 | milliseconds, 0-19 |
| 0x1a | u16 | uncertainty in ms, 0 or 10 |
| 0x1c | u32 | expected intermediate frequency in 16.369 MHz / 2^35: 96250 Hz + clock error - Doppler |
| 0x20 | u32 | its uncertainty, same unit: about 55 Hz when known, 1100 Hz for a search |
| 0x24 | u32 | flags: 1 with a known position, 0x200 for a search |
| 0x28 | u8, u8 | direction / 2, elevation in degrees |
| 0x2a | u16 | 4 above 15 degrees, else 3 |

Zeros at the end of the message are not sent, so the last entry is shorter.

The names of the framing (BETP, SiRF) also appear in the open service [kepler-gnssd](https://github.com/Trijal08/exynos-modem) for the newer core in the Pixel 9. That core calculates the position itself and uses other messages.
