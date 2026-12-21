# AcuraClockFix

Firmware that fixes the GPS week-number rollover bug on Acura/Honda navigation units using the GN-80 GPS receiver. It sits inline on the GPS serial link (`9600` baud, `8O1`) and intercepts `0x75` position/date/time packets on the fly:

- Advances both the current and previous 3-byte BCD dates (`[YY, MM, DD]`) by **7,168 days** (1,024 weeks).
- Recomputes the XOR checksum over bytes `[2..45]`.
- Handles `DLE` (`0x10`) byte-stuffing on input and output (including when the updated checksum equals `0x10`).
- Passes all other serial traffic (and malformed/unrecognized frames) through unmodified.

## The GPS Week-Number Rollover Bug

Legacy GPS satellite navigation messages encode the week number as a **10-bit** unsigned integer (values `0` through `1023`). That gives a total cycle of:

```text
2^10 = 1,024 weeks × 7 days/week = 7,168 days
```

(~19.6 years). Every 1,024 weeks the broadcast week number rolls back over to `0`. Older receivers like the GN-80 do not track the extra rollover epoch, so after a rollover they report dates that are off by **exactly 7,168 days** in the past. This firmware compensates by adding `7168` days back to each reported fix date in the `0x75` packet before forwarding it to the navigation unit.

The first rollover after 2000 occurred on **2019-04-07**, which is what requires the current `1,024`-week (`7,168`-day) offset. **This code will no longer produce the correct date after the next rollover on 2038-11-21**, at which point the offset will need to be doubled to `2,048` weeks (`14,336` days).

## Attribution

This project builds on the prior work from these repositories:

- [davidsclee/HondaSatNavClockFix](https://github.com/davidsclee/HondaSatNavClockFix)
- [pdaderko/PIC-Projects — Navi_Clock_Fix.X](https://github.com/pdaderko/PIC-Projects/tree/main/Navi_Clock_Fix.X)

## MCU Bit-Width Agnostic Rewrite

This codebase is a rewrite of the original fix designed to be agnostic to MCU bit-width (**8-bit, 16-bit, and 32-bit**):

- Uses explicit fixed-width integer types (`uint8_t`, `uint16_t`, `uint32_t`) throughout.
- Avoids 16-bit overflows and keeps date math within the GN-80's supported 2000–2099 window using 2-digit years.
- Decouples the core protocol and calendar logic (`lib/gps_rollover/`) from `Serial` by writing output bytes through a plain C function pointer callback (`WriteByteFn` + opaque `void* ctx`), with no heap allocation or `std::function` overhead.

As a result, the same `gps_rollover` library builds cleanly for 8-bit AVR (e.g. ATmega328 Pro Mini), 16/32-bit MCUs, and native host-side unit tests.

## Configuration (`platformio.ini`)

This project was built using [PlatformIO](https://platformio.org/). Before building or uploading, update `platformio.ini` to match your hardware and local environment:

- **`platform`, `board`, `framework`**: set for your target MCU.
- **`upload_port` / `monitor_port`**: update to your USB-to-serial device path (e.g. `/dev/cu.usbserial-*` on macOS).
- **`default_envs`**: kept set to the target MCU environment so `pio run` (or build/upload in your IDE) doesn't try to build the tests which are meant to be run on your computer.
- **`[env:native]`**: defines the host-side GoogleTest environment (`test_framework = googletest`).

## Testing

### 1. Host-Side Unit Tests (GoogleTest)

All functions in `lib/gps_rollover/` (BCD helpers, leap year & month length checks, date rollover, checksum calculation, packet patching, and the `GpsStreamPatcher` state machine) are covered by GoogleTest unit tests in `test/test_gps_rollover/test_main.cpp`.

**From the terminal:**

```bash
pio test -e native
```

Add `-v` for verbose GoogleTest output.

**From VS Code / PlatformIO IDE:**

- Open the PlatformIO sidebar and run **Project Tasks → `native` → `Advanced` → `Test`**.
- To resolve IntelliSense squiggles on `<gtest/gtest.h>`, run **`PlatformIO: Pick Project Environment`** (`Cmd+Shift+P`) and select `env:native` (switch back to your MCU env before uploading).

### 2. Serial Injection Testing (`test/serial_inject/send_test_packet.py`)

For hardware-in-the-loop testing on a bench, `send_test_packet.py` sends a valid `DLE`-stuffed `0x75` packet over a USB-to-serial adapter (**TX-only** connected to the MCU's **RX** pin at `9600 8O1`). It never reads from the serial port, so you can monitor the MCU's TX output separately (e.g. with a second adapter or logic analyzer) and compare against the printed expected patched dates (`+7,168` days).

#### Setup

Create and activate the virtual environment, then install `pyserial`:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r test/serial_inject/requirements.txt
```

#### Usage

```bash
# Send the default 0x75 packet (curr: 2006-08-15, prev: 2007-01-01)
python test/serial_inject/send_test_packet.py -p /dev/cu.usbserial-1440

# Exercise DLE byte-stuffing and wrap with non-0x75 pass-through dummy packets
python test/serial_inject/send_test_packet.py -p /dev/cu.usbserial-1440 -s -m

# Send custom dates repeatedly every 1.0s
python test/serial_inject/send_test_packet.py -p /dev/cu.usbserial-1440 -d 2006-08-15 -P 2007-01-01 -r 5 -i 1.0

# Preview the exact hex bytes without opening the serial port
python test/serial_inject/send_test_packet.py -p /dev/cu.usbserial-1440 -s -m -n
```

#### Options

| Flag | Long Flag                 | Description                                                                                  |
| ---- | ------------------------- | -------------------------------------------------------------------------------------------- |
| `-p` | `--port`                  | _(Required)_ Serial port device path                                                         |
| `-d` | `--curr-date`             | Current fix date as `YYYY-MM-DD` (default: `2006-08-15`)                                     |
| `-P` | `--prev-date`             | Previous fix date as `YYYY-MM-DD` (default: `2007-01-01`)                                    |
| `-e` | `--empty-prev-date`       | Leave previous fix date as `00 00 00`                                                        |
| `-s` | `--include-dle`           | Set payload byte `[5]` to `0x10` to test DLE byte-stuffing                                   |
| `-m` | `--include-dummy-packets` | Wrap the `0x75` packet with `0x42` (stuffed) and `0x55` dummy packets to verify pass-through |
| `-r` | `--repeat`                | Number of times to transmit (default: `1`)                                                   |
| `-i` | `--interval`              | Delay in seconds between repeats (default: `1.0`)                                            |
| `-n` | `--dry-run`               | Print hex bytes without opening the serial port                                              |
