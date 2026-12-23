# RTKuWaveESP32

Firmware for displaying live dual-antenna GNSS heading from a Unicorecomm
UM982 RTK/heading receiver on ESP32.

## Current build: Round TFT on the MOZIHAO ESP32-S3+UM982 combo board

- **Board:** MOZIHAO ESP32-S3+UM982 combo board, silkscreen "RTK_EVB"
  (ESP32-S3-WROOM-1-N16R8 + UM982 on one PCB, dual SMA antenna inputs
  with onboard bias-tees). Manufacturer's manual/schematic is included
  in this repo as `Mozihao_UM982_ESP32_S3.pdf`.
- **Display:** 360x360 round SPI TFT, GC9B72 driver.
- Live heading (degrees), compass point, heading solution status,
  number of satellites used in the heading solution, and an 8-character
  Maidenhead grid locator, all shown on the round display.
- Self-hosted WiFi access point with a live-updating JSON status page
  at `http://192.168.4.1`.
- Configurable mounting-offset correction for antennas that aren't
  mounted fore/aft on the structure's true heading axis.

## Files

| File | Purpose |
|---|---|
| `heading_display_um982_round_combo.ino` | Main firmware |
| `webpage.h` | Web UI served by the firmware (must stay alongside the `.ino`) |
| `Mozihao_UM982_ESP32_S3.pdf` | Board manufacturer's manual/schematic |

## Getting started

1. In the Arduino IDE, install the **esp32** board package ("Arduino
   ESP32 boards") and select an **ESP32S3 Dev Module** profile matching
   the ESP32-S3-WROOM-1-N16R8 (16MB flash, 8MB PSRAM, OPI PSRAM mode).
2. Install libraries:
   - **GFX Library for Arduino** (by moononournation) via the Library
     Manager.
   - **Arduino_GC9B72** (by MaliosDark) - not in the Library Manager
     index, add as a ZIP library from
     https://github.com/MaliosDark/Arduino_GC9B72
3. **One-time receiver setup.** Dual-antenna heading computation is not
   enabled by default on every UM982 unit. Connect a terminal to the
   UM982's own debug Type-C port (Serial Port 2) at 115200 baud and send:
   ```
   CONFIG SIGNALGROUP 3 6
   CONFIG HEADING VARIABLELENGTH
   SAVECONFIG
   ```
   This persists in the receiver's flash and only needs doing once per
   unit.
4. Flash `heading_display_um982_round_combo.ino` with `webpage.h` kept
   in the same sketch folder.
5. Connect your antennas, power up, and either read the round display
   directly or join the ESP32's WiFi access point and browse to
   `http://192.168.4.1` for the live status page (SSID/password are set
   near the top of the `.ino`).

## Notes

- If your antennas are mounted off the structure's true heading axis
  (e.g. 90 degrees to one side), set `HEADING_OFFSET_DEG` near the top
  of the `.ino` to correct for it.
- Some UM982 firmware revisions reject the log name `UNIHEADINGA` and
  only accept `HEADINGA` (the two are otherwise identical field-for-
  field) - this firmware requests both at boot so it works either way.

## Status

Tested and working end-to-end on the bench: heading, position, grid
locator and the WiFi status page all confirmed against a known-good
reference heading. More builds (alternate displays, additional sensors)
may be added to this repository over time.
