# XIAO nRF52840 ANT bridge

Standalone firmware for the Seeed Studio XIAO nRF52840 (including Pre-Soldered). This is a separate build in the treadmill repository. ESPHome integration is disabled in the normal configuration; see [optional transports](../../docs/guides/OPTIONAL_TRANSPORTS.md).

## Build

Required external dependencies:

- Nordic nRF5 SDK **17.1.0**.
- Garmin ANT **S212 7.0.1** API headers and SoftDevice hex.
- GNU Arm Embedded compiler; verified with **10-2020-q4-major**.

Obtain ANT dependencies and the ANT+ network key through [Garmin's downloads](https://developer.garmin.com/ant-program/downloads/) and [SoftDevice downloads](https://developer.garmin.com/ant-program/nrf5-sdk/). Keep them outside the repository.

Copy `config/ant_private.example.h` to `config/ant_private.h` and configure your SoftDevice license key and ANT+ network key. The example contains placeholder keys and is not a usable radio configuration.

The image is generic: every board (treadmill, bike) runs the same build. It opens no ANT channel until ESPHome sends a `[CFG:...]` line with the roles and device IDs (see the UART contract in [optional transports](../../docs/guides/OPTIONAL_TRANSPORTS.md)). ESPHome repeats it every five seconds and after each `[ANT BOOT ...]`; the XIAO applies changes at runtime by closing and reopening the affected channels, and acknowledges them with `[ANT CFG ...]`. Changing a sensor therefore needs only an ESPHome OTA update, not SWD. Receive ID 0 pairs with any device of that type and reports the paired device's real ID; footpod ID 0 derives an ID from the chip.

```sh
make -C firmware/xiao-ant \
  NRF5_SDK_ROOT=/path/to/nRF5_SDK_17.1.0_ddde560 \
  ANT_S212_ROOT=/path/to/ANT_s212_nrf52_7.0.1.API \
  GNU_INSTALL_ROOT=/path/to/gcc-arm-none-eabi-10-2020-q4-major/bin/
```

Output: `build/xiao-ant.hex`, `.elf` and `.map`. The application starts at `0x12000`, after S212/MBR, and reserves the SoftDevice RAM region below `0x20000B80`. The Makefile compiles the SDK's standard SDM profile directly; the SDK is not vendored or modified.

## Installation

Plan on an SWD programmer connected to the XIAO's SWD pads for initial installation and recovery. Install S212 7.0.1 and the application together. This firmware does not provide a USB bootloader or OTA updates. Replacing the factory SoftDevice/bootloader may remove normal USB sketch upload; do not assume the stock USB upload procedure can install this application.

Flash commands are deliberately not run by the build. Before installing, preserve anything needed from the existing board firmware and confirm the programmer, reset connection and erase procedure. The XIAO UART pins are D6 TX (P1.11) and D7 RX (P1.12); all signal levels are 3.3 V. [Seeed's hardware and SWD guide](https://wiki.seeedstudio.com/XIAO_BLE/).

## Verification status

The application has been cross-compiled with the real SDK and S212 headers. Host tests cover telemetry parsing, speed/cadence units, stale data and distance resets. Test builds use a placeholder network key and are **not ready to flash**. Radio timing, XIAO startup, Garmin pairing, HRM reception and cadence availability require hardware testing.

HR-RD (Heart Rate–Running Dynamics) is the leading candidate for HRM Pro Plus ANT cadence and is not implemented yet. It is a standardized ANT+ profile, distinct from the standalone RD and SDM profiles. Its channel configuration, transmission-enabling requests and cadence pages still need verification. Channel 2 only accepts standard SDM page 2/3 cadence. No synthetic cadence is substituted when this source is unavailable.
