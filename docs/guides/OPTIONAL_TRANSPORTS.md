# Treadmill and bike builds: DirCon and XIAO ANT

This fork adds two separately flashed devices on top of the original treadmill project. `esphome/treadmill.yaml` (with `packages/00-core.yaml`) stays the original treadmill configuration; the fork's additions live in new packages and components. Since the merge of upstream 1.0.0-beta.6 the builds need ESPHome 2026.10 or newer (the vendored Nextion component), and the treadmill's first flash after that merge goes over USB (new partition layout for the workout archive).

| Build | Board | What it adds |
| --- | --- | --- |
| `config-treadmill.yaml` | Treadmill ESP32-S3 + XIAO nRF52840 | DirCon `KICKR RUN` (Zwift over Wi-Fi), heart rate and SDM cadence over ANT+, ANT+ footpod to the watch, BLE strap fallback |
| `config-bike.yaml` | Bike ESP32-S3 (2" touch display) + XIAO nRF52840 | DirCon `KICKR BIKE` controllable by Zwift and a Zwift Ride controller for turns and virtual shifting, ANT+ heart rate and bicycle power, two CYCPLUS BC2 shifters, resistance controller with a servo or stepper |

```sh
esphome run esphome/config-treadmill.yaml --device 192.168.10.82
esphome run esphome/config-bike.yaml --device 192.168.10.42
bash tools/test-transports.sh   # host tests for the components
```

The bike is described in [the smart bike plan](SMART_BIKE_PLAN.md), with hardware tests in [the bike hardware test checklist](BIKE_HARDWARE_TESTS.md). The XIAO firmware is in [`firmware/xiao-ant`](../../firmware/xiao-ant/README.md).

## DirCon

DirCon (`components/dircon`) advertises `_wahoo-fitness-tnp._tcp` via mDNS and serves Wahoo's TCP protocol, so Zwift connects over Wi-Fi instead of BLE. The phone and the ESP32 need a network that allows mDNS and TCP between them. A stable nine-digit serial derived from the ESP32 MAC is used in mDNS and Device Information. DirCon logs connections at INFO and request details at DEBUG.

### Treadmill: KICKR RUN (TCP 36866)

The network-only profile (`kickr_run.h`) follows [NordicFTMS's KICKR RUN implementation](https://github.com/mikepugh/NordicFTMS/blob/main/app/src/main/java/com/nordicftms/app/DirconServer.java): Device Information, Wahoo `EE01`/`EE0E`/`EE06`, FTMS, RSC and Heart Rate. Telemetry reuses the existing BLE characteristic values; RSC carries treadmill speed, distance and the ANT+ running cadence. Verified in Android Zwift: discovery, speed, heart rate, controllable pairing and physical incline.

FTMS target inclination, FTMS simulation grade and Wahoo slope/normalized grade go through the existing grade handler, so `Zwift Auto Incline` and the intensity setting apply. The grade is mapped between the measured deck grade at level 0 and at the maximum level ("Treadmill Real Grade At Zero/Maximum", upstream's settings; measured 0.7° and 4.6°, i.e. 1.2 % and 8.0 %, the fork's defaults), over the confirmed hardware range of 20 levels.

BLE server clients have priority: network control writes are rejected while a BLE client is connected. Among network clients, the first successful control writer owns control until its connection closes; losing the connection does not change the treadmill's speed.

### Bike: KICKR BIKE (TCP 36867)

The cycling profile (`cycling_profile.h`) runs without a BLE server: FTMS Indoor Bike Data, Cycling Power (crank data), Cycling Speed and Cadence and Heart Rate. A supplementary mDNS announcement (`mdns_announcement.h`) makes the instance visible to Android Zwift, which ignored the native responder's packets for it.

With `controllable: true` (`packages/bike/zwift-control.yaml`) it adds the FTMS Control Point, Machine Status and supported resistance/power ranges for Zwift's Controllable slot: Request Control, Reset, Start/Stop, target resistance, target power (ERG) and simulation parameters. The component validates and forwards targets to the resistance controller (`bike_controller`); the first client to request control owns it until it disconnects, which releases control. Zwift pairs it as Power and Controllable.

Power comes from the pedals over ANT+ (`ant_cycling`): instantaneous power and cadence from the XIAO become standard Cycling Power Measurements by integrating crank revolutions from cadence (`cycling_data/crank.h`). Counter resets cannot move output counters backwards, and stopped pedalling freezes them so Zwift shows zero cadence.

### Bike: Zwift Ride controller (TCP 36868)

The `zwift_ride` profile (`zwift_ride.h`) is a second network device, `KICKR BIKE PRO`, carrying only Device Information and the Zwift Ride service (FC82), so the BC2 buttons can take turns and shift Zwift's virtual gears. Pair it under Controls. Its unencrypted mode follows [BikeControl](https://github.com/jonasbark/swiftcontrol): Zwift writes `RideOn` to `00000003-19ca-…`, the device answers a bare `RideOn` on `00000004-…` and button states go out on `00000002-…` as controller notifications (opcode `0x23`, an active-low button map). Requests for device information (answered as a Zwift Click, a controller without trainer functions), input configuration, battery and settings are answered; trainer settings are acknowledged, and their virtual gear ratio (field 7 of the simulation parameters, ×10000) is Zwift's current gear (`on_ride_gear`).

The controller must not share the trainer's device. With FC82 added to `KICKR BIKE`, Zwift took it for a trainer speaking Zwift's own protocol: it sent its grade there and expected power the same way, so FTMS power disappeared. Zwift also cached that service list by the device's serial number and MAC and kept reconnecting to look for it, so the bike's identity changed once (`-bike2`, `0A-…`).

## XIAO ANT

The XIAO nRF52840 runs Nordic's S212 ANT SoftDevice and a generic firmware: ESPHome's `xiao_ant` component sends it the roles and device IDs at runtime, so both boards run the same image and no ID lives in the firmware. Channels:

| Channel | Role | Device type |
| --- | --- | --- |
| 0 | Footpod transmission to the watch (treadmill) | SDM 124 |
| 1 | Heart rate reception | 120 |
| 2 | Standard SDM cadence reception (treadmill; whether the HRM-Pro sends it is under test) | 124 |
| 3 | Bicycle Power reception, page `0x10` (bike) | 11 |
| 4 | Background scan for any device ("ANT Scan" switch; leave off while training) | any |

A device ID of `any` pairs with the first device of that type and logs its real ID (`Heart rate from ANT device 63870`); 0 disables a role. The HRM-Pro must be paired to the watch over ANT+ (it sends Running Dynamics only over ANT+). The XIAO footpod replaced the earlier esp32-ant bridge, whose software ANT radio corrupted the watch's Running Dynamics; with the XIAO, pace and Running Dynamics stayed clean through a full run.

Wiring (3.3 V logic, 115200 8N1):

| Treadmill ESP32 | XIAO | Bike ESP32 |
| --- | --- | --- |
| GPIO14 TX | D7 RX (P1.12) | `xiao_tx_pin` |
| GPIO21 RX | D6 TX (P1.11) | `xiao_rx_pin` |
| GND | GND | GND |

On the treadmill, `packages/optional/xiao-uart.yaml` sends the telemetry and reads the XIAO's lines; `xiao-ant.yaml` merges the heart-rate sources, shows the connection on the Nextion like the BLE strap did, and publishes the strap battery. Heart rate and cadence become unknown after five seconds without fresh samples; repeated sequence numbers do not count as fresh.

### BLE strap fallback (treadmill)

`packages/optional/ble-hr-strap.yaml` connects to a BLE strap for people without an ANT+ strap (e.g. a Polar H10): with `ble_hr_mac: "00:00:00:00:00:00"`, the first nearby strap advertising heart rate (RSSI above −75 dBm) while no ANT+ heart rate is present. Straps whose BLE name contains a `ble_hr_blacklist` entry ("HRM-Pro") are never used over BLE. "Heart Rate Source" selects Auto (ANT+ first), ANT+ only or BLE only.

### UART contract

```text
ESP32 -> XIAO: [TM:00850:0000:00152:03]
ESP32 -> XIAO: [CFG:0B:63870:0:0:23063]
XIAO -> ESP32: [ANT CFG roles=0B hr=63870 cadence=0 power=0 footpod=23063]
XIAO -> ESP32: [HR:63870:150:42]
XIAO -> ESP32: [CAD:12345:1700:42]
XIAO -> ESP32: [PWR:54321:250:90:42]
XIAO -> ESP32: [HRB:63870:64]
XIAO -> ESP32: [SCAN:63870:120:1:-55:0400000000000046]
XIAO -> ESP32: [ANT BOOT node_start=ok config=waiting]
XIAO -> ESP32: [ANT frames=42 stale_events=0 event=0 broadcast_failures=0 roles=0B uart_resets=0 ch_status=33300 rssi=-55,-,-,-]
```

- TM: speed in 0.01 km/h, incline in tenths of a controller level, distance in metres, flags. The footpod reports zero speed after 2.5 s without TM; its distance and time stay cumulative across workout resets.
- CFG: hex role mask (1 HR, 2 SDM cadence, 4 bicycle power, 8 footpod, 10 scan), then HR, cadence, power and footpod IDs (0 = any; footpod 0 = derived from the chip). ESPHome repeats it every 5 s and after `ANT BOOT`; the XIAO applies only changes and acknowledges them. No channel opens before the first CFG.
- HR: device, bpm, sequence. CAD: device, total steps/min × 10, sequence. PWR: device, watts, crank RPM (255 = unknown), sequence. HRB: strap battery in percent. SCAN: device, type, transmission type, RSSI (dBm), raw page.
- Diagnostics every 5 s: `uart_resets` (the XIAO restarts its UART receiver after 6 s without a valid line), `ch_status` (per channel: 0 off, 1 assigned, 2 searching, 3 tracking) and recent `rssi` of the receive channels.

## Changes to original files

To keep upstream merges small, the original files only have:

- `00-core.yaml`: the speed/incline limits package (`05-limits.yaml`).
- `40-intervals.yaml`: the ANT+ running cadence in the RSC measurement (`#ifdef USE_XIAO_ANT`), and a quirk that sends one `[SETINC:000]` on every stop and after boot: no bytes reach our RX yet, so upstream's return to level 0 (which follows the board's echo or `[ZT]` position) would otherwise count as arrived without sending anything. Remove it once RX works.
- `95-nextion.yaml`: the Bluetooth settings page for the ANT+/BLE heart-rate source (`#ifdef USE_XIAO_ANT`).
- `70-ble-ftms.yaml`, `90-controls.yaml`: the configurable limits, 20 incline levels instead of 15, and the measured grades as defaults.
- The local `esp32_ble_server` component: a transport write method for DirCon and BLE server client counting that ignores outgoing (client) connections.
- The fork's treadmill features from before this work (the original button matrix with repeat on hold, pin map, translated comments). Heart-rate zones and the incline mapping now come from upstream.

ANT SDKs, keys (`firmware/xiao-ant/config/ant_private.h`), `secrets.yaml` and build output are not committed.
