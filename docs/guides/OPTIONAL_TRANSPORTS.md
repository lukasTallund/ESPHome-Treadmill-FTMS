# Optional DirCon and XIAO ANT transports

The normal `esphome/config.yaml` keeps the existing BLE and ESP32 ANT bridge behavior. New transports are **build-time opt-ins** through small configuration overlays. The user has tested the DirCon treadmill and cycling configurations on ESP32; the XIAO option remains untested on hardware.

| Configuration | DirCon | XIAO ANT | HR source |
| --- | --- | --- | --- |
| `config.yaml` | Off | Off | Existing BLE client |
| `config-dircon.yaml` | On, with BLE cadence | Off | Existing BLE client |
| `config-dircon-bike.yaml` | Two devices, treadmill + cycling | Off | Existing BLE client, shared |
| `config-dircon-xiao-ant.example.yaml` | On | On | ANT via XIAO UART |
| `config-dircon-bike-xiao-ant.example.yaml` | Two devices, cycling power over ANT | On | ANT via XIAO UART, shared |
| `config-bike.yaml` | Cycling only, separate bike board | On, bike XIAO | ANT via XIAO UART |

Use `config-dircon-bike.yaml` for the current treadmill + cycling setup. Use `config-dircon.yaml` for the treadmill alone. `config-bike.yaml` is a standalone bike controller on its own ESP32-S3 and XIAO; it has no treadmill packages and no BLE server, and is flashed separately. The optional packages remain independent building blocks for other combinations: the DirCon bike instance (`dircon-bike.yaml`) reads any cycling source with ID `cycling_source`, provided by either `ble-cycling.yaml` (Favero over BLE) or `ant-cycling.yaml` (ANT+ Bicycle Power via XIAO).

Keep the XIAO example disabled until the board and its firmware are ready. ANT device IDs live only in ESPHome and are sent to the XIAO at runtime. In `config-dircon-xiao-ant.example.yaml`, `ant_hr_device_id: any` pairs with the first strap found; the log then shows `Heart rate from ANT device <id>`, and setting that ID ignores other nearby straps. Leave `ant_cadence_device_id` at zero until a standard SDM channel has been observed and verified. `ant_footpod_device_id` is the transmitted footpod's ID (23063 matches the ESP32 ANT bridge, so a paired watch keeps it; `auto` derives one from the chip). This example includes the base and DirCon packages directly, replacing the BLE strap receiver with XIAO UART input.

```sh
esphome compile esphome/config-dircon.yaml
esphome compile esphome/config-dircon-bike.yaml
esphome compile esphome/config-dircon-xiao-ant.example.yaml
esphome compile esphome/config-dircon-bike-xiao-ant.example.yaml
esphome compile esphome/config-bike.yaml
bash tools/test-transports.sh
```

## DirCon

DirCon is a native ESPHome component. It advertises `_wahoo-fitness-tnp._tcp` via mDNS and listens on TCP port 36866. ESP32 and the Zwift device need a local network that allows mDNS discovery and TCP connections. IP packets use full 128-bit UUIDs. The network profile includes Device Information, Wahoo `EE01`, Wahoo Run `EE0E`, FTMS, RSC and Wahoo `EE06`, followed by an additional HR service. The mDNS capability list uses NordicFTMS's compact format: `0x1826,0x1814,A026EE0E-0A7D-4AB3-97FA-F1500F9FEB8B`, with `0x180D` added for HR. The remaining services are returned during TCP discovery. Keeping the TXT entry under 255 bytes avoids an invalid DNS-SD advertisement. A stable nine-digit serial derived from the ESP32 MAC is used in both mDNS and Device Information.

The network-only compatibility profile in `components/dircon/kickr_run.h` follows [NordicFTMS's KICKR RUN implementation](https://github.com/mikepugh/NordicFTMS/blob/main/app/src/main/java/com/nordicftms/app/DirconServer.java). Wahoo `E03E` uses write/notify, command responses are notifications (`FE opcode 02`), and subscribed clients receive the 20-byte `E03D` readiness status followed by its four-byte secondary status. Auxiliary Wahoo setup writes are acknowledged without moving the treadmill. Device Information hardware/firmware revisions `4` / `1.6.17` are compatibility values for the emulated network device. FTMS measurement features retain this project's incline, HR and elapsed-time capabilities; only target inclination is advertised as a control capability. The BLE service catalog is unchanged. The user has confirmed controllable pairing and physical incline changes in Android Zwift; physical grade calibration remains to be checked.

The DirCon service instance is named `KICKR RUN`, independently of the ESPHome hostname `treadmill.local`. The component sets the name on this mDNS service only and retries until the mDNS service is ready. Look for `Advertising DirCon as 'KICKR RUN'` in the log. Naming compatibility is described in [QZ's Android incline instructions](https://github.com/cagnulein/qdomyos-zwift/wiki/Can-Zwift-control-speed-and-or-inclination-of-my-treadmill%3F) and [NordicFTMS's DirCon instructions](https://github.com/mikepugh/NordicFTMS#zwift-and-dircon). Pairing with this firmware has been confirmed by the user in Android Zwift.

The component uses the existing BLE characteristic values and calls the existing write automations. The FTMS treadmill script supplies telemetry even when no BLE server client is connected. RSC speed and distance are assembled from the same sensors used by the existing UART telemetry.

A Heart Rate service (`180D` / `2A37`) also supplies the current pulse over DirCon for applications that pair a separate HR source. Select the network device for heart rate as well as running speed when Zwift offers it.

Network FTMS target inclination (`0x03`, tenths of a percent), FTMS simulation grade (`0x11`, hundredths of a percent), Wahoo slope (`0x11`) and Wahoo normalized grade (`0x46`) are translated to the existing Wahoo Run grade handler. Consequently, `Zwift Auto Incline`, intensity scaling, the real-grade calibration and incline limits apply to network route grades too. The existing supported incline-range value is retained; it describes the configured controller range rather than the calibrated physical slope.

BLE server clients have priority: network motor-control writes are rejected while a BLE client is connected. Among network clients, the first successful motor-control writer owns control until its TCP connection closes. Up to four clients can connect for speed, HR, control and another reader. RSC sensor-information requests do not acquire motor control. Disconnect BLE speed/controllable pairings before testing network control. Losing the network connection releases control; it does not start, stop or change treadmill speed automatically. Local controls and existing safety logic remain available.

Before enabling physical incline, disable `Zwift Auto Incline`, pair the network device in Android Zwift, and check `Zwift Requested Incline` and `Zwift Mapped Treadmill Incline`. Then test the physical mapping at low intensity. Verify reconnection, pause, stop and data subscriptions. The user has completed a running session with this component and confirmed incline control. Reconnection and physical grade calibration remain part of the longer test.

The wire behavior was researched using [QZ's DirCon implementation](https://github.com/cagnulein/qdomyos-zwift/tree/master/src/devices/dircon). This component is implemented separately for ESPHome; it does not embed Qt or require the QZ application.

After changing the network service profile, fully close and reopen Zwift and pair the network device again. DirCon logs connections at INFO level; request types, response status and characteristic read replies are available at DEBUG level. Temporarily set `logger.level: DEBUG` when diagnosing the handshake. A successful control test should progress to subscriptions or writes on Wahoo `A026E03E` / `A026E03D` or FTMS Control Point (`2AD9`), rather than only subscribing to measurements. Use `--no-states` when capturing ESPHome logs to keep the handshake visible.

## BLE cadence proof of concept

`config-dircon.yaml` adds an RSC Measurement (`1814` / `2A53`) subscription on the existing `fit_smart` BLE connection. It keeps treadmill speed and distance as the sources for Zwift and only forwards the strap's cadence. The public `Running Cadence` sensor and both BLE/DirCon RSC measurements receive the decoded value. Malformed packets are rejected; disconnect or five seconds without valid measurements makes cadence unknown, encoded as zero on the output RSC service.

When capturing logs with `--no-states`, look for `[ble_cadence] Running cadence: ... steps/min` while moving with the strap on. This confirms reception independently of Zwift's pairing and display.

Use this configuration while waiting for XIAO, rather than combining it with the XIAO package. Both alternatives provide the same `running_cadence` sensor ID. Test walking, running and changing step rate against the watch, then removing the strap or disconnecting it to check that cadence expires. [Users report HRM-Pro/Pro Plus cadence pairing in Zwift](https://forums.zwift.com/t/garmin-hrm-pro-as-cadence-sensor/597516/7); the user has confirmed cadence reception with their HRM Pro Plus and plausible cadence in Zwift during a running session. BLE RSC support does not prove availability of the standard ANT SDM cadence channel.

```sh
esphome run esphome/config-dircon.yaml --device 192.168.10.82 --no-states
```

Close Zwift completely before flashing, then choose the network `KICKR RUN` for run speed, cadence and HR. Keep `Zwift Auto Incline` off while checking controllable pairing. The BLE `KICKR RUN` also remains discoverable, so disconnect its server pairing when testing network control.

## Parallel cycling bridge over BLE

`config-dircon-bike.yaml` includes the working treadmill + BLE running-cadence configuration and adds a separate BLE connection to the Favero MX-1. Set `favero_ble_mac` in that configuration once; automatic BLE connection/reconnection is enabled. The two network devices coexist. The cycling instance uses `KICKR BIKE`, matching Wahoo’s DirCon-capable KICKR BIKE v2. Discovery and switching were verified with the previous name `Wahoo KICKR 0000`; pairing under `KICKR BIKE` still needs verification in Zwift. The user has confirmed discovery with the ESP32 firmware and switching between cycling and running in Android Zwift. A longer cycling session is still needed to check sustained measurements and reconnection:

| Device | TCP port | Data |
| --- | --- | --- |
| `KICKR RUN` | 36866 | Treadmill speed, running cadence, shared HR, existing incline control |
| `KICKR BIKE` | 36867 | Favero power, cycling cadence in RPM, shared HR |

The ESP-IDF mDNS responder registers two instances of the same `_wahoo-fitness-tnp._tcp` service with distinct names, serials and MAC identities on the same ESP32 IP address. The treadmill name setter selects its own instance explicitly, so it cannot rename the cycling advertisement during reconnection. Each DirCon instance owns its TCP clients, subscriptions and measurements.

The cycling profile exposes read-only FTMS Indoor Bike Data (`1826` / `2AD2`), Cycling Power (`1818` / `2A63`), Cycling Speed and Cadence (`1816` / `2A5B`) with crank data only, and Heart Rate (`180D` / `2A37`). FTMS reports cadence, power and HR with speed fixed at zero; its feature bits advertise no target-setting capabilities. By default it exposes no FTMS or Wahoo control points and accepts no motor-control writes; the combined treadmill builds keep it that way. It provides no virtual wheel speed or pedal calibration commands. Use the Favero app for pedal calibration.

With `controllable: true` (used by `config-bike.yaml` through `packages/bike/zwift-control.yaml`), the cycling profile also advertises target resistance, target power and indoor bike simulation in FTMS features and adds the FTMS Control Point (`2AD9`), Machine Status (`2ADA`) and supported resistance (`2AD6`, 0–100) and power (`2AD8`, 0–2000 W) ranges. This is what Zwift's "Controllable"/resistance pairing slot looks for. Request Control is required before other commands; the first network client to obtain it owns control until it disconnects, which releases control and fires `on_control_stop`. Supported opcodes: Request Control, Reset, Start/Resume, Stop/Pause, Set Target Resistance Level (UINT8 or SINT16, 0.1 resolution), Set Target Power and Set Indoor Bike Simulation Parameters; others answer "not supported" and out-of-range values "invalid parameter". Responses are notified on `2AD9` and status changes on `2ADA`. The component only validates and forwards targets through the `on_target_power`, `on_target_resistance`, `on_simulation` and `on_control_stop` automations; the bike publishes them as `Zwift Target ...` sensors and hands them to its resistance controller (`bike_controller`), which has no motor yet. Pairing with Zwift is untested. Zwift may prefer Wahoo's proprietary trainer characteristic for a device named KICKR BIKE; if the Controllable slot does not accept the device, that is the next thing to check in the DirCon debug log.

Power is forwarded as reported by the pedal, with no extra doubling for a single-sided meter. Cycling cadence is calculated from the crank revolution and 1/1024-second event counters in Cycling Power Measurement. Optional preceding BLE fields are parsed according to the [Bluetooth GATT Specification Supplement](https://btprodspecificationrefs.blob.core.windows.net/gatt-specification-supplement/GATT_Specification_Supplement.pdf). It remains separate from the strap's running cadence. Pedal counter resets after sleeping/reconnecting cannot move output counters backwards or produce a spurious high-cadence reading. Two valid crank samples are needed for the initial RPM reading.

Power/cadence sensor values expire after five seconds without valid measurements or immediately on BLE disconnect. The network power value becomes zero and crank counters freeze. Unchanged crank counters cause the local cadence sensor to show zero after 2.5 seconds. These counters also let Zwift detect that pedaling stopped. `--no-states` logs include `[ble_cycling] Power ... W, cycling cadence ... RPM` at most once per five seconds while measurements arrive.

The cycling mDNS advertisement uses full service UUIDs, matching QZ's normal DirCon advertisement format. It also uses a separate delegated hostname (`dircon-bike-<id>.local`) resolving to the ESP32's IPv4 address, so both instances have distinct SRV targets as well as ports and identities. The delegated host is removed on network disconnect/shutdown and recreated on reconnection. The cycling instance also sends a supplementary advertisement every five seconds with one PTR answer and SRV/TXT/A additional records, following RFC 6763 section 12.1. Captures showed that both bundled native PTR responses and separate native announcements were ignored by Android Zwift, while the desktop could make the exact same instance visible. The supplementary encoder matches the desktop’s section layout. It reuses the existing responder’s UDP 5353 PCB from the lwIP TCP/IP thread, without opening another socket or changing the native services; native mDNS still handles queries, host registration and conflicts. This adapter has been built against ESPHome 2026.8.2 / ESP-IDF 5.5.5. On 2026-10-04, the user confirmed discovery worked after flashing this packet layout; the device log shows a client connecting to the cycling endpoint and subscribing to FTMS, Cycling Power, CSC and HR. DirCon connection/request logs identify the TCP port (36866 for running, 36867 for cycling). Cycling receiver DEBUG logs also include a raw Cycling Power packet at the same five-second interval to diagnose missing or unchanged crank counters. If Zwift only discovers `KICKR RUN`, check whether `KICKR BIKE` resolves over mDNS and whether Zwift opens TCP 36867; successful advertisement alone does not establish Zwift compatibility.

For a discovery name test without flashing, run `python tools/probe-dircon-name.py --device 192.168.10.82` in an environment containing ESPHome's `zeroconf` dependency. The tool verifies that the existing endpoint exposes cycling power and cadence, then advertises the same endpoint, hostname and TXT identity as `Wahoo KICKR Test` for 120 seconds. It sends only a service-discovery request and removes its temporary advertisement on expiry or Ctrl-C. Use `--republish` to announce the exact existing name instead, or `--name` and `--duration` to adjust the probe; this does not change the ESP32 firmware or establish that Zwift accepts the profile.

```sh
esphome run esphome/config-dircon-bike.yaml --device 192.168.10.82 --no-states
```

Close Zwift before flashing. Wake the pedal by turning the cranks, then select `KICKR BIKE` for Power Source, Cadence and Heart Rate in Zwift cycling. Pair once; subsequent automatic reconnection must be verified on the actual Android device. The temporary `Wahoo KICKR 0000` advertisement was discovered under both Power Source and Cadence in Android Zwift. With the supplementary ESP32 advertisement, discovery was subsequently confirmed by the user. The same log contains connections to both network endpoints and BLE pedal readings of 42–60 W and about 48 RPM, returning to zero after pedaling stopped. The user also confirmed switching between cycling and running works. Longer-session measurements, shared HR and automatic reconnection after pedal sleep remain to be tested.

Check both network names, watts and RPM against a direct pedal reader, shared HR against the watch, stopping pedaling, letting the pedal sleep and waking it again. Finally select running in Zwift and verify the original speed, cadence and controllable treadmill profile. Keep automatic incline off during the pairing check. The ANT+ alternative is described under XIAO ANT below.

## XIAO ANT

XIAO uses S212 7.0.1 with nRF5 SDK 17.1.0. Its firmware runs independently of ESPHome:

- ANT channel 0: standard SDM/footpod transmission to the watch.
- ANT channel 1: HR reception from the configured strap (device type 120).
- ANT channel 2: optional standard SDM cadence reception (device type 124).
- ANT channel 3: optional ANT+ Bicycle Power reception (device type 11), e.g. the Favero MX-1, which broadcasts ANT+ and BLE in parallel.
- ANT channel 4: optional background scan (any device type), switched with the "ANT Scan" switch in Home Assistant; it reports every ANT+ device in range with its ID, type and RSSI ("ANT Scan Last Device" and the log). Use it to find unknown device IDs and leave it off while training.

Both boards run the same firmware image. ESPHome's `xiao_ant` component decides the roles and sends them over UART: the treadmill enables the footpod and HR, the bike HR and bicycle power without a footpod. In ESPHome, a device ID of 0 (or omitted) disables a role and `any` pairs with any device of the type. The pedal's ANT device ID is still unknown, so the bike configurations use `any` and log the real ID once the pedals are found.

Bicycle Power reception decodes the standard power-only page `0x10` only. A new event reports the average power since the previous event seen (accumulated power / event count), so missed pages do not skew the value. Cadence is the page's instantaneous cadence (`255` = unavailable). Repeated pages without a new event for three seconds report zero power and cadence once per second. ESPHome turns these samples into standard Cycling Power Measurements for DirCon by integrating crank revolutions from cadence with interpolated 1/1024 s event times. Torque pages, pedal smoothness and calibration are not implemented. None of this has been verified with the pedals.

Cadence channel 2 implements the **standard SDM profile**. The leading candidate for the strap's ANT cadence is instead the **HR-RD (Heart Rate–Running Dynamics) profile**, which is distinct from SDM and the standalone RD profile. HR-RD and RD are standardized ANT+ profiles, not necessarily a proprietary Garmin format. The supplied 2017 article describes HR-RD for HRM-RUN/HRM-TRI; it does not by itself establish the exact HRM Pro Plus packet layout. Garmin confirms ANT+ is required for the strap's Running Dynamics. HR-RD reception is not implemented yet: verify its channel configuration, any request needed to enable transmission, and cadence data pages before adding a decoder. Leave SDM cadence reception disabled until packets confirm that this separate profile is available.

| ESP32 | XIAO nRF52840 |
| --- | --- |
| GPIO14 TX | D7 RX / P1.12 |
| GPIO21 RX | D6 TX / P1.11 |
| GND | GND |

The bike board needs both directions too (the configuration travels ESP32 → XIAO); `xiao_rx_pin` and `xiao_tx_pin` in `config-bike.yaml` are placeholders until the display board's free GPIOs are confirmed.

Use 3.3 V logic and a suitable power supply for each board. Do not connect 5 V to signal pins. The existing UART remains 115200 baud, 8N1.

The XIAO package disables automatic BLE strap connection and continuous scanning, publishes ANT HR into a template `heart_rate_sensor`, and keeps the existing downstream pulse programs and telemetry. Missing HR and cadence become `NaN` after five seconds; duplicate sequence numbers do not renew freshness. Unknown cadence is encoded as zero in the RSC measurement. HR connection state, pulse zones and the display are updated from the ANT stream.

The existing UART consumer still owns RX. One conditional hook forwards complete lines to the XIAO component, avoiding competing readers. Existing ESP32 ANT diagnostics remain available. Changing the XIAO option does not remove the original BLE configuration from upstream files.

## UART contract

Frames are ASCII, bracket-delimited and terminated by LF:

```text
ESP32 -> XIAO: [TM:00850:0000:00152:03]
ESP32 -> XIAO: [CFG:0B:0:0:0:23063]
XIAO -> ESP32: [ANT CFG roles=0B hr=0 cadence=0 power=0 footpod=23063]
XIAO -> ESP32: [HR:12345:150:42]
XIAO -> ESP32: [CAD:12345:1700:42]
XIAO -> ESP32: [PWR:54321:250:90:42]
XIAO -> ESP32: [HRB:63870:64]
XIAO -> ESP32: [SCAN:63870:120:1:-55:0400000000000046]
XIAO -> ESP32: [ANT BOOT node_start=ok ...]
XIAO -> ESP32: [ANT frames=42 stale_events=0 event=0 broadcast_failures=0]
```

TM speed is in **0.01 km/h**, incline in tenths of a controller level and distance in metres. TM flags retain their existing meaning. HR fields are device ID, bpm and a wrapping 16-bit sequence. CAD fields are device ID, **total steps/minute × 10** and sequence. Thus 1700 means 170 steps/minute, converted to 85 strides/minute for the standard ANT SDM profile. PWR fields are device ID, watts (0–4000), crank cadence in RPM (255 = unavailable) and sequence. Missing power expires after five seconds or on `ANT BOOT`. HRB is the strap's battery in percent (ANT+ HRM page 7), sent on change and at most once a minute otherwise; the treadmill shows it as "Battery Level" and on the Nextion Bluetooth page. SCAN reports a device heard by the background scan: device number, device type, transmission type, RSSI in dBm (0 if unknown) and the raw 8-byte page in hex, at most once per device every 2 s. The diagnostic line also carries `uart_resets` (the XIAO restarts its UART receiver after 6 s without a valid line), `ch_status` (one digit per ANT channel: 0 off, 1 assigned, 2 searching, 3 tracking; shown as "ANT Channel Status") and `rssi` (recent dBm of the HR, cadence, power and scan channels, `-` if none in the last 10 s). CFG fields are a hex role mask (1 HR, 2 SDM cadence, 4 bicycle power, 8 footpod transmission, 10 background scan), then the HR, cadence, power and footpod device IDs. A receive ID of 0 is an ANT wildcard: the XIAO then reports the paired device's real ID in HR/CAD/PWR lines. A footpod ID of 0 is derived from the chip. The XIAO applies only changes and acknowledges them with `ANT CFG`; until the first CFG, no ANT channel is open.

The footpod transmits at the profile's cadence independently of 700 ms UART arrivals. After 2.5 seconds without valid TM telemetry, transmitted speed becomes zero. ANT distance and time counters remain cumulative across ESPHome workout resets. Incline is received for compatibility but is not transmitted as a footpod field. The bridge does not send motor commands to ESP32.

## Upstream maintenance

Most changes live in new optional packages and components. The existing files have only:

- A conditional complete-line hook in `75-treadlink-uart.yaml`.
- Conditional cadence encoding in the RSC interval in `40-intervals.yaml`.
- A small transport write method in the already local `esp32_ble_server` component.
- BLE server connection counting excludes outgoing strap connections, so these cannot block DirCon control.

Existing comments are retained. The pre-existing UART receive-buffer change is retained too. ANT SDKs, private keys and local build output are not committed.
