# Standalone smart spin bike plan

Build a dedicated ESP32-S3 bike controller by reusing the treadmill project's Favero and DirCon components and adding motor control, local ERG regulation and wireless buttons. The bike should support manual resistance without Zwift and automatic resistance during Zwift rides and workouts. This document is a proposed design; features are not implemented unless explicitly identified as tested.

The proposed controls are two CYCPLUS BC2 units providing four ride buttons. A keyboard connects directly to the Android device for menus. Ordering both BC2 units together is reasonable when shipping is expensive: no specific two-unit protocol restriction has been identified. Independent connections and reliable operation still require hardware testing.

## Existing components and verified behavior

The user has verified discovery of `KICKR BIKE` in Android Zwift, Favero power and cycling cadence, and readings returning to zero when pedaling stops. A longer cycling session and reconnection after pedal sleep remain to be tested. The existing cycling profile publishes measurements but does not accept resistance or ERG commands.

XIAO firmware includes ANT heart-rate and ANT+ Bicycle Power reception, neither verified on hardware. The bike needs heart rate from the strap and power and cadence from the pedals; HR-RD and running cadence are unnecessary for this project. The MX-1 broadcasts ANT+ and BLE in parallel, so the bike receives the pedals over ANT+ through its own XIAO, keeping BLE capacity for the BC2 units. Each board (treadmill, bike) has its own XIAO running the same firmware image; ESPHome sends the roles and device IDs over UART at runtime. The pedals' ANT device ID is still unknown; the bike configuration pairs with any power meter (`any`) and logs the real ID.

## Builds

| Entry point | Board | Contents | Status |
| --- | --- | --- | --- |
| `config.yaml` and the treadmill overlays | Treadmill | Unchanged treadmill builds | Verified as before |
| `config-dircon-bike.yaml` | Treadmill | Treadmill + `KICKR BIKE` from Favero over BLE, no motor | Verified in Zwift |
| `config-dircon-bike-xiao-ant.example.yaml` | Treadmill | As above with HR and pedals over ANT+ via the treadmill XIAO | Compiles; untested |
| `config-bike.yaml` | Bike | HR and pedals over ANT+ via the bike XIAO, DirCon `KICKR BIKE` accepting Zwift control, resistance controller publishing a target position; no BLE server | Compiles; untested; motor not added yet |

The motor and controller will be added only to `config-bike.yaml` as optional packages.

## Architecture

```mermaid
flowchart LR
    HR[Garmin HRM Pro Plus] -->|ANT heart rate| NRF[XIAO nRF52840]
    NRF -->|3.3 V UART| ESP[ESP32-S3 bike controller]
    PED[Favero MX-1] -->|ANT+ power and cadence| NRF
    LEFT[BC2 for shifting] -->|BLE| ESP
    RIGHT[BC2 for route selection] -->|BLE| ESP
    ESP <-->|Wi-Fi DirCon measurements and trainer commands| Z[Android Zwift]
    ESP -.->|Separate controller protocol requiring validation| Z
    KEY[Keyboard] -->|Bluetooth or USB| Z
    ESP -->|STEP DIR ENABLE and UART| DRIVER[TMC2209]
    DRIVER --> MOTOR[NEMA17 with T8 lead screw]
    MOTOR --> CABLE[Guided carriage pulling the resistance cable]
    LIMIT[Home and end limit switches] --> ESP
    ESP --> LCD[Integrated display]
```

The ESP32 owns the operating mode, targets and motor position. Zwift and buttons submit commands to the same local controller rather than writing directly to the motor. Measurements carry timestamps so stale power or cadence cannot drive regulation.

DirCon provides Power Source, Cadence, Heart Rate and the planned Controllable functionality. Add FTMS Control Point, supported targets and status reporting for commands actually implemented. Logs must establish which simulation and ERG commands Android Zwift uses. Resistance is a control command and potentially a measurement field, not an additional pairing category to assume will appear in Zwift.

Route selection requires a separate integration for Zwift controller commands. FTMS control does not automatically provide button navigation. [BikeControl demonstrates a possible Zwift bridge](https://github.com/OpenBikeControl/bikecontrol/blob/main/INSTRUCTIONS_ZWIFT.md), but implementation on our ESP32 and Android client remains unverified. Test this before completing the mechanical build.

## Operating modes and button mapping

| Mode | Resistance source | Shifting button behavior |
| --- | --- | --- |
| Manual | Local resistance setting within the calibrated range | Increase or decrease resistance; works without networking |
| Simulation | Zwift simulation parameters, local gear and calibration | Change the local gear and resulting load |
| ERG | Local regulator follows Zwift's power target using Favero feedback | Initial proposal: shifting leaves ERG and enters manual mode |

The ERG button behavior is a proposed initial choice. Local power-target adjustment can be added later. Do not both send a shift to Zwift and change the local gear for the same press, which could apply the change twice.

The left BC2 controls resistance/gear down and up. The right BC2 controls left and right route selection. Double presses and long presses are unnecessary initially. Test Android keyboard shortcuts separately; retain touch input for commands without working keyboard support.

## Using two BC2 controllers

The [existing BC2 bridge code](https://raw.githubusercontent.com/dxD7/CYCPLUS-BC2-Virtual-Shifter/main/bc2_virtual_shifter.py) connects to one device and subscribes to `6e400003-b5a3-f393-e0a9-e50e24dcca9e`. It interprets bytes 6 and 7 as button states. It selects the first matching name and stores debounce and button state globally. A two-device implementation needs separate device selection and per-device state. No explicit unlock exchange appears in that code.

Inference: identical service UUIDs do not prevent two units from working; each BLE connection supplies its own device context. Use configured addresses or resolved bonded identities rather than the shared advertised name. Verify address persistence, firmware behavior, sleep/wake and reconnection on the purchased units. The decoder is reverse engineered and must be checked against raw packets.

There is no known protocol-level reason to require buying the units separately. The remaining risks are implementation and hardware validation, particularly event decoding and BLE capacity. Ordering two together avoids duplicate shipping while accepting that this is a custom integration.

With the pedals on ANT+, the proposed system needs two simultaneous BLE clients: the two BC2 units (three if falling back to Favero over BLE). A BLE connection to Zwift for controller output would add a server connection; a temporary BLE heart-rate receiver adds another client. Configure the installed ESPHome/ESP-IDF stack's connection limits explicitly and validate client/server coexistence. [ESPHome documents a default total of three connections, shared between client and server roles](https://next.esphome.io/components/esp32_ble/). Display RAM does not remove Bluetooth stack limits or Wi-Fi radio contention. Stress-test networking, display updates, motor operation and reconnection together.

Zwift route selection is a separate integration risk whether using one BC2 or two. Local resistance buttons can be implemented independently of that output path.

## Mechanics and regulation

Mount the T8 nut in a carriage with a linear guide that prevents rotation. The carriage pulls the cable; mount the motor and guide in a rigid frame. The screw alone should not support lateral carriage loads.

Before designing mounts, measure cable travel in millimeters, pulling force throughout the travel, return behavior when released and screw travel per revolution. T8 alone does not specify pitch or lead. The motor's quoted holding torque does not establish available cable force during movement.

A home switch establishes a known position. Calibration defines minimum and maximum positions with clearance from physical stops. During development, homing requires an explicit command; startup must not unexpectedly pull the cable. Reestablish position after a restart before enabling automatic control. StallGuard can be investigated later but does not replace the initial home switch.

Start ERG with filtered power, limited movement speed and small corrections. A proposed initial regulation interval is 250–500 ms, adjusted to actual pedal updates. Calibrate resistance against power at several cadences, use that map as an initial estimate and let feedback correct the remaining error. [SmartSpin2k provides a reference for ERG and automatic resistance](https://github.com/doudar/SmartSpin2k); follow its license if reusing code.

The controller core is implemented in `components/bike_controller/controller.h` with host tests: Manual, Simulation and ERG modes, a PI regulator on filtered power with rate and travel limits, local gears in Simulation, and a target position output that stays disabled until the actuator is homed. Its defaults are simulated starting points: with 1 Hz power samples they settle a 200 W step in 4–10 s for a brake giving 3–12 W per percent of travel and oscillate around 20 W/%, so retune the gains once the brake's W/% curve is measured. Until a motor package exists, the bike build exposes the target position, mode and gear, Resistance Up/Down buttons and a "Bench Test: Assume Homed" switch (always off after boot).

When power is stale, cadence is low or travel reaches a limit, stop increasing load and prevent integral windup. Resume gradually after a pedaling pause. On loss of Zwift connectivity, leave automatic control and offer local manual resistance; determine and test timeouts during commissioning. Validate any automatic load reduction against the actual brake mechanism.

If the resistance pedal or cable also operates an emergency brake, preserve the manual braking function. Provide an accessible mechanical release so the cable can be freed after a fault or power loss.

## Electronics and display

Start bench tests with 12 V motor power and a separate DC/DC converter supplying regulated 5 V to the ESP32 board. Consider higher motor voltage only if movement speed requires it. Set driver current according to the motor rating and verify temperatures against the module's cooling capability.

Connect TMC2209 STEP, DIR and ENABLE, plus UART for configuration and diagnostics. VCC_IO must match ESP32's 3.3 V logic. Use common ground and a capacitor near the motor supply following the module instructions. Check the actual module pinout and any onboard UART resistor before finalizing the wiring. [The TMC2209 datasheet describes logic supply and UART connections](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2209_datasheet_rev1.08.pdf).

The expansion carrier is optional. Verify socket supply, orientation, MS jumpers and UART routing. An A4988/DRV8825 description does not establish electrical compatibility with the purchased TMC2209 module.

Display large power and resistance/gear values, with smaller cadence and heart rate readings. Show MANUAL, SIM or ERG and connection status. ERG displays target and measured power. Resistance percentage represents calibrated actuator position, not measured braking force.

Confirm the display board's exact model, schematic and GPIO assignments before wiring. The display, SD slot and onboard functions may already occupy pins. This plan intentionally leaves pin assignments open.

## Repository structure

Keep the bike controller in this repository during development, with the standalone entry point `esphome/config-bike.yaml`. Do not include the full treadmill configuration and its Nextion, treadmill motor, distance sensor or running intervals.

DirCon's cycling profile runs without the BLE server, and the cycling measurement logic is shared (`cycling_data`) by the BLE (`ble_cycling`) and ANT (`ant_cycling`) sources. Add separate components for BC2, motor control and regulation. Keep the display package replaceable without changing the regulator. The bike configuration disables the footpod and uses a standalone UART package (`packages/bike/xiao.yaml`) while preserving the treadmill variant.

Enable new features through optional packages: telemetry, buttons, motor, then automatic control. Organize commits along those boundaries. Keep documentation and new or modified code comments in English. Modify existing comments only where functionality changes. Reconsider a separate repository if the bike project becomes an independent product.

## Shopping list

The ordered-item status comes from product information supplied by the user. This is a planning list, not a verified compatibility list or wiring diagram.

| Item | Quantity | Status and selection |
| --- | --- | --- |
| Favero MX-1 and Garmin HRM Pro Plus | Existing | Reuse; pedals and heart rate via ANT+ (BLE pedal fallback remains) |
| ESP32-S3 with 1.47 inch display, 16 MB flash and 8 MB PSRAM | 1 | Ordered; confirm board model, display driver and schematic |
| NEMA17 with integrated 300 mm T8 lead screw | 1 | Ordered; quoted approximately 1.7 A and 0.4 Nm holding torque; measure travel per revolution |
| KINGPRINT TMC2209 module | 1 | Ordered; check actual revision and pinout |
| Adjustable 3–24 V adapter, advertised maximum 5 A | 1 | Ordered; verify polarity and capacity at the selected voltage |
| A4988/DRV8825 expansion carrier | 1 of 3 ordered | Optional; use only after checking electrical compatibility |
| XIAO nRF52840 for the bike | 1 | Additional board if the ordered one stays with the treadmill; validate ANT firmware first |
| nRF52840 SWD programmer compatible with the toolchain | 1 shared | Check existing equipment; the current XIAO build requires SWD |
| CYCPLUS BC2 | 2 | Ordered; independent operation remains untested |
| DC/DC converter providing regulated 5 V | 1 | Proposed minimum 2 A with margin; input range must cover the selected motor supply |
| Home and opposite end limit switches | 2 | Mechanically activated switches; consider NC wiring to detect broken wiring |
| Linear guide, carriage and T8 nut | 1 set | Size after measuring travel; check whether a suitable nut accompanies the motor |
| Motor mount and rigid frame | 1 set | Make or buy after measuring the bike |
| Cable attachment, adjustment and manual release | 1 set | Adapt to the existing cable and brake function |
| Capacitor, fuse, switch, wiring and connectors | 1 set | Size for the supply and driver module; separate motor current paths from signal wiring |
| Heatsink and optional fan | After temperature testing | Check what comes with the TMC2209 |
| Enclosure and strain relief | 1 set | Protect electronics and mechanics during use |
| Keyboard for Android | Optional | Connect directly to the Zwift device; reuse an existing keyboard |

Avoid buying fixed mounts or a specific linear rail until travel and force have been measured. BC2 is officially sold for CYCPLUS trainers; this project relies on custom integration rather than a manufacturer promise of Zwift compatibility. [BC2 product information](https://www.cycplus.com/products/bc2-shifter).

## Implementation stages and acceptance tests

| Stage | Deliverable | Test before proceeding |
| --- | --- | --- |
| 1 | Confirmed mechanics and electronics | Measure travel and force; establish screw lead, driver pinout and display GPIO assignments |
| 2 | Standalone cycling telemetry and display | Power and RPM in Zwift, stop to zero, pedal sleep and reconnection; works without the treadmill |
| 3 | One BC2, then both on the bench | Identify each unit correctly; no duplicate or missed presses; reconnect automatically while receiving pedal data |
| 4 | Zwift route selection and trainer commands without an attached motor | Android route selection works; logs show simulation and ERG targets with correct control ownership |
| 5 | Motor on the bench | Direction, limited current, homing and limits; restart causes no unexpected motion |
| 6 | Cable mechanism and local manual resistance | Full working range, temperature, structural rigidity and manual release; works without Wi-Fi |
| 7 | Simulation and ERG on the bike | Hills, several power targets, cadence changes, pedaling pauses and gradual restart |
| 8 | ANT heart rate through XIAO | Compare heart rate with the watch; mark stale data and recover after reconnection |
| 9 | Full ride | Wi-Fi, two BLE clients, ANT, display and motor together for a complete session; test restart and lost connections |

ANT can be introduced earlier when the board and firmware are ready. Telemetry and motor development do not require heart rate. If temporarily using BLE heart rate alongside both BC2 units, account for the additional connection before enabling that combination.

Host tests should cover stale measurements, zero cadence, position saturation and mode transitions. Motor behavior, radio stability and actual Zwift compatibility require hardware tests. Keep automatic motor control disabled by default until the mechanism is calibrated.

The next concrete tasks are identifying the display board schematic, measuring the cable mechanism and decoding BC2 events. Test each purchased BC2 separately, then together; buying both does not require implementing both simultaneously. These results determine the initial wiring diagram and remaining mechanical purchases.
