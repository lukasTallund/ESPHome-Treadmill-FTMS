# Standalone smart spin bike plan

Build a dedicated ESP32-S3 bike controller by reusing the treadmill project's Favero and DirCon components and adding motor control, local ERG regulation and wireless buttons. The bike should support manual resistance without Zwift and automatic resistance during Zwift rides and workouts. This document is a proposed design; features are not implemented unless explicitly identified as tested.

The proposed controls are two CYCPLUS BC2 units providing four ride buttons. A keyboard connects directly to the Android device for menus. Ordering both BC2 units together is reasonable when shipping is expensive: no specific two-unit protocol restriction has been identified. Independent connections and reliable operation still require hardware testing.

## Existing components and verified behavior

The user has verified discovery of `KICKR BIKE` in Android Zwift, Favero power and cycling cadence, and readings returning to zero when pedaling stops. A longer cycling session and reconnection after pedal sleep remain to be tested. The existing cycling profile publishes measurements but does not accept resistance or ERG commands.

XIAO firmware includes ANT heart-rate and ANT+ Bicycle Power reception, neither verified on hardware. The bike needs heart rate from the strap and power and cadence from the pedals; HR-RD and running cadence are unnecessary for this project. The MX-1 broadcasts ANT+ and BLE in parallel, so the bike receives the pedals over ANT+ through its own XIAO, keeping BLE capacity for the BC2 units. Each board (treadmill, bike) has its own XIAO running the same firmware image; ESPHome sends the roles and device IDs over UART at runtime. The pedals' ANT device ID is still unknown; the bike configuration pairs with any power meter (`any`) and logs the real ID.

## Builds

| Entry point | Board | Contents | Status |
| --- | --- | --- | --- |
| `config-treadmill.yaml` | Treadmill | Treadmill with DirCon and its XIAO (ANT+ heart rate, footpod) | In use |
| `config-bike.yaml` | Bike | ANT+ heart rate and pedals via the bike XIAO, DirCon `KICKR BIKE` accepting Zwift control, resistance controller with the servo (stepper as a one-line alternative), two BC2 shifters and a Zwift Ride controller; no BLE server | Servo, pedals and heart rate over the XIAO, Zwift power and Controllable pairing and local shifting verified; turns and Zwift's virtual shifting untested |

The combined treadmill + bike builds were removed once the bike got its own board.

Power: the bike stays powered like a smart trainer and sleeps when unused (`packages/bike/standby.yaml`). After "Standby After" minutes (default 10) without pedal power or cadence, a Zwift connection, resistance changes or calibration, the display backlight goes off and the servo gets no pulses; the first pedal stroke wakes it, because the pedals start broadcasting ANT+ and the XIAO hears them. "Wake Bike" wakes it from Home Assistant; "Bike State" shows Active/Standby. Idle draw is about 1 W; a smart plug can switch it off completely.

Hardware tests for each part are listed in [the bike hardware test checklist](BIKE_HARDWARE_TESTS.md).

Servo (`packages/bike/servo.yaml`, the primary actuator; the cable now runs on a wheel of about 7 cm circumference on the servo): a servo knows its absolute position, so it needs no homing; the controller's 0–100 % maps linearly to a pulse width between "Servo Pulse At 0%" (slack) and "Servo Pulse At 100%" (full resistance), with a speed limit ("Servo Speed", %/s) so shifts do not jerk the cable. The DS3245SG holds its position without pulses and the cable cannot back-drive it, so the pulses stop after 2 s without movement ("Servo Release When Still"), which silences its holding buzz. The 3.3 V signal works without a level shifter. The DS3245SG gives about 35 kg·cm (3.4 Nm) at 5 V, roughly 130 N on a 25 mm arm against the measured 7–30 N, and its 2 µs dead band is about 0.3°. A 25 mm arm covers the 4 cm cable travel in about 90° of its 270°. Calibration: turn on "Servo Calibration Mode" (the slider starts at the current pulse, so nothing jumps), move "Servo Jog Pulse" to the slack end and press "Set Servo 0% Here", then to full resistance short of the end stop and press "Set Servo 100% Here". The stepper has the same: after homing, "Motor Calibration Mode", "Motor Jog Position" (mm from the stop) and "Set Motor 100% Here", stored in the runtime "Motor Travel" number.

Also needed for the servo: its own 5–7.4 V supply rated at least 5 A (stall current 3.5 A at 5 V, 5.8 A at 8.4 V), for example a buck converter from the 24 V adapter, never the ESP32 board's 5 V; a 470–1000 µF capacitor at the servo's supply; a shared ground with the ESP32; the 3.3 V signal is normally accepted by hobby servos. Mechanically: a bracket for the 40 × 20 mm body, the included 25T metal horn and a clamp to fix the cable to the horn.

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

Route selection uses a Zwift Ride controller emulated over DirCon, as [BikeControl](https://github.com/OpenBikeControl/bikecontrol/blob/main/INSTRUCTIONS_ZWIFT.md) does; see the DirCon section of [the transports guide](OPTIONAL_TRANSPORTS.md).

## Operating modes and button mapping

| Mode | Resistance source | Shifting button behavior |
| --- | --- | --- |
| Manual | One of 24 levels, evenly spaced over the travel; no grade | Step one level; works without networking |
| Simulation | A gear from Zwift's gearbox plus Zwift's grade (`sim_gain` % per grade %) | Shift one gear |
| ERG | Local regulator follows Zwift's power target using pedal feedback | Nothing: Zwift owns the target |

The base mode is Manual, the default after every boot, or Simulation, chosen with "Resistance Base Mode" in Home Assistant. Zwift's power target switches to ERG from either; when Zwift's ERG toggle goes off (it sends simulation parameters instead) or Zwift stops, the base mode returns, Manual at the level nearest the current load. Zwift's grade applies only in Simulation and its resistance targets are ignored, so Manual stays local; "Test Grade" sets a grade for trying Simulation without Zwift. "Resistance Event" in Home Assistant records what last changed the resistance (a button, Zwift's ERG on or off, a mode change), so an unexpected jump can be traced in the history. Each mode keeps its own step (Manual level, Simulation gear). The Simulation gearbox is Zwift's 24 virtual-shifting ratios, starting at gear 8: on the flat a gear's position is linear in log(ratio) between `gear_low` (gear 1, 0 %) and `gear_high` (gear 24, 75 %), leaving travel for climbs. Zwift's own virtual shifting (its gear ratio through the Zwift Ride controller, `set_gear_ratio`) is implemented but not used yet.

The left BC2 (`bc2_left_mac`) steps down (−) and up (+). The right BC2 takes turns through the Zwift Ride controller: − left and + right, each followed by A (Zwift asks for A to take the turn), hold + for A alone (straight on), hold − for a U-turn.

## Using two BC2 controllers

The [existing BC2 bridge code](https://raw.githubusercontent.com/dxD7/CYCPLUS-BC2-Virtual-Shifter/main/bc2_virtual_shifter.py) connects to one device and subscribes to `6e400003-b5a3-f393-e0a9-e50e24dcca9e`. It interprets bytes 6 and 7 as button states. It selects the first matching name and stores debounce and button state globally. A two-device implementation needs separate device selection and per-device state. No explicit unlock exchange appears in that code.

Inference: identical service UUIDs do not prevent two units from working; each BLE connection supplies its own device context. Use configured addresses or resolved bonded identities rather than the shared advertised name. Verify address persistence, firmware behavior, sleep/wake and reconnection on the purchased units. The decoder is reverse engineered and must be checked against raw packets.

There is no known protocol-level reason to require buying the units separately. The remaining risks are implementation and hardware validation, particularly event decoding and BLE capacity. Ordering two together avoids duplicate shipping while accepting that this is a custom integration.

With the pedals on ANT+, the proposed system needs two simultaneous BLE clients: the two BC2 units (three if falling back to Favero over BLE). A BLE connection to Zwift for controller output would add a server connection; a temporary BLE heart-rate receiver adds another client. Configure the installed ESPHome/ESP-IDF stack's connection limits explicitly and validate client/server coexistence. [ESPHome documents a default total of three connections, shared between client and server roles](https://next.esphome.io/components/esp32_ble/). Display RAM does not remove Bluetooth stack limits or Wi-Fi radio contention. Stress-test networking, display updates, motor operation and reconnection together.

Implemented in `packages/bike/bc2.yaml` with `bike_controller/bc2.h`: both units connect by address. Frames (14 bytes): `fe ef ff ee 02 06`, the states of + and − (0 not pressed since start, 1 pressed, 2 held, 3 released), a counter per button that advances with every state change, the battery, a zero byte, a flag that toggled when the + counter wrapped, and a sum of bytes 5–11. The units report about twice a second, so a whole click can arrive in one frame; the counters recover merged or lost clicks. A unit that slept restarts its counters, so the decoder resets on every connection and ignores implausible jumps (once read as a burst of downshifts). The batteries appear in Home Assistant.

## Mechanics and regulation

Mount the T8 nut in a carriage with a linear guide that prevents rotation. The carriage pulls the cable; mount the motor and guide in a rigid frame. The screw alone should not support lateral carriage loads.

Before designing mounts, measure cable travel in millimeters, pulling force throughout the travel, return behavior when released and screw travel per revolution. T8 alone does not specify pitch or lead. The motor's quoted holding torque does not establish available cable force during movement.

Rough force estimate for the ordered motor: F ≈ 2π·T·η / lead. At 1.0 A RMS (about 0.24 Nm of the 0.4 Nm rated at 1.68 A) and a brass-nut efficiency of 0.3–0.4, an 8 mm lead gives roughly 55–75 N (about 45–60 N at 0.8 A) and a 2 mm lead 220–300 N. An 8 mm lead is not self-locking: with the driver off the cable can back-drive the screw towards the slack end (the safe direction), and while running the hold current must keep the position.

Measured (stationary): the resistance paddle moves over its whole range with a light finger push; a kitchen scale pressed against it at the finger position never exceeded 1 kg (under ~10 N). Decision: the motor pulls the cable directly (straight carriage, no linkage to the paddle's arc). The paddle is a lever, so the cable force is the finger force times the ratio of finger to cable travel. The paddle is about 7 cm long and the cable moves roughly 3–5 cm (estimate). Measured directly on the cable (string looped around the cable head, pulled straight along the cable with a kitchen scale, stationary bike): about 0.7 kg, i.e. ~7 N, while the cable moves through its range, rising only at the end stop, which the motor never drives into. The ordered 8 mm-lead motor (45–60 N at 0.8 A) keeps a margin of six to eight times and gives a full sweep in 1–2 s, so it stays; if the loaded test confirms the force, 0.5–0.6 A would run cooler and quieter. Its screw is not self-locking (lead angle ~20°): the hold current keeps the position, and without current the cable can pull it back towards less resistance, the safe direction. Still to measure: the cable travel (sets `motor_travel_steps`) and the force while someone pedals hard (eddy-current forces can load the magnet arm).

Measured cable travel between minimum and maximum resistance: about 4 cm, configured as `motor_travel_steps: 16200` (0.5 mm clearance plus 40 mm at 400 steps/mm); a full sweep takes about 2 s at `speed` and 4 s in quiet mode.

Notes from the force discussion, to remember when testing:

- The ~7 N is plausible for a magnetic spin bike: stationary, the cable mainly works against the magnet arm's return spring, friction in the cable housing and the magnets' static pull towards the flywheel.
- It can rise noticeably while pedalling. The eddy-current braking force acts on the magnets along the flywheel's rotation: about P / rim speed, e.g. 300 W at 10–15 m/s is 20–30 N on the magnets. How much reaches the cable depends on where the arm pivots, and it may add to or subtract from the cable force. Allow 10–30 N extra until measured; the motor (45–60 N at 0.8 A, 70–90 N at 1.2 A) still covers it.
- Self-locking is not needed to limit heat. At standstill the TMC2209 drops to the hold current (`hold_ratio` 50 %, 0.4 A): about 2 × 0.4² A² × 1.65 Ω ≈ 0.5 W in the motor, roughly 2 W only while moving, and StealthChop is silent at standstill.
- Holding position for simulated gears and manual resistance relies on that hold current. Holding 7 N through an 8 mm lead needs about 0.005 Nm at the shaft (30 N about 0.02 Nm); at 0.4 A the motor holds roughly 0.09 Nm, a margin of at least four. A stepper does not creep: it holds until the load exceeds its holding torque and then skips whole steps. The margin makes lost steps unlikely, not impossible (shocks, vibration, a jam, a driver brown-out), and the system cannot see them; keep `hold_ratio` until loaded tests confirm the margin.
- The system has no position feedback, so lost steps generally go undetected. The TMC2209's reduced hold current and StallGuard (load sensing while moving) do not replace position feedback. The optional stop switch only catches an unexpected activation when the carriage actually reaches it; a position error within the working range stays unnoticed. ERG corrects the power error but does not restore the known motor position, so a position error still shifts manual levels, simulated gears and the distance to the mechanical stops. Re-homing (button, or e.g. when idle) is the only recovery today.
- An AS5600 magnetic encoder on the motor's rear shaft could add shaft feedback, but it is not a drop-in fix: the screw turns several revolutions over the travel (about 5 for 4 cm at 8 mm/rev), so it needs revolution counting, a properly centred and spaced diametric magnet on the shaft, and code to compare encoder and step position, detect faults (missing magnet, I2C errors) and decide whether to correct or re-home. Consider it only if loaded tests show lost steps.

If the loaded force turns out much higher (above ~30 N), a Tr8x2 screw (2 mm/rev, ~150–210 N at 0.8 A, self-locking) is the alternative: with 1/4 microsteps interpolated to 1/256 (`motor_microsteps: "4"`) it keeps 400 steps/mm and the same step rates, at a quarter of the cable speed (a 4 cm sweep in ~2 s at 600 rpm).

A stepper has no position feedback, so it must home after every start. Calibration defines minimum and maximum positions with clearance from physical stops. During development, homing requires an explicit command (`Home Resistance`; `home_on_boot` is off); startup must not unexpectedly pull the cable. Reestablish position after a restart before enabling automatic control.

Implemented (`components/resistance_motor`, `components/tmc2209`, `packages/bike/motor.yaml`): homing drives towards the slack-cable stop, so it releases rather than pulls. It first moves away briefly so the seek can accelerate, then seeks at reduced current until TMC2209 StallGuard4 (DIAG pin) or an optional home switch triggers, declares that point zero and backs off to a clearance (0 %). Stall pulses during acceleration are ignored; no trigger within `max_seek_steps`, a timeout, a switch still pressed after releasing, a driver fault or a driver reset (motor supply lost) stops the motor and requires homing again. The motor stays disabled until homed, and the controller's output is disabled until then too. StallGuard needs UART configuration, StealthChop, a minimum speed and a tuned threshold; it detects the stop through the lead screw, so test sensitivity and the force on the stop before relying on it alone. The home switch remains supported (`home_pin`) and is still recommended initially.

The TMC2209 is configured over its single-wire UART: RMS current from the sense resistors (the module's VREF potentiometer is ignored), 1/16 microsteps interpolated to 256, reduced hold current at standstill, and writes verified through the interface counter. A **Quiet Motor** switch (on by default) keeps StealthChop at all speeds and limits speed and acceleration; off, the driver switches to SpreadCycle above `spreadcycle_speed` for torque at full speed. Homing always runs in StealthChop. CoolStep (load-adaptive current) is available but off until tuned. Driver status (over temperature, short circuit, open load) and the live StallGuard value are published as diagnostics.

Start ERG with filtered power, limited movement speed and small corrections. A proposed initial regulation interval is 250–500 ms, adjusted to actual pedal updates. Calibrate resistance against power at several cadences, use that map as an initial estimate and let feedback correct the remaining error. [SmartSpin2k provides a reference for ERG and automatic resistance](https://github.com/doudar/SmartSpin2k); follow its license if reusing code.

The controller core is implemented in `components/bike_controller/controller.h` with host tests: Manual, Simulation and ERG modes, ERG on a learned brake model (power per actuator position at 80 rpm on a 5 % grid, power ~ cadence^1.25 as fitted from a ride on 2026-11-13 (the ideal eddy-brake square made it ease off when the rider spun faster); it jumps to the modelled position for the target and corrects the model where the power settles; riding steadily in Manual or Simulation teaches it too, but only after 8 s of calm cadence so an interval's spin-up is not learned; unmeasured points follow the measured ones; kept between rides) with rate and travel limits, local gears in Simulation, and a target position output that stays disabled until the actuator is homed. The first PI regulator hunted between about 10 W and 200 W on the real brake (2026-11-05), which is that steep around two thirds of the travel; the model replaced it. In simulation of such a brake, with 1 Hz power delayed 1.5 s, it settles from the untrained model in about 15 s; after riding the levels in Manual, a new target lands within about 20 % at once and within a few percent after one correction, without hunting. Until a motor package exists, the bike build exposes the target position, mode and gear, Resistance Up/Down buttons and a "Bench Test: Assume Homed" switch (always off after boot).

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

DirCon's cycling profile runs without the BLE server; the ANT+ source (`ant_cycling`) builds standard cycling measurements with the shared `cycling_data` logic. Add separate components for BC2, motor control and regulation. Keep the display package replaceable without changing the regulator. The bike configuration disables the footpod and uses a standalone UART package (`packages/bike/xiao.yaml`) while preserving the treadmill variant.

Enable new features through optional packages: telemetry, buttons, motor, then automatic control. Organize commits along those boundaries. Keep documentation and new or modified code comments in English. Modify existing comments only where functionality changes. Reconsider a separate repository if the bike project becomes an independent product.

## Shopping list

The ordered-item status comes from product information supplied by the user. This is a planning list, not a verified compatibility list or wiring diagram.

| Item | Quantity | Status and selection |
| --- | --- | --- |
| Favero MX-1 and Garmin HRM Pro Plus | Existing | Reuse; pedals and heart rate via ANT+ (BLE pedal fallback remains) |
| ESP32-S3 with display, 16 MB flash and 8 MB PSRAM | 1 | Waveshare ESP32-S3-Touch-LCD-1.47 (JD9853 172×320, AXS5106L touch unused): LCD SPI GPIO38/39, CS GPIO21, DC GPIO45, reset GPIO40, backlight GPIO46, touch I2C GPIO42/41, TF GPIO13-18, battery ADC GPIO12; header 4, RXD, TXD, VBUS, GND. The ESP32-S3-Touch-LCD-2 before it had poor WiFi (chip antenna on the display's metal back, about -84 dBm next to the access point) |
| NEMA17 with integrated 300 mm T8 lead screw | 1 | Ordered: JoyNano H40-T8, 1.8°, 1.68 A/phase, 1.65 Ω, 3.2 mH, 40 Ncm holding. Lead not stated (T8 screws are usually 8 mm/rev, some 2 mm): measure |
| TMC2209 module | 1 | Ordered: BIGTREETECH TMC2209 V1.2 (sold by KINGPRINTER), Rsense 0.11 Ω, VM 5.5–28 V, logic 3.3–5 V. UART on PDN_UART (fourth pin, left row): ESP TX through 1 kΩ, ESP RX direct; DIAG on the upward pin |
| Adjustable 3–24 V adapter, advertised maximum 5 A | 1 | Ordered; verify polarity and capacity at the selected voltage. Prefer 24 V for the motor (more torque at speed with 3.2 mH; the motor's "12 V" is nominal under a current-controlled driver; TMC2209 max 28 V) |
| A4988/DRV8825 expansion carrier | 1 of 3 ordered | Ordered: GERUI, 12–30 V, "5 V logic", DIP microstep switches. It does not route PDN_UART or DIAG, and 5 V logic would put 5 V on DIAG/UART into the ESP32 (not 5 V tolerant): feed its logic supply from 3.3 V, set the DIP switches off (UART address 0) and wire PDN_UART and DIAG directly, or skip it |
| XIAO nRF52840 for the bike | 1 | Additional board if the ordered one stays with the treadmill; validate ANT firmware first |
| nRF52840 SWD programmer compatible with the toolchain | 1 shared | Check existing equipment; the current XIAO build requires SWD |
| CYCPLUS BC2 | 2 | Both connected at once and decoded |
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
