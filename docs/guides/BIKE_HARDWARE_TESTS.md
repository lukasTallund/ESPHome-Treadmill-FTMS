# Bike hardware test checklist

Everything below is implemented and host-tested but **unverified on hardware**. Run the sections in order as the parts arrive; each lists what to set, what to do and what must be observed. Record results (and any changed default) in [the smart bike plan](SMART_BIKE_PLAN.md).

Placeholders to replace as you go, all in `esphome/config-bike.yaml` unless noted:

| Placeholder | Found in section |
| --- | --- |
| `ant_hr_device_id`, `ant_power_device_id` (now `any`) | 2, 3 |
| `xiao_rx_pin`, `xiao_tx_pin`, `tmc_*_pin`, `motor_*_pin` | 4 |
| `motor_run_current`, `motor_homing_current`, `r_sense` | 5 |
| `motor_stall_threshold` | 6 |
| `motor_travel_steps`, `motor_max_seek_steps`, controller gains | 7, 8 |

## 0. Possible now, without new hardware

- [ ] **Zwift Controllable pairing on the combined build is impossible by design**: it is read-only. To test FTMS control before the bike board exists, flash `config-bike.yaml` to any spare ESP32-S3 dev board (no XIAO or motor attached; driver will report "No UART reply" and homing is refused).
  - In Zwift, pair `KICKR BIKE` as Controllable.
  - Log (`logger.level: DEBUG`) must show a write to `2AD9` with opcode `00` (Request Control), then `TCP 36867 client N controls resistance`.
  - Ride a few minutes: `Zwift Control Mode` should become `Simulation` with changing `Zwift Target Grade`; start an ERG workout: `ERG` and `Zwift Target Power`.
  - If Zwift refuses the device as Controllable or never writes `2AD9`, capture the full DirCon debug log; the fallback is Wahoo's proprietary trainer characteristic.
  - `Resistance Target Position` stays unknown (motor not homed): expected.

## 1. XIAO nRF52840 (each board) and SWD programmer

- [ ] Build `firmware/xiao-ant` with the real license and network keys in `config/ant_private.h`; flash S212 7.0.1 + application over SWD.
- [ ] On boot the ESP32 log shows `ANT Bridge Last Line: ANT BOOT node_start=ok config=waiting`, then `ANT CFG roles=…` within a second (ESPHome answered with `[CFG:…]`).
- [ ] Every 5 s the diagnostic line shows the expected `roles=` mask (treadmill `0B` = HR + footpod; bike `05` = HR + power). Without ESPHome attached, no ANT channel opens.
- [ ] Unplug/replug the XIAO: ESPHome sees `ANT BOOT`, resends the configuration, data resumes.

## 2. Heart rate over ANT (both boards)

- [ ] With `ant_hr_device_id: any`, the log shows `Heart rate from ANT device <id>`. Put that ID in the configuration; confirm another nearby strap is then ignored.
- [ ] Heart rate matches the watch within ±2 bpm.
- [ ] Take the strap off: heart rate becomes unknown within ~5 s; it recovers when worn again.

## 3. Favero MX-1 over ANT+ (bike XIAO)

- [ ] With `ant_power_device_id: any`, pedal: log shows `Bicycle power from ANT device <id>`. Set the ID.
- [ ] `Cycling Power`/`Cycling Cadence` match the Favero app (power within a few W of the BLE value at steady effort; cadence ±2 RPM).
- [ ] Stop pedalling: power and cadence show 0 within ~3–4 s. Let the pedal sleep: values become unknown; wake: they return.
- [ ] Zwift (paired to `KICKR BIKE` for power and cadence): watts and RPM match; cadence does not spike at start or after a pause.
- [ ] Compare a short ride against the Favero app for the same effort.

## 4. Bike ESP32-S3 display board

- [ ] Identify the board, schematic and free GPIOs; replace the pin placeholders. Avoid strapping pins (0, 3, 45, 46) and the display/SD pins.
- [x] The board is a Waveshare ESP32-S3-LCD-1.47B: LCD GPIO39–42/45 with the backlight on GPIO46 (not 48 as on the original 1.47); the display works. The display shows mode, power, resistance/gear/target, cadence and heart rate; check orientation, colours (inversion) and the 34-pixel offset. If the image is shifted or mirrored, adjust `offset_width`/`rotation` in `packages/bike/display.yaml`.
- [ ] Wire the XIAO both ways (ESP TX → XIAO D7, XIAO D6 → ESP RX, GND); repeat sections 1–3 on this board.
- [ ] DirCon discovery and Zwift pairing work on Wi-Fi with no treadmill running.

## 5. TMC2209 on the bench (motor unloaded, no cable)

Wiring (BTT TMC2209 V1.2): STEP, DIR, EN (active low), DIAG (upward pin) to the configured pins; single-wire UART on PDN_UART (fourth pin, left row): ESP TX through 1 kΩ, ESP RX directly; MS1/MS2 low or open (address 0). VDD/VIO from the ESP32's 3.3 V, never 5 V (DIAG and UART would then drive 5 V into the ESP32). Motor supply 12–24 V (24 V preferred, never above 28 V) with a capacitor at the module. If using the GERUI carrier: feed its "5 V" logic input from 3.3 V, DIP switches off, and run PDN_UART and DIAG as separate wires (the carrier does not route them). A reported pitfall with these modules on ESP32 is a missing 1 kΩ or a TX/RX mix-up.

- [ ] The listing states Rsense 0.11 Ω (the default); check the resistor marking (R110) anyway.
- [ ] Motor coils: black A+, green A−, red B+, blue B− (JoyNano). Measure ~1.65 Ω per coil before connecting.
- [ ] Boot: log shows `Configured: 0.80 A RMS …`, `Resistance Motor Driver: OK`. If `No UART reply`: wiring, resistor, address or baud rate.
- [ ] Unpowered motor supply: the driver reports a fault / no UART; homing is refused. Restore supply: `Driver reset detected … reconfiguring`, and the motor is marked not homed.
- [ ] Press **Home Resistance** with the motor free: it first turns briefly one way (release), then the other way (seek). The seek direction must be towards the slack-cable end; if not, invert `dir_pin`.
- [ ] Without a stop, homing ends in `Fault` after `max_seek_steps` (driver off). Hold the shaft by hand during the seek: it should stall and report `Stop found`.
- [ ] Driver and motor temperature after 10 minutes holding and moving at `motor_run_current`; add a heatsink/fan if hot.
- [ ] **Quiet Motor** on: near-silent StealthChop moves at `quiet_speed`. Off: faster moves; confirm SpreadCycle above `spreadcycle_speed` is not unpleasantly loud and has no step loss.
- [ ] Highest reliable `speed` without missed steps (ESPHome's a4988 stepping is loop-driven; verify 8000 steps/s is achievable, otherwise lower it).

## 5b. Servo instead of the stepper (`packages/bike/servo.yaml`, the default actuator in `config-bike.yaml`)

- [x] Servo on the adjustable adapter at 7 V, ESP32 through a 5 V step-down, signal on GPIO4 through a 3.3→5 V level converter, shared ground. It needed its own LEDC timer: sharing one with the display backlight gave 1 kHz pulses that the servo ignored.
- [x] Without the cable: "Servo Calibration Mode" on, move "Servo Jog Pulse": the servo follows.
- [x] With the cable: slack end and full resistance calibrated (mounting still provisional).
- [ ] Calibration off: Resistance Up/Down and Zwift move between those ends at "Servo Speed"; the servo holds against pedalling without buzzing or getting hot.
- [ ] "Resistance Servo" off: note whether this servo holds or relaxes without pulses.
- [ ] After a reboot the servo goes to the controller's position (0 % by default, slack) without pulling.

## 6. StallGuard homing threshold

- [ ] Watch `Resistance Motor StallGuard` (SG_RESULT) while homing at `homing_speed`: note the value moving freely and when pressed against the stop.
- [ ] Set `motor_stall_threshold` so that `2 × threshold` lies between those values (SG_RESULT below it means stall). Higher = more sensitive.
- [ ] Repeat homing 20 times from different positions: zero lands within a few steps of the same physical point (compare with a mark or the switch); no false stall during the release move or the first 300 ms (`stall_blanking`).
- [ ] Lower `motor_homing_current` until stall detection is clean but the motor still moves the carriage reliably; the stop must take the force without damage.
- [ ] Calibrate travel: after homing, "Motor Calibration Mode" on, move "Motor Jog Position" to full resistance short of the end stop, "Set Motor 100% Here"; check "Motor Travel" is restored after a reboot.
- [ ] Decide whether a home switch is still needed (plan recommends one initially); it can be added as `home_pin` alongside StallGuard. With a switch: a press while homed must report `Position lost` and stop.

## 7. Cable mechanism

- [ ] Measure screw lead (T8 is usually 8 mm/rev = 400 steps/mm at 1/16; a 2 mm lead is 1600 steps/mm and needs four times the step rate for the same speed, so also scale `speed`/`homing_speed`) and the usable cable travel; set `motor_travel_steps` (100 %) and `motor_max_seek_steps` (longer than the full travel).
- [x] Cable force, stationary: ~0.7 kg (~7 N) pulled straight along the cable with a kitchen scale, more only at the end stop.
- [ ] Same measurement while someone pedals hard. The motor gives roughly 45–60 N at 0.8 A; if the loaded force approaches a third of that, raise `motor_run_current` towards 1.2 A; if it stays near 7 N, try 0.5–0.6 A (cooler, quieter, gentler homing).
- [x] Cable travel from minimum to maximum resistance: ~4 cm, set as `motor_travel_steps: 16200`. Verify on the mechanism that 100 % stops short of the end stop and 0 % gives the lowest resistance. At maximum resistance the motor must hold position with the hold current (`hold_ratio`); watch for slipping back after moves.
- [ ] Clearance (`clearance_steps`, default 0.5 mm) keeps the carriage off the stop at 0 %.
- [ ] Resistance Up/Down covers the whole range in manual mode without Wi-Fi; full travel without binding; manual cable release works with the motor off.
- [ ] After a reboot nothing moves until **Home Resistance** (unless `home_on_boot` is enabled deliberately).
- [ ] Measure power vs position at 60/90 RPM (a few points); note the W per % in the steep part, for section 8.

## 8. Simulation and ERG on the bike

- [ ] Simulation: adjust `sim_flat`/`sim_gain` so flat roads and hills feel right; check local gears (Resistance Up/Down) change load in Simulation mode.
- [ ] ERG: with the measured W/%, check the default gains. Simulated: settles a 200 W step in 4–10 s for 3–12 W/%, oscillates near 20 W/%. Try steps 150→250→150 W at 70 and 95 RPM: no sustained oscillation, overshoot < ~10 %.
- [ ] Stop pedalling in ERG: position holds (no pulling); resume: load returns gradually.
- [ ] Pedal power drop-out (sleep or out of range): ERG holds position.
- [ ] Close Zwift mid-workout: `Zwift Control Mode: Stopped`, controller stays at the current load in Manual; local buttons work.
- [ ] Shifting in ERG leaves ERG for Manual at the current position.

## 9. BC2 buttons and Zwift controls

- [x] Raw notifications from each unit captured and decoded (`bike_controller/bc2.h`).
- [x] Both units connected at once, identified by address; the left unit shifts locally.
- [ ] Sleep/wake and reconnection during a ride.
- [ ] Zwift pairs `KICKR BIKE` (Power, Controllable) and `KICKR BIKE PRO` (Controls) at once without losing power.
- [ ] Turns: − left, + right at an intersection; hold − for a U-turn.
- [ ] Virtual shifting: with Zwift showing a gear, the left unit changes Zwift's gear and the bike's resistance follows ("Zwift gear ratio" in the log, "(Zwift)" after the gear in the Debug view).

## 9b. Standby

- [ ] Set "Standby After" to 1 min: the display goes dark and "Bike State" shows Standby; Resistance Up or "Wake Bike" wakes it.
- [ ] With the bike XIAO connected: turning the cranks wakes the bike within a few seconds.
- [ ] A Zwift session never drops into standby while connected.

## 10. Full ride

- [ ] 60+ minutes: Wi-Fi/DirCon, XIAO ANT (HR + power), BC2s, display and motor together; driver temperature; no resets (check uptime) and no lost position.
- [ ] Power-cycle the motor supply mid-ride: motor stops, marked not homed, nothing pulls; re-home works.
