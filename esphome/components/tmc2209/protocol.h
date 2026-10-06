#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace esphome::tmc2209 {
// TMC2209 single-wire UART datagrams and register values (datasheet rev 1.08;
// layouts cross-checked with the TMCStepper library). Hardware independent.
enum Register : uint8_t {
  GCONF = 0x00, GSTAT = 0x01, IFCNT = 0x02, IOIN = 0x06, IHOLD_IRUN = 0x10, TPOWERDOWN = 0x11,
  TSTEP = 0x12, TPWMTHRS = 0x13, TCOOLTHRS = 0x14, SGTHRS = 0x40, SG_RESULT = 0x41, COOLCONF = 0x42,
  CHOPCONF = 0x6C, DRV_STATUS = 0x6F, PWMCONF = 0x70,
};
constexpr uint8_t SYNC = 0x05;
constexpr float CLOCK_HZ = 12e6f;  // Internal clock; TSTEP counts these cycles.

inline uint8_t crc8(const uint8_t *data, size_t length) {
  uint8_t crc = 0;
  for (size_t i = 0; i < length; ++i) {
    uint8_t byte = data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = ((crc >> 7) ^ (byte & 1)) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
      byte >>= 1;
    }
  }
  return crc;
}
inline std::array<uint8_t, 8> write_datagram(uint8_t node, uint8_t reg, uint32_t value) {
  std::array<uint8_t, 8> out{SYNC, node, static_cast<uint8_t>(reg | 0x80), static_cast<uint8_t>(value >> 24),
                             static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 8),
                             static_cast<uint8_t>(value), 0};
  out[7] = crc8(out.data(), 7);
  return out;
}
inline std::array<uint8_t, 4> read_datagram(uint8_t node, uint8_t reg) {
  std::array<uint8_t, 4> out{SYNC, node, reg, 0};
  out[3] = crc8(out.data(), 3);
  return out;
}

// Finds the 8-byte reply (05 FF reg data[4] crc) in received bytes. With the
// usual single-wire wiring the request's own echo arrives first and is skipped.
inline bool parse_reply(const uint8_t *data, size_t length, uint8_t reg, uint32_t &value) {
  for (size_t i = 0; i + 8 <= length; ++i) {
    const uint8_t *r = data + i;
    if (r[0] != SYNC || r[1] != 0xFF || r[2] != reg || crc8(r, 7) != r[7]) continue;
    value = static_cast<uint32_t>(r[3]) << 24 | static_cast<uint32_t>(r[4]) << 16 | static_cast<uint32_t>(r[5]) << 8 | r[6];
    return true;
  }
  return false;
}

// RMS motor current to current scale (CS 0-31) and sense range.
struct CurrentScale { uint8_t cs; bool vsense; };
inline CurrentScale current_scale(float amps, float r_sense) {
  auto scale = [&](float full_scale) { return 32.0f * 1.41421f * amps * (r_sense + 0.02f) / full_scale - 1; };
  float cs = scale(0.325f);
  bool vsense = cs < 16;  // Low currents: the high-sensitivity range keeps resolution.
  if (vsense) cs = scale(0.180f);
  return {static_cast<uint8_t>(std::fmin(std::fmax(std::floor(cs), 0.0f), 31.0f)), vsense};
}
inline float current_amps(uint8_t cs, bool vsense, float r_sense) {
  return (cs + 1) / 32.0f * (vsense ? 0.180f : 0.325f) / (r_sense + 0.02f) / 1.41421f;
}

// UART owns configuration (pdn_disable, mstep_reg_select); current comes from
// CS and the sense resistors only (i_scale_analog = 0, the VREF pot is
// ignored); StealthChop (en_spreadcycle = 0), which StallGuard4 requires.
inline uint32_t gconf(bool reverse) {
  return (reverse ? 1u << 3 : 0) | 1u << 6 | 1u << 7 | 1u << 8;
}
// Datasheet default chopper (toff 3, hstrt 5, hend 0, tbl 2) with the
// microstep resolution and interpolation to 256 microsteps.
inline uint32_t chopconf(uint16_t microsteps, bool vsense) {
  uint32_t mres = 0;
  for (uint16_t steps = 256; steps > microsteps && mres < 8; steps >>= 1) ++mres;
  return 0x10000053u | (vsense ? 1u << 17 : 0) | mres << 24;
}
inline uint32_t ihold_irun(uint8_t hold, uint8_t run, uint8_t hold_delay = 6) {
  return (hold & 31u) | (run & 31u) << 8 | (hold_delay & 15u) << 16;
}
// Speed thresholds are TSTEP values (clock cycles per step, 20 bits).
// StallGuard and CoolStep are active while TSTEP <= TCOOLTHRS, i.e. above
// this step rate; SpreadCycle replaces StealthChop while TSTEP < TPWMTHRS.
inline uint32_t speed_threshold(float steps_per_second) {
  if (steps_per_second <= 0) return 0;
  return static_cast<uint32_t>(std::fmin(CLOCK_HZ / steps_per_second, 0xFFFFF));
}
inline uint32_t tcoolthrs(float min_steps_per_second) { return speed_threshold(min_steps_per_second); }
// Quiet: StealthChop at every speed (TPWMTHRS 0). Otherwise hybrid: SpreadCycle
// above the given speed for torque at high step rates.
inline uint32_t tpwmthrs(bool quiet, float spreadcycle_steps_per_second) {
  return quiet ? 0 : speed_threshold(spreadcycle_steps_per_second);
}
// CoolStep: lowers current at light load, down to half of the run current
// (semin 5, semax 2, increments of one step, fastest decrease disabled).
inline uint32_t coolconf(bool enabled) { return enabled ? (5u | 2u << 8 | 0u << 5 | 0u << 13) : 0; }
inline bool valid_microsteps(uint16_t microsteps) {
  return microsteps >= 1 && microsteps <= 256 && (microsteps & (microsteps - 1)) == 0;
}

// DRV_STATUS flags worth surfacing.
struct DriverStatus {
  bool over_temperature, warning, short_circuit, open_load, standstill;
  uint8_t current_scale;
};
inline bool driver_fault(const DriverStatus &status) { return status.over_temperature || status.short_circuit; }
inline DriverStatus driver_status(uint32_t value) {
  return {(value & 2) != 0, (value & 1) != 0, (value & 0x3C) != 0, (value & 0xC0) != 0, (value >> 31) != 0,
          static_cast<uint8_t>((value >> 16) & 31)};
}
}  // namespace esphome::tmc2209
