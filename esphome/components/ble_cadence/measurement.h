#pragma once
#include <cmath>
#include <cstdint>
#include <vector>

namespace esphome::ble_cadence {
inline float parse_measurement(const std::vector<uint8_t> &data) {
  if (data.size() < 4 || (data[0] & 0xf8)) return NAN;
  size_t expected = 4 + ((data[0] & 1) ? 2 : 0) + ((data[0] & 2) ? 4 : 0);
  if (data.size() != expected) return NAN;
  return data[3];
}
}  // namespace esphome::ble_cadence
