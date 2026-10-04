#pragma once
#include "protocol.h"

namespace treadmill::dircon {
inline void install_cycling_profile(Protocol &protocol, const std::string &serial,
                                   std::function<Bytes()> power, std::function<Bytes()> cadence,
                                   std::function<Bytes()> heart_rate,
                                   std::function<Bytes()> indoor_bike) {
  protocol.characteristics.clear();
  auto constant = [&](uint16_t service, uint16_t id, const Bytes &value) {
    protocol.characteristics.push_back({uuid(service), uuid(id), 1, [value] { return value; }, {}});
  };
  constant(0x180a, 0x2a29, Bytes{'E', 'S', 'P', 'H', 'o', 'm', 'e'});
  constant(0x180a, 0x2a25, Bytes(serial.begin(), serial.end()));
  // Cadence, heart rate and power measurements; no target-setting features.
  constant(0x1826, 0x2acc, {0x02, 0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  protocol.characteristics.push_back({uuid(0x1826), uuid(0x2ad2), 5, std::move(indoor_bike), {}});
  // Crank revolution data supported, crank-based power measurement context.
  constant(0x1818, 0x2a65, {0x08, 0x00, 0x01, 0x00});
  constant(0x1818, 0x2a5d, {0x08}); // Left pedal (Favero MX-1).
  protocol.characteristics.push_back({uuid(0x1818), uuid(0x2a63), 5, std::move(power), {}});
  constant(0x1816, 0x2a5c, {0x02, 0x00});
  protocol.characteristics.push_back({uuid(0x1816), uuid(0x2a5b), 5, std::move(cadence), {}});
  protocol.characteristics.push_back({uuid(0x180d), uuid(0x2a37), 5, std::move(heart_rate), {}});
}
}  // namespace treadmill::dircon
