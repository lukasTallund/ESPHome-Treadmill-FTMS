#pragma once
#include "protocol.h"

namespace treadmill::dircon {
// FTMS Fitness Machine Control Point (2AD9) for the cycling profile. It only
// validates and translates commands; a local controller decides what the
// resistance motor does with them.
class BikeControlPoint {
 public:
  enum Result : uint8_t { SUCCESS = 0x01, NOT_SUPPORTED = 0x02, INVALID = 0x03, NOT_PERMITTED = 0x05 };
  // Supported ranges (2AD6 resistance level, 2AD8 power), also used to reject targets.
  static constexpr int16_t RESISTANCE_MAX = 1000;  // 100.0, resolution 0.1
  static constexpr int16_t POWER_MAX = 2000;       // W

  std::function<bool()> can_control;  // Network ownership; false rejects the request.
  std::function<void()> on_control;   // This client now owns control.
  std::function<void(float watts)> on_target_power;
  std::function<void(float level)> on_target_resistance;
  // Grade %, wind speed m/s, rolling resistance coefficient, wind resistance kg/m.
  std::function<void(float grade, float wind, float crr, float cw)> on_simulation;
  std::function<void()> on_stop;  // Stop, pause, reset or lost control: hold safely.

  bool write(const Bytes &data) {
    if (data.empty()) return false;
    uint8_t op = data[0];
    response_ = {0x80, op, handle_(op, data)};
    return true;
  }
  // Ownership ended (client disconnected): targets no longer apply.
  void release() {
    if (!controlled_) return;
    controlled_ = false;
    status_ = {0xff};
    if (on_stop) on_stop();
  }
  bool controlled() const { return controlled_; }
  Bytes response() const { return response_; }
  // Fitness Machine Status (2ADA) for the latest accepted command.
  Bytes status() const { return status_; }

  void install(Protocol &protocol) {
    auto &out = protocol.characteristics;
    // Target setting: resistance (bit 2), power (bit 3), indoor bike simulation (bit 13).
    for (auto &c : out)
      if (c.id == uuid(0x2acc)) c.read = [] { return Bytes{0x02, 0x44, 0x00, 0x00, 0x0c, 0x20, 0x00, 0x00}; };
    auto range = [](int16_t maximum, uint16_t increment) {
      return Bytes{0, 0, static_cast<uint8_t>(maximum), static_cast<uint8_t>(maximum >> 8),
                   static_cast<uint8_t>(increment), static_cast<uint8_t>(increment >> 8)};
    };
    out.push_back({uuid(0x1826), uuid(0x2ad6), 1, [range] { return range(RESISTANCE_MAX, 10); }, {}});
    out.push_back({uuid(0x1826), uuid(0x2ad8), 1, [range] { return range(POWER_MAX, 1); }, {}});
    out.push_back({uuid(0x1826), uuid(0x2ad9), 6, [this] { return response(); },
                   [this](const Bytes &data) { return write(data); }});
    out.push_back({uuid(0x1826), uuid(0x2ada), 4, [this] { return status(); }, {}});
  }

 private:
  static int16_t int16_(const Bytes &data, size_t offset) {
    return static_cast<int16_t>(data[offset] | (data[offset + 1] << 8));
  }
  uint8_t handle_(uint8_t op, const Bytes &data) {
    if (op == 0x00) {
      if (data.size() != 1) return INVALID;
      if (!can_control || !can_control()) return NOT_PERMITTED;
      controlled_ = true;
      if (on_control) on_control();
      return SUCCESS;
    }
    if (op != 0x01 && op != 0x04 && op != 0x05 && op != 0x07 && op != 0x08 && op != 0x11) return NOT_SUPPORTED;
    if (!controlled_ || !can_control || !can_control()) return NOT_PERMITTED;
    switch (op) {
      case 0x01:  // Reset: targets cleared, control released.
        if (data.size() != 1) return INVALID;
        controlled_ = false;
        status_ = {0x01};
        if (on_stop) on_stop();
        return SUCCESS;
      case 0x04: {  // FTMS 1.0 sends UINT8 (0.1), later revisions SINT16 (0.1).
        if (data.size() != 2 && data.size() != 3) return INVALID;
        int16_t level = data.size() == 2 ? data[1] : int16_(data, 1);
        if (level < 0 || level > RESISTANCE_MAX) return INVALID;
        status_ = {0x07, static_cast<uint8_t>(level > 255 ? 255 : level)};
        if (on_target_resistance) on_target_resistance(level / 10.0f);
        return SUCCESS;
      }
      case 0x05: {
        if (data.size() != 3) return INVALID;
        int16_t watts = int16_(data, 1);
        if (watts < 0 || watts > POWER_MAX) return INVALID;
        status_ = {0x08, data[1], data[2]};
        if (on_target_power) on_target_power(watts);
        return SUCCESS;
      }
      case 0x07:
        if (data.size() != 1) return INVALID;
        status_ = {0x04};
        return SUCCESS;
      case 0x08:  // 1 = stop, 2 = pause.
        if (data.size() != 2 || (data[1] != 1 && data[1] != 2)) return INVALID;
        status_ = {0x02, data[1]};
        if (on_stop) on_stop();
        return SUCCESS;
      default: {  // 0x11 simulation: wind 0.001 m/s, grade 0.01 %, Crr 0.0001, Cw 0.01 kg/m.
        if (data.size() != 7) return INVALID;
        status_ = {0x12, data[1], data[2], data[3], data[4], data[5], data[6]};
        if (on_simulation)
          on_simulation(int16_(data, 3) / 100.0f, int16_(data, 1) / 1000.0f, data[5] / 10000.0f, data[6] / 100.0f);
        return SUCCESS;
      }
    }
  }
  bool controlled_{false};
  Bytes response_, status_;
};
}  // namespace treadmill::dircon
