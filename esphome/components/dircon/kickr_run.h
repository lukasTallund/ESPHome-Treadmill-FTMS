#pragma once

#include "protocol.h"
#include <cmath>

namespace treadmill::dircon {
inline constexpr char KICKR_SERVICE_UUIDS[] =
    "0x1826,0x1814,A026EE0E-0A7D-4AB3-97FA-F1500F9FEB8B,0x180D";
// A DNS-SD TXT string includes the key and equals sign in its 255-byte limit.
static_assert(sizeof("ble-service-uuids=") + sizeof(KICKR_SERVICE_UUIDS) - 2 <= 255);

inline UUID wahoo_uuid(uint16_t value) {
  auto id = uuid("a0260000-0a7d-4ab3-97fa-f1500f9feb8b");
  id[2] = value >> 8;
  id[3] = value & 255;
  return id;
}

inline std::string kickr_serial(const std::string &mac) {
  uint32_t hash = 2166136261U;
  for (unsigned char c : mac) hash = (hash ^ c) * 16777619U;
  return std::to_string(900000000U + hash % 100000000U);
}

inline Bytes wahoo_grade_command(const Bytes &data) {
  if (data.size() != 3) return {};
  if (data[0] == 0x11) return data;
  if (data[0] != 0x46) return {};
  uint16_t encoded = data[1] | (static_cast<uint16_t>(data[2]) << 8);
  auto grade = static_cast<uint16_t>(static_cast<int16_t>(std::lround(encoded * 20000.0 / 65535.0 - 10000.0)));
  return {0x11, static_cast<uint8_t>(grade), static_cast<uint8_t>(grade >> 8)};
}

// Network-only compatibility profile. The BLE catalog and its automations stay separate.
// Service layout and opaque Wahoo status/response bytes follow NordicFTMS's KICKR RUN profile.
class KickrRunProfile {
 public:
  std::function<bool()> can_control;
  std::function<bool(const Bytes &)> set_grade;

  Bytes status() const {
    return {0xff, static_cast<uint8_t>(can_control && can_control()), 0, 0, 0, 0,
            0xd9, 0x53, 0xe4, 0, 0, 0, 0, 0, 0xee, 0xef, 0, 0, 0, 0};
  }

  bool write(const Bytes &data) {
    if (data.empty()) return false;
    if (data[0] == 0x11 || data[0] == 0x46) {
      auto grade = wahoo_grade_command(data);
      if (grade.empty() || !can_control || !can_control() || !set_grade || !set_grade(grade)) return false;
    } else if ((data[0] == 0x43 && data.size() != 7) || (data[0] == 0x42 && data.size() != 3)) {
      return false;
    }
    // Wahoo's vendor response uses 02; it is not an FTMS result code.
    response_ = {0xfe, data[0], 0x02};
    return true;
  }

  void install(Protocol &protocol, const std::string &serial) {
    auto bindings = std::move(protocol.characteristics);
    auto &out = protocol.characteristics;
    out.clear();
    auto info = [&](uint16_t id, const std::string &text) {
      out.push_back({uuid(0x180a), uuid(id), 1, [text] { return Bytes(text.begin(), text.end()); }, {}});
    };
    info(0x2a29, "Wahoo Fitness");
    info(0x2a25, serial);
    info(0x2a27, "4");
    info(0x2a26, "1.6.17");
    auto auxiliary = [&](uint16_t service, uint16_t id, uint8_t properties) {
      out.push_back({wahoo_uuid(service), wahoo_uuid(id), properties, [] { return Bytes{}; },
                     [](const Bytes &) { return true; }, false, true});
    };
    auxiliary(0xee01, 0xe002, 6);
    auxiliary(0xee01, 0xe004, 4);
    auxiliary(0xee01, 0xe03b, 6);
    out.push_back({wahoo_uuid(0xee0e), wahoo_uuid(0xe03e), 6,
                   [this] { return response_; }, [this](const Bytes &data) { return write(data); }, false, true});
    out.push_back({wahoo_uuid(0xee0e), wahoo_uuid(0xe03d), 4, [this] { return status(); }, {}, false, true});
    auxiliary(0xee0e, 0xe040, 4);
    auto bind = [&](uint16_t id, uint8_t properties) {
      auto it = std::find_if(bindings.begin(), bindings.end(), [id](const auto &c) { return c.id == uuid(id); });
      if (it == bindings.end()) return;
      auto c = *it;
      c.properties = properties;
      c.reply_on_write = false;
      if (id == 0x2acc) c.read = [] { return Bytes{0x08, 0x14, 0, 0, 0x02, 0, 0, 0}; };
      if (id == 0x2a54) c.read = [] { return Bytes{0x02, 0}; };
      out.push_back(std::move(c));
    };
    bind(0x2acc, 1);
    bind(0x2ad5, 1);
    bind(0x2ad9, 6);
    bind(0x2acd, 4);
    bind(0x2ada, 4);
    bind(0x2a53, 4);
    bind(0x2a54, 1);
    auxiliary(0xee06, 0xe023, 6);
    auxiliary(0xee06, 0xe018, 6);
    bind(0x2a37, 4);
  }

 private:
  Bytes response_;
};
}  // namespace treadmill::dircon
