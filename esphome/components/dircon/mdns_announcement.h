#pragma once
#include "protocol.h"
#include <initializer_list>

namespace treadmill::dircon {
inline constexpr const char CYCLING_SERVICE_UUIDS[] =
    "00001826-0000-1000-8000-00805f9b34fb,00001818-0000-1000-8000-00805f9b34fb,"
    "00001816-0000-1000-8000-00805f9b34fb,0000180d-0000-1000-8000-00805f9b34fb";
namespace mdns_wire {
inline void u16(Bytes &out, uint16_t value) { out.push_back(value >> 8); out.push_back(value & 255); }
inline void u32(Bytes &out, uint32_t value) { u16(out, value >> 16); u16(out, value & 65535); }
inline Bytes name(std::initializer_list<std::string> labels) {
  Bytes out;
  for (const auto &label : labels) {
    if (label.empty() || label.size() > 63) return {};
    out.push_back(label.size());
    out.insert(out.end(), label.begin(), label.end());
  }
  out.push_back(0);
  return out.size() <= 255 ? out : Bytes{};
}
inline void record(Bytes &out, const Bytes &owner, uint16_t type, uint16_t klass, uint32_t ttl,
                   const Bytes &data) {
  out.insert(out.end(), owner.begin(), owner.end());
  u16(out, type); u16(out, klass); u32(out, ttl); u16(out, data.size());
  out.insert(out.end(), data.begin(), data.end());
}
}  // namespace mdns_wire

// One PTR answer, with SRV/TXT/A in Additional Records (RFC 6763 section 12.1).
inline Bytes cycling_mdns_announcement(const std::string &instance, const std::string &hostname,
                                       uint16_t port, const std::array<uint8_t, 4> &ip,
                                       const std::vector<std::string> &txt) {
  using namespace mdns_wire;
  auto service = name({"_wahoo-fitness-tnp", "_tcp", "local"});
  auto full_instance = name({instance, "_wahoo-fitness-tnp", "_tcp", "local"});
  auto host = name({hostname, "local"});
  if (full_instance.empty() || host.empty() || port == 0) return {};
  Bytes txt_data;
  for (const auto &field : txt) {
    if (field.size() > 255) return {};
    txt_data.push_back(field.size());
    txt_data.insert(txt_data.end(), field.begin(), field.end());
  }
  if (txt_data.empty()) txt_data.push_back(0);
  if (txt_data.size() > 1024) return {};
  Bytes out{0, 0, 0x84, 0, 0, 0, 0, 1, 0, 0, 0, 3};
  record(out, service, 12, 1, 4500, full_instance);
  Bytes srv{0, 0, 0, 0};
  u16(srv, port);
  srv.insert(srv.end(), host.begin(), host.end());
  record(out, full_instance, 33, 0x8001, 120, srv);
  record(out, full_instance, 16, 0x8001, 4500, txt_data);
  record(out, host, 1, 0x8001, 120, Bytes(ip.begin(), ip.end()));
  return out;
}
}  // namespace treadmill::dircon
