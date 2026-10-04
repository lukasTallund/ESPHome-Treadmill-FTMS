#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace treadmill::dircon {
using Bytes = std::vector<uint8_t>;
using UUID = std::array<uint8_t, 16>;

inline UUID uuid(const std::string &text) {
  UUID result{};
  size_t nibble = 0;
  for (char c : text) {
    if (c == '-') continue;
    int v = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 :
            c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
    if (v < 0 || nibble >= 32) return {};
    result[nibble / 2] |= static_cast<uint8_t>(v << (nibble % 2 ? 0 : 4));
    ++nibble;
  }
  return nibble == 32 ? result : UUID{};
}
inline UUID uuid(uint16_t value) {
  auto result = uuid("00000000-0000-1000-8000-00805f9b34fb");
  result[2] = value >> 8;
  result[3] = value & 255;
  return result;
}
inline void append(Bytes &out, const UUID &value) { out.insert(out.end(), value.begin(), value.end()); }

// Route network FTMS grades through the existing Wahoo grade mapping.
inline Bytes grade_command(const Bytes &data) {
  if (data.size() == 3 && data[0] == 0x03) {
    int32_t grade = static_cast<int16_t>(static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8));
    grade *= 10;
    if (grade < -32768 || grade > 32767) return {};
    auto raw = static_cast<uint16_t>(grade);
    return {0x11, static_cast<uint8_t>(raw), static_cast<uint8_t>(raw >> 8)};
  }
  if (data.size() == 7 && data[0] == 0x11) return {0x11, data[3], data[4]};
  return {};
}

struct Packet {
  uint8_t version{1}, type{0}, sequence{0}, status{0};
  Bytes payload;
  Bytes encode() const {
    Bytes out{version, type, sequence, status, static_cast<uint8_t>(payload.size() >> 8),
              static_cast<uint8_t>(payload.size())};
    out.insert(out.end(), payload.begin(), payload.end());
    return out;
  }
};

// TCP can split a packet at any byte or deliver several packets in one read.
class Decoder {
 public:
  static constexpr size_t MAX_PAYLOAD = 512;
  bool push(const uint8_t *data, size_t size) {
    if (buffer_.size() + size > 2048) return false;
    buffer_.insert(buffer_.end(), data, data + size);
    return true;
  }
  int next(Packet &packet) {
    if (buffer_.size() < 6) return 0;
    size_t length = (static_cast<size_t>(buffer_[4]) << 8) | buffer_[5];
    if (length > MAX_PAYLOAD) return -1;
    if (buffer_.size() < length + 6) return 0;
    packet = {buffer_[0], buffer_[1], buffer_[2], buffer_[3],
              Bytes(buffer_.begin() + 6, buffer_.begin() + 6 + length)};
    buffer_.erase(buffer_.begin(), buffer_.begin() + 6 + length);
    return 1;
  }
 private:
  Bytes buffer_;
};

struct Characteristic {
  UUID service, id;
  uint8_t properties;
  std::function<Bytes()> read;
  std::function<bool(const Bytes &)> write;
  bool reply_on_write{false};
  bool allow_unadvertised_read{false};
};
struct Session {
  std::vector<UUID> subscriptions;
  bool subscribed(const UUID &id) const {
    return std::find(subscriptions.begin(), subscriptions.end(), id) != subscriptions.end();
  }
};

class Protocol {
 public:
  std::vector<Characteristic> characteristics;
  Packet handle(Session &session, const Packet &request) {
    Packet reply{1, request.type, request.sequence, 0, {}};
    if (request.version != 1) { reply.status = 7; return reply; }
    if (request.status != 0) { reply.status = 2; return reply; }
    if (request.type == 1) {
      if (!request.payload.empty()) { reply.status = 2; return reply; }
      std::vector<UUID> services;
      for (const auto &c : characteristics)
        if (std::find(services.begin(), services.end(), c.service) == services.end()) services.push_back(c.service);
      for (const auto &service : services) append(reply.payload, service);
      return reply;
    }
    if (request.type == 7) {
      if (!request.payload.empty()) reply.status = 2;
      return reply;
    }
    if (request.type < 2 || request.type > 5) { reply.status = 1; return reply; }
    if (request.payload.size() < 16) { reply.status = 2; return reply; }
    UUID id;
    std::copy_n(request.payload.begin(), 16, id.begin());
    if (request.type == 2) {
      if (request.payload.size() != 16) { reply.status = 2; return reply; }
      append(reply.payload, id);
      for (const auto &c : characteristics) if (c.service == id) {
        append(reply.payload, c.id);
        reply.payload.push_back(c.properties);
      }
      if (reply.payload.size() == 16) { reply.status = 3; reply.payload.clear(); }
      return reply;
    }
    auto it = std::find_if(characteristics.begin(), characteristics.end(), [&](const auto &c) { return c.id == id; });
    if (it == characteristics.end()) { reply.status = 4; return reply; }
    auto &c = *it;
    if (request.type == 3) {
      if (request.payload.size() != 16) reply.status = 2;
      else if (!(c.properties & 1) && !c.allow_unadvertised_read) reply.status = 5;
      else { append(reply.payload, id); auto value = c.read(); reply.payload.insert(reply.payload.end(), value.begin(), value.end()); }
    } else if (request.type == 4) {
      if (request.payload.size() <= 16) reply.status = 2;
      else if (!(c.properties & 2) || !c.write) reply.status = 5;
      else if (!c.write(Bytes(request.payload.begin() + 16, request.payload.end()))) reply.status = 6;
      else {
        append(reply.payload, id);
        if (c.reply_on_write) {
          auto value = c.read();
          reply.payload.insert(reply.payload.end(), value.begin(), value.end());
        }
      }
    } else {
      if (request.payload.size() != 17 || request.payload[16] > 1) reply.status = 2;
      else if (!(c.properties & 12)) reply.status = 5;
      else {
        auto &subs = session.subscriptions;
        subs.erase(std::remove(subs.begin(), subs.end(), id), subs.end());
        if (request.payload[16]) subs.push_back(id);
        append(reply.payload, id);
      }
    }
    return reply;
  }
  static Packet notification(const UUID &id, const Bytes &value) {
    Packet packet{1, 6, 0, 0, {}};
    append(packet.payload, id);
    packet.payload.insert(packet.payload.end(), value.begin(), value.end());
    return packet;
  }
};
}  // namespace treadmill::dircon
