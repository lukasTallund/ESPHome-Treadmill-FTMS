#pragma once
#include "protocol.h"
#include <deque>

namespace treadmill::dircon {
// Zwift Ride controller (service FC82) on the DirCon device, so local buttons
// can steer and pick turns at intersections. Unencrypted mode: Zwift writes
// "RideOn" to the sync RX characteristic and continues in plain text when the
// device answers a bare "RideOn". Button states go out as controller
// notifications (opcode 0x23) with an active-low button map.
// Protocol as used by BikeControl (github.com/jonasbark/swiftcontrol).
class ZwiftRideController {
 public:
  enum Button : uint32_t {
    LEFT = 0x1, UP = 0x2, RIGHT = 0x4, DOWN = 0x8,
    A = 0x10, B = 0x20, Y = 0x40, Z = 0x80,
    SHIFT_UP_LEFT = 0x100, SHIFT_DOWN_LEFT = 0x200, SHIFT_UP_RIGHT = 0x1000, SHIFT_DOWN_RIGHT = 0x2000,
  };
  static constexpr uint32_t PRESS_MS = 150, KEEPALIVE_MS = 5000;
  enum Opcode : uint8_t { GET = 0x00, GET_RESPONSE = 0x3c, STATUS_RESPONSE = 0x3e, SET = 0x3f, SET_RESPONSE = 0x40,
                          LOG_LEVEL_SET = 0x41 };
  static constexpr uint32_t NOT_SUPPORTED = 5;
  // The D-pad, A/B/Y/Z and all four shift buttons. Zwift shifts down
  // (easier) on SHIFT_UP_LEFT, the left shifter, and up on SHIFT_UP_RIGHT;
  // the *_DOWN_* bits are the shifters' second buttons.
  static constexpr uint32_t ALL_BUTTONS = 0x33ff;

  static UUID service() { return uuid(0xfc82); }
  static UUID async_tx() { return uuid("00000002-19ca-4651-86e5-fa29dcdd09d1"); }
  static UUID sync_rx() { return uuid("00000003-19ca-4651-86e5-fa29dcdd09d1"); }
  static UUID sync_tx() { return uuid("00000004-19ca-4651-86e5-fa29dcdd09d1"); }

  struct Notification { UUID id; Bytes value; };
  std::function<void(const Bytes &)> on_write;  // every write from Zwift, for logging
  std::function<void(float ratio)> on_gear_ratio;  // Zwift's virtual gear changed

  void install(Protocol &protocol) {
    auto &out = protocol.characteristics;
    out.push_back({service(), sync_rx(), 2, [] { return Bytes{}; }, [this](const Bytes &data) { return write(data); }});
    out.push_back({service(), async_tx(), 4, [this] { return buttons_(0); }, {}});
    out.push_back({service(), sync_tx(), 4, [] { return Bytes{}; }, {}});
  }

  bool write(const Bytes &data) {
    if (on_write) on_write(data);
    static const Bytes ride_on{'R', 'i', 'd', 'e', 'O', 'n'};
    if (data.size() >= ride_on.size() && std::equal(ride_on.begin(), ride_on.end(), data.begin())) {
      outbox_.push_back({sync_tx(), ride_on});
      connected_ = true;
      return true;
    }
    if (data.empty()) return true;
    switch (data[0]) {
      case GET: {  // {1: data object id}
        uint32_t object = field_(data, 1);
        if (object == 0) reply_(device_info_());  // a Zwift Click: a controller, no trainer
        else if (object == 16) reply_(get_response_(object, {0x08, 0x00}));  // client/server config
        else if (object == 1024) reply_(get_response_(object, varint_field_(1, ALL_BUTTONS)));  // input config
        else if (object == 771) reply_(get_response_(object, {0x08, 0x00, 0x10, 0x64, 0x18, 0x00, 0x20, 0x00}));  // battery 100 %
        else reply_(status_(GET, NOT_SUPPORTED));
        break;
      }
      case SET: {  // {1: options, 2: message id, 4: trainer simulation, ...}: acknowledged
        // Virtual shifting: the simulation's virtual gear ratio (field 7,
        // x10000) is Zwift's current gear. Grade and ERG come through FTMS.
        Bytes simulation;
        uint32_t ratio;
        if (bytes_field_(data, 1, 4, simulation) && varint_field_in_(simulation, 0, 7, ratio) && ratio > 0) {
          gear_ratio_ = ratio;
          if (on_gear_ratio) on_gear_ratio(ratio / 10000.0f);
        }
        Bytes out{SET_RESPONSE, 0x08, 0x00};
        auto id = varint_field_(2, field_(data, 2));
        out.insert(out.end(), id.begin(), id.end());
        reply_(out);
        break;
      }
      case LOG_LEVEL_SET: reply_(status_(LOG_LEVEL_SET, 0)); break;
      default: break;
    }
    return true;
  }
  bool connected() const { return connected_; }
  // Zwift drives virtual shifting: it has sent a gear ratio this connection.
  bool shifting() const { return connected_ && gear_ratio_ > 0; }
  void disconnect() { connected_ = false; pressed_ = 0; gear_ratio_ = 0; outbox_.clear(); queue_.clear(); }

  // Short presses, queued: each button goes down for PRESS_MS with a PRESS_MS
  // gap before the next (a turn is a direction followed by A).
  void press(uint32_t button, uint32_t now) {
    if (!connected_) return;
    if (queue_.size() < 8) queue_.push_back(button);
    update(now);
  }
  void update(uint32_t now) {
    if (!connected_) return;
    if (pressed_ && static_cast<int32_t>(now - next_at_) >= 0) {
      pressed_ = 0;
      next_at_ = now + PRESS_MS;
      outbox_.push_back({async_tx(), buttons_(0)});
    }
    if (!pressed_ && !queue_.empty() && static_cast<int32_t>(now - next_at_) >= 0) {
      pressed_ = queue_.front();
      queue_.pop_front();
      next_at_ = now + PRESS_MS;
      outbox_.push_back({async_tx(), buttons_(pressed_)});
    }
    if (now - keepalive_ms_ >= KEEPALIVE_MS) {
      keepalive_ms_ = now;
      if (!pressed_) outbox_.push_back({sync_tx(), buttons_(0)});
    }
  }
  bool next(Notification &notification) {
    if (outbox_.empty()) return false;
    notification = std::move(outbox_.front());
    outbox_.pop_front();
    return true;
  }

  // Minimal protobuf helpers for the requests above.
  static void varint_(Bytes &out, uint32_t value) {
    while (value >= 0x80) {
      out.push_back(static_cast<uint8_t>(value | 0x80));
      value >>= 7;
    }
    out.push_back(static_cast<uint8_t>(value));
  }
  static Bytes varint_field_(uint8_t field, uint32_t value) {
    Bytes out{static_cast<uint8_t>(field << 3)};
    varint_(out, value);
    return out;
  }
  // Fields of a protobuf message starting at `start` (1 = after the opcode).
  static bool read_varint_(const Bytes &data, size_t &i, uint32_t &value) {
    value = 0;
    for (int shift = 0; i < data.size() && shift < 35; shift += 7) {
      uint8_t byte = data[i++];
      value |= static_cast<uint32_t>(byte & 0x7f) << shift;
      if (!(byte & 0x80)) return true;
    }
    return false;
  }
  // Finds field `wanted`; on return `i` points at its value.
  static bool find_(const Bytes &data, size_t start, uint8_t wanted, uint8_t type, size_t &i) {
    i = start;
    uint32_t key, value;
    while (i < data.size() && read_varint_(data, i, key)) {
      if ((key >> 3) == wanted && (key & 7) == type) return true;
      if ((key & 7) == 0) {
        if (!read_varint_(data, i, value)) return false;
      } else if ((key & 7) == 2) {
        if (!read_varint_(data, i, value) || i + value > data.size()) return false;
        i += value;
      } else {
        return false;
      }
    }
    return false;
  }
  static bool varint_field_in_(const Bytes &data, size_t start, uint8_t wanted, uint32_t &value) {
    size_t i;
    return find_(data, start, wanted, 0, i) && read_varint_(data, i, value);
  }
  static bool bytes_field_(const Bytes &data, size_t start, uint8_t wanted, Bytes &out) {
    size_t i;
    uint32_t length;
    if (!find_(data, start, wanted, 2, i) || !read_varint_(data, i, length) || i + length > data.size()) return false;
    out.assign(data.begin() + i, data.begin() + i + length);
    return true;
  }
  // A varint field of the message following the opcode; 0 when absent.
  static uint32_t field_(const Bytes &data, uint8_t wanted) {
    uint32_t value;
    return varint_field_in_(data, 1, wanted, value) ? value : 0;
  }
  static Bytes get_response_(uint32_t object, const Bytes &payload) {
    Bytes out{GET_RESPONSE};
    auto id = varint_field_(1, object);
    out.insert(out.end(), id.begin(), id.end());
    out.push_back(0x12);
    out.push_back(static_cast<uint8_t>(payload.size()));
    out.insert(out.end(), payload.begin(), payload.end());
    return out;
  }
  static Bytes status_(uint8_t command, uint32_t status) {
    Bytes out{STATUS_RESPONSE};
    auto a = varint_field_(1, command), b = varint_field_(2, status);
    out.insert(out.end(), a.begin(), a.end());
    out.insert(out.end(), b.begin(), b.end());
    return out;
  }
  void reply_(const Bytes &value) { outbox_.push_back({sync_tx(), value}); }
  static Bytes device_info_() {
    static const char hex[] =
        "3C080012460A440883041204000001011A0B5A7769667420436C69636B320F30422D3538443135414242343336333A03422E30"
        "4204080210014801500B5A0C353844313541424234333633";
    Bytes out;
    for (size_t i = 0; hex[i] && hex[i + 1]; i += 2) {
      auto nibble = [](char c) { return c <= '9' ? c - '0' : c - 'A' + 10; };
      out.push_back(static_cast<uint8_t>(nibble(hex[i]) << 4 | nibble(hex[i + 1])));
    }
    return out;
  }
  // Controller notification: {1: button map} with pressed buttons as 0 bits.
  static Bytes buttons_(uint32_t pressed) {
    Bytes out{0x23, 0x08};
    varint_(out, ~pressed);
    return out;
  }

 private:
  bool connected_{false};
  uint32_t pressed_{0}, next_at_{0}, keepalive_ms_{0}, gear_ratio_{0};
  std::deque<Notification> outbox_;
  std::deque<uint32_t> queue_;
};
}  // namespace treadmill::dircon
