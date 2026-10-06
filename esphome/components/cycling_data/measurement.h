#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

namespace esphome::cycling_data {
using Bytes = std::vector<uint8_t>;
inline uint16_t le16(const Bytes &data, size_t offset) { return data[offset] | (uint16_t(data[offset + 1]) << 8); }
struct Measurement {
  int16_t power{0};
  bool has_crank{false};
  uint16_t revolutions{0}, event_time{0};
};

// Bluetooth GATT Specification Supplement, Cycling Power Measurement (2A63).
inline bool parse_measurement(const Bytes &data, Measurement &out) {
  if (data.size() < 4) return false;
  uint16_t flags = le16(data, 0);
  if (flags & 0xe000) return false;
  size_t size = 4;
  if (flags & 1) size += 1;
  if (flags & 4) size += 2;
  if (flags & 16) size += 6;
  size_t crank_offset = size;
  if (flags & 32) size += 4;
  if (flags & 64) size += 4;
  if (flags & 128) size += 4;
  if (flags & 256) size += 3;
  if (flags & 512) size += 2;
  if (flags & 1024) size += 2;
  if (flags & 2048) size += 2;
  if (data.size() != size) return false;
  out = {};
  out.power = static_cast<int16_t>(le16(data, 2));
  out.has_crank = flags & 32;
  if (out.has_crank) {
    out.revolutions = le16(data, crank_offset);
    out.event_time = le16(data, crank_offset + 2);
  }
  return true;
}

class CyclingState {
 public:
  bool accept(const Bytes &data, uint32_t now) {
    Measurement sample;
    if (!parse_measurement(data, sample)) return false;
    if (!fresh(now)) have_crank_ = false;
    power_ = sample.power;
    valid_ = true;
    updated_ = now;
    if (sample.has_crank) {
      if (have_crank_) {
        uint16_t revolutions = sample.revolutions - crank_revolutions_;
        uint16_t ticks = sample.event_time - crank_time_;
        if (revolutions != 0 || ticks != 0) {
          float rpm = ticks ? revolutions * 61440.0f / ticks : NAN;
          cadence_ = std::isfinite(rpm) && rpm <= 300 ? rpm : NAN;
          if (std::isfinite(cadence_)) {
            output_revolutions_ += revolutions;
            output_time_ += ticks;
          }
          crank_updated_ = now;
        }
      } else {
        cadence_ = NAN;
        crank_updated_ = now;
        if (!output_initialized_) {
          output_revolutions_ = sample.revolutions;
          output_time_ = sample.event_time;
          output_initialized_ = true;
        }
      }
      have_crank_ = true;
      crank_revolutions_ = sample.revolutions;
      crank_time_ = sample.event_time;
      crank_received_ = now;
    }
    return true;
  }
  void disconnect() { valid_ = false; have_crank_ = false; cadence_ = NAN; }
  bool fresh(uint32_t now) const { return valid_ && now - updated_ <= 5000; }
  float power(uint32_t now) const { return fresh(now) ? power_ : NAN; }
  float cadence(uint32_t now) const {
    if (!fresh(now) || !have_crank_ || now - crank_received_ > 5000) return NAN;
    return now - crank_updated_ > 2500 ? 0 : cadence_;
  }
  Bytes power_measurement(uint32_t now) const {
    bool crank = fresh(now) && have_crank_ && now - crank_received_ <= 5000;
    auto raw = static_cast<uint16_t>(fresh(now) ? power_ : 0);
    Bytes value{static_cast<uint8_t>(crank ? 32 : 0), 0, static_cast<uint8_t>(raw), static_cast<uint8_t>(raw >> 8)};
    if (crank) append_crank_(value);
    return value;
  }
  Bytes cadence_measurement() const {
    // Freeze counters when stopped/disconnected; collectors then report zero RPM.
    Bytes value{2};
    append_crank_(value);
    return value;
  }
  Bytes indoor_bike_measurement(uint32_t now, uint8_t heart_rate) const {
    auto rpm = cadence(now);
    auto cadence2 = static_cast<uint16_t>(std::isfinite(rpm) ? std::round(rpm * 2) : 0);
    auto watts = static_cast<uint16_t>(fresh(now) ? power_ : 0);
    // Indoor Bike Data: cadence (0.5 RPM), signed watts and HR; speed unavailable (zero).
    return {0x44, 0x02, 0, 0, static_cast<uint8_t>(cadence2), static_cast<uint8_t>(cadence2 >> 8),
            static_cast<uint8_t>(watts), static_cast<uint8_t>(watts >> 8), heart_rate};
  }
 private:
  void append_crank_(Bytes &value) const {
    value.insert(value.end(), {static_cast<uint8_t>(output_revolutions_), static_cast<uint8_t>(output_revolutions_ >> 8),
                              static_cast<uint8_t>(output_time_), static_cast<uint8_t>(output_time_ >> 8)});
  }
  int16_t power_{0};
  uint16_t crank_revolutions_{0}, crank_time_{0};
  uint16_t output_revolutions_{0}, output_time_{0};
  bool output_initialized_{false};
  bool valid_{false}, have_crank_{false};
  float cadence_{NAN};
  uint32_t updated_{0}, crank_updated_{0}, crank_received_{0};
};
}  // namespace esphome::cycling_data
