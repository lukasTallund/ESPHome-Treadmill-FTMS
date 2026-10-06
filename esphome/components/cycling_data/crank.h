#pragma once

#include "measurement.h"

namespace esphome::cycling_data {
// Builds standard Cycling Power Measurement packets (2A63) from instantaneous
// power and cadence, e.g. ANT+ Bicycle Power page 0x10, which carries no crank
// event counters. Revolutions are integrated from cadence; each whole
// revolution gets an interpolated 1/1024 s event time so receivers recover the
// same RPM. Without valid cadence the counters freeze, which receivers report
// as zero cadence.
class CrankSynthesizer {
 public:
  Bytes measurement(int16_t power, float rpm, uint32_t now) {
    bool turning = std::isfinite(rpm) && rpm > 0;
    if (turning && started_) {
      fraction_ += rpm * static_cast<float>(now - updated_) / 60000.0f;
      if (fraction_ >= 1.0f) {
        auto whole = static_cast<uint16_t>(fraction_);
        fraction_ -= whole;
        revolutions_ += whole;
        // The latest whole revolution happened 'fraction_' revolutions ago.
        auto ago_ticks = static_cast<uint32_t>(fraction_ * 61440.0f / rpm);
        event_time_ = static_cast<uint16_t>(ticks_(now) - ago_ticks);
      }
    }
    // The first crank data starts as if a revolution just completed, so the
    // first real revolution yields a plausible interval.
    if (turning && !has_crank_) event_time_ = static_cast<uint16_t>(ticks_(now));
    if (turning) has_crank_ = true;
    started_ = true;
    updated_ = now;
    auto raw = static_cast<uint16_t>(power);
    Bytes value{static_cast<uint8_t>(has_crank_ ? 32 : 0), 0, static_cast<uint8_t>(raw), static_cast<uint8_t>(raw >> 8)};
    if (has_crank_)
      value.insert(value.end(), {static_cast<uint8_t>(revolutions_), static_cast<uint8_t>(revolutions_ >> 8),
                                 static_cast<uint8_t>(event_time_), static_cast<uint8_t>(event_time_ >> 8)});
    return value;
  }
  // A new source session restarts integration without moving counters back.
  void restart() { started_ = false; fraction_ = 0; }

 private:
  static uint64_t ticks_(uint32_t now) { return static_cast<uint64_t>(now) * 1024 / 1000; }
  float fraction_{0};
  uint16_t revolutions_{0}, event_time_{0};
  uint32_t updated_{0};
  bool started_{false}, has_crank_{false};
};
}  // namespace esphome::cycling_data
