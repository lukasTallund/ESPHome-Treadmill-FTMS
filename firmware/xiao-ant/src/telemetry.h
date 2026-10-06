#pragma once
#include "frame.h"

typedef struct {
  tm_frame_t latest;
  uint32_t last_frame_ms, last_tick_ms, distance16, time_ms;
  uint64_t strides_scaled;
  uint16_t cadence16;
  bool received;
} bridge_state_t;

static inline bool bridge_stale(const bridge_state_t *state, uint32_t now) {
  return !state->received || (uint32_t)(now - state->last_frame_ms) > 2500;
}
static inline void bridge_update(bridge_state_t *state, const tm_frame_t *frame, uint32_t now) {
  // Keep ANT counters cumulative when ESPHome resets workout distance.
  if (frame->flags & 2) {
    uint32_t previous = state->received ? state->latest.distance : 0;
    uint32_t delta = frame->distance >= previous ? frame->distance - previous : frame->distance;
    state->distance16 += delta * 16;
  }
  state->latest = *frame;
  state->last_frame_ms = now;
  state->received = true;
}
static inline uint16_t bridge_speed256(const bridge_state_t *state, uint32_t now) {
  if (bridge_stale(state, now)) return 0;
  uint32_t speed = (state->latest.speed * 256U + 180U) / 360U;
  return speed > 4095 ? 4095 : speed;
}
static inline uint16_t bridge_cadence16(uint16_t total_spm10) {
  return (uint32_t)(total_spm10 * 16U + 10U) / 20U;
}
// ANT+ Bicycle Power, standard power-only page 0x10: event count, pedal
// balance, instantaneous cadence (0xFF = unavailable), accumulated and
// instantaneous power (LSB first).
typedef struct {
  uint16_t accumulated;
  uint8_t event;
  bool seen;
  uint32_t last_event_ms, last_report_ms;
} power_state_t;
typedef struct { uint16_t watts; uint8_t cadence; } power_report_t;
#define BRIDGE_COAST_MS 3000

static inline uint16_t bridge_power_clamp(uint32_t watts) {
  return watts > BRIDGE_POWER_MAX ? BRIDGE_POWER_MAX : (uint16_t)watts;
}
// Returns true when a report should go to ESP32. New events report the average
// power since the previous event, which stays correct across missed pages.
// Repeated pages mean no new pedal data; after BRIDGE_COAST_MS they report
// zero power and cadence once per second while the meter stays connected.
static inline bool bridge_power_page(power_state_t *state, const uint8_t page[8], uint32_t now, power_report_t *out) {
  if (page[0] != 0x10) return false;
  uint8_t event = page[1], cadence = page[3];
  uint16_t accumulated = page[4] | (uint16_t)(page[5] << 8);
  uint16_t instantaneous = page[6] | (uint16_t)(page[7] << 8);
  if (!state->seen || (uint8_t)(event - state->event)) {
    uint8_t events = (uint8_t)(event - state->event);
    uint32_t watts = !state->seen ? instantaneous
        : ((uint32_t)(uint16_t)(accumulated - state->accumulated) + events / 2) / events;
    state->seen = true;
    state->event = event;
    state->accumulated = accumulated;
    state->last_event_ms = state->last_report_ms = now;
    out->watts = bridge_power_clamp(watts);
    out->cadence = cadence;
    return true;
  }
  if (now - state->last_event_ms >= BRIDGE_COAST_MS && now - state->last_report_ms >= 1000) {
    state->last_report_ms = now;
    out->watts = 0;
    out->cadence = 0;
    return true;
  }
  return false;
}

static inline void bridge_tick(bridge_state_t *state, uint32_t now) {
  uint32_t elapsed = now - state->last_tick_ms;
  state->last_tick_ms = now;
  if (!bridge_stale(state, now) && state->latest.speed > 0) {
    state->time_ms += elapsed;
    state->strides_scaled += (uint64_t)state->cadence16 * elapsed;
  }
}
