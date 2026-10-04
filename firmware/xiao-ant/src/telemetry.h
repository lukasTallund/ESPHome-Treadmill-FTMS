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
static inline void bridge_tick(bridge_state_t *state, uint32_t now) {
  uint32_t elapsed = now - state->last_tick_ms;
  state->last_tick_ms = now;
  if (!bridge_stale(state, now) && state->latest.speed > 0) {
    state->time_ms += elapsed;
    state->strides_scaled += (uint64_t)state->cadence16 * elapsed;
  }
}
