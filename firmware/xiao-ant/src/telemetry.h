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

// ANT+ heart rate data page 7 (battery status): byte 1 is the battery level
// in percent, 0xFF when the strap does not report it. The page number is the
// low seven bits of byte 0 (bit 7 toggles with each heartbeat).
static inline bool bridge_hr_battery(const uint8_t page[8], uint8_t *percent) {
  if ((page[0] & 0x7F) != 7 || page[1] > 100) return false;
  *percent = page[1];
  return true;
}

// Extended data after a received payload (S212 lib config with device ID and
// RSSI): a flag byte, then the device ID field (number LSB, number MSB, type,
// transmission type) and the RSSI field (type, dBm value, threshold).
typedef struct {
  bool has_id, has_rssi;
  uint16_t device;
  uint8_t type, transmission;
  int8_t rssi;
} bridge_ext_t;
#define BRIDGE_EXT_DEVICE_ID 0x80
#define BRIDGE_EXT_RSSI 0x40
static inline bridge_ext_t bridge_ext_parse(uint8_t flags, const uint8_t *ext) {
  bridge_ext_t out = {false, false, 0, 0, 0, 0};
  if (flags & BRIDGE_EXT_DEVICE_ID) {
    out.has_id = true;
    out.device = ext[0] | (uint16_t)(ext[1] << 8);
    out.type = ext[2];
    out.transmission = ext[3];
    ext += 4;
  }
  if ((flags & BRIDGE_EXT_RSSI) && ext[0] == 0x20) {
    out.has_rssi = true;
    out.rssi = (int8_t)ext[1];
  }
  return out;
}

// Scan reports are limited to one per device every BRIDGE_SCAN_REPEAT_MS so a
// busy channel cannot flood the UART; the oldest entry is replaced when full.
#define BRIDGE_SCAN_SLOTS 16
#define BRIDGE_SCAN_REPEAT_MS 2000
typedef struct {
  uint16_t device[BRIDGE_SCAN_SLOTS];
  uint8_t type[BRIDGE_SCAN_SLOTS];
  uint32_t reported_ms[BRIDGE_SCAN_SLOTS];
  bool used[BRIDGE_SCAN_SLOTS];
} scan_table_t;
static inline bool bridge_scan_should_report(scan_table_t *table, uint16_t device, uint8_t type, uint32_t now) {
  int match = -1, free_slot = -1, oldest = -1;
  for (int i = 0; i < BRIDGE_SCAN_SLOTS; ++i) {
    if (!table->used[i]) {
      if (free_slot < 0) free_slot = i;
    } else if (table->device[i] == device && table->type[i] == type) {
      match = i;
      break;
    } else if (oldest < 0 || now - table->reported_ms[i] > now - table->reported_ms[oldest]) {
      oldest = i;
    }
  }
  if (match >= 0) {
    if (now - table->reported_ms[match] < BRIDGE_SCAN_REPEAT_MS) return false;
    table->reported_ms[match] = now;
    return true;
  }
  int slot = free_slot >= 0 ? free_slot : oldest;
  table->used[slot] = true;
  table->device[slot] = device;
  table->type[slot] = type;
  table->reported_ms[slot] = now;
  return true;
}

static inline void bridge_tick(bridge_state_t *state, uint32_t now) {
  uint32_t elapsed = now - state->last_tick_ms;
  state->last_tick_ms = now;
  if (!bridge_stale(state, now) && state->latest.speed > 0) {
    state->time_ms += elapsed;
    state->strides_scaled += (uint64_t)state->cadence16 * elapsed;
  }
}
