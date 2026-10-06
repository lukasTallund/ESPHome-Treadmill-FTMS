#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Wire units: TM speed = 0.01 km/h; incline = 0.1 controller level;
// distance = metres. HR = bpm. CAD = total steps/minute * 10.
typedef struct {
  uint32_t speed, distance;
  int32_t incline;
  uint8_t flags;
} tm_frame_t;
typedef struct { uint16_t device, value, sequence; } ant_sensor_frame_t;
// PWR: device, watts, crank cadence in RPM (255 = unavailable, as in ANT+), sequence.
typedef struct { uint16_t device, power, sequence; uint8_t cadence; } ant_power_frame_t;
#define BRIDGE_CADENCE_UNAVAILABLE 255
#define BRIDGE_POWER_MAX 4000
// CFG (ESP32 -> XIAO): which ANT roles to run and their device IDs, so one
// generic firmware serves every board. A receive ID of 0 pairs with any
// device of that type; a footpod ID of 0 is derived from the XIAO's chip ID.
typedef struct { uint8_t roles; uint16_t hr, cadence, power, footpod; } bridge_config_t;
#define BRIDGE_ROLE_HR 0x01
#define BRIDGE_ROLE_CADENCE 0x02
#define BRIDGE_ROLE_POWER 0x04
#define BRIDGE_ROLE_FOOTPOD 0x08

static inline bool bridge_number(const char **cursor, char delimiter, long minimum, long maximum, int base, long *out) {
  const char *start = *cursor;
  if (!*start || *start == ' ' || *start == '\t' || *start == '+') return false;
  char *end;
  long value = strtol(start, &end, base);
  if (end == start || *end != delimiter || value < minimum || value > maximum) return false;
  *cursor = end + 1;
  *out = value;
  return true;
}
static inline bool bridge_tm_parse(const char *line, tm_frame_t *frame) {
  if (strncmp(line, "[TM:", 4)) return false;
  const char *cursor = line + 4;
  long speed, incline, distance, flags;
  if (!bridge_number(&cursor, ':', 0, 99999, 10, &speed) ||
      !bridge_number(&cursor, ':', -999, 9999, 10, &incline) ||
      !bridge_number(&cursor, ':', 0, 99999, 10, &distance) ||
      !bridge_number(&cursor, ']', 0, 255, 16, &flags) || *cursor) return false;
  frame->speed = speed; frame->incline = incline; frame->distance = distance; frame->flags = flags;
  return true;
}
static inline bool bridge_sensor_parse(const char *line, const char *kind, ant_sensor_frame_t *frame) {
  size_t length = strlen(kind);
  if (line[0] != '[' || strncmp(line + 1, kind, length) || line[length + 1] != ':') return false;
  const char *cursor = line + length + 2;
  long device, value, sequence;
  if (!bridge_number(&cursor, ':', 1, 65535, 10, &device) ||
      !bridge_number(&cursor, ':', 0, 5100, 10, &value) ||
      !bridge_number(&cursor, ']', 0, 65535, 10, &sequence) || *cursor) return false;
  frame->device = device; frame->value = value; frame->sequence = sequence;
  return true;
}
static inline bool bridge_power_parse(const char *line, ant_power_frame_t *frame) {
  if (strncmp(line, "[PWR:", 5)) return false;
  const char *cursor = line + 5;
  long device, power, cadence, sequence;
  if (!bridge_number(&cursor, ':', 1, 65535, 10, &device) ||
      !bridge_number(&cursor, ':', 0, BRIDGE_POWER_MAX, 10, &power) ||
      !bridge_number(&cursor, ':', 0, 255, 10, &cadence) ||
      !bridge_number(&cursor, ']', 0, 65535, 10, &sequence) || *cursor) return false;
  frame->device = device; frame->power = power; frame->cadence = cadence; frame->sequence = sequence;
  return true;
}
static inline bool bridge_config_parse(const char *line, bridge_config_t *config) {
  if (strncmp(line, "[CFG:", 5)) return false;
  const char *cursor = line + 5;
  long roles, hr, cadence, power, footpod;
  if (!bridge_number(&cursor, ':', 0, 15, 16, &roles) ||
      !bridge_number(&cursor, ':', 0, 65535, 10, &hr) ||
      !bridge_number(&cursor, ':', 0, 65535, 10, &cadence) ||
      !bridge_number(&cursor, ':', 0, 65535, 10, &power) ||
      !bridge_number(&cursor, ']', 0, 65535, 10, &footpod) || *cursor) return false;
  config->roles = roles; config->hr = hr; config->cadence = cadence; config->power = power; config->footpod = footpod;
  return true;
}
static inline int bridge_config_format(const bridge_config_t *config, char *line, size_t size) {
  return snprintf(line, size, "[CFG:%02X:%u:%u:%u:%u]\n", config->roles, config->hr, config->cadence,
                  config->power, config->footpod);
}
