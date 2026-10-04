#pragma once
#include <stdbool.h>
#include <stdint.h>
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
