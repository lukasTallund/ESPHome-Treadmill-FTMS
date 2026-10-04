#include "xiao_ant.h"
#include <cmath>

namespace esphome::xiao_ant {
XiaoAnt *global_bridge = nullptr;
float cadence_spm = NAN;
void XiaoAnt::setup() {
  global_bridge = this;
  heart_rate_trigger_.trigger(NAN);
  cadence_trigger_.trigger(NAN);
}
bool XiaoAnt::update_(Stream &stream, const ant_sensor_frame_t &frame) {
  if (stream.device == 0 || frame.device != stream.device) return false;
  uint16_t advance = frame.sequence - stream.sequence;
  if (stream.seen && (advance == 0 || advance > 32767)) return false;
  stream.sequence = frame.sequence;
  stream.updated = millis();
  stream.valid = true;
  stream.seen = true;
  return true;
}
void XiaoAnt::accept_line(const std::string &line) {
  if (line.rfind("[ANT BOOT", 0) == 0) {
    hr_.valid = cadence_.valid = hr_.seen = cadence_.seen = false;
    cadence_spm = NAN;
    heart_rate_trigger_.trigger(NAN);
    cadence_trigger_.trigger(NAN);
    return;
  }
  ant_sensor_frame_t frame;
  if (bridge_sensor_parse(line.c_str(), "HR", &frame) && frame.value > 0 && frame.value <= 255 && update_(hr_, frame))
    heart_rate_trigger_.trigger(frame.value);
  else if (bridge_sensor_parse(line.c_str(), "CAD", &frame) && update_(cadence_, frame)) {
    cadence_spm = frame.value / 10.0f;
    cadence_trigger_.trigger(cadence_spm);
  }
}
void XiaoAnt::loop() {
  if (hr_.valid && millis() - hr_.updated > timeout_) {
    hr_.valid = false;
    heart_rate_trigger_.trigger(NAN);
  }
  if (cadence_.valid && millis() - cadence_.updated > timeout_) {
    cadence_.valid = false;
    cadence_spm = NAN;
    cadence_trigger_.trigger(NAN);
  }
}
}  // namespace esphome::xiao_ant
