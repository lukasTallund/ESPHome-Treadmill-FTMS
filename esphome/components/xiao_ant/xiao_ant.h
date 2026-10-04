#pragma once
#include "frame.h"
#include "esphome/core/component.h"
#include "esphome/core/automation.h"

namespace esphome::xiao_ant {
class XiaoAnt : public Component {
 public:
  void setup() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }
  void loop() override;
  void accept_line(const std::string &line);
  void set_devices(uint16_t hr, uint16_t cadence) { hr_.device = hr; cadence_.device = cadence; }
  void set_timeout(uint32_t timeout) { timeout_ = timeout; }
  Trigger<float> *get_heart_rate_trigger() { return &heart_rate_trigger_; }
  Trigger<float> *get_cadence_trigger() { return &cadence_trigger_; }
 private:
  struct Stream { uint16_t device{0}, sequence{0}; uint32_t updated{0}; bool valid{false}, seen{false}; };
  bool update_(Stream &stream, const ant_sensor_frame_t &frame);
  Stream hr_, cadence_;
  Trigger<float> heart_rate_trigger_, cadence_trigger_;
  uint32_t timeout_{5000};
};
extern XiaoAnt *global_bridge;
extern float cadence_spm;
}  // namespace esphome::xiao_ant
