#pragma once
#include <cstdint>
#include <string>
namespace esphome {
extern uint32_t test_clock_ms;
inline uint32_t millis() { return test_clock_ms; }
namespace setup_priority { constexpr float AFTER_WIFI = 200; }
class Component {
 public:
  virtual ~Component() = default;
  virtual void setup() {}
  virtual void loop() {}
  virtual void dump_config() {}
  virtual float get_setup_priority() const { return 600; }
};
}
