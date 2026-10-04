#pragma once
#include <functional>
#include <vector>
namespace esphome::sensor {
class Sensor {
 public:
  void add_on_state_callback(std::function<void(float)> callback) { callbacks_.push_back(callback); }
  void publish_state(float value) { for (auto &callback : callbacks_) callback(value); }
 private:
  std::vector<std::function<void(float)>> callbacks_;
};
}
