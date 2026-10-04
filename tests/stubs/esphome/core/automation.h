#pragma once
#include <functional>
#include <vector>
namespace esphome {
template<typename... Args> class Trigger {
 public:
  void add_callback(std::function<void(Args...)> callback) { callbacks_.push_back(callback); }
  void trigger(Args... args) { for (auto &callback : callbacks_) callback(args...); }
 private:
  std::vector<std::function<void(Args...)>> callbacks_;
};
}
