#pragma once
#include <string>
namespace esphome::uart {
class UARTComponent {
 public:
  void write_str(const char *str) { written += str; }
  std::string written;
};
}
