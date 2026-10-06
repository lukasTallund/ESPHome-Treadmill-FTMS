#include "esphome/components/tmc2209/protocol.h"
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

using namespace esphome::tmc2209;

int main() {
  // Read request for GCONF at node 0, as commonly quoted: 05 00 00 48.
  assert((read_datagram(0, GCONF) == std::array<uint8_t, 4>{0x05, 0x00, 0x00, 0x48}));
  auto write = write_datagram(0, GCONF, 0x1C0);
  assert((write == std::array<uint8_t, 8>{0x05, 0x00, 0x80, 0x00, 0x00, 0x01, 0xC0, crc8(write.data(), 7)}));
  assert(read_datagram(3, IFCNT)[1] == 3);

  // Reply after the single-wire echo of the request; corrupted replies are rejected.
  auto request = read_datagram(0, IFCNT);
  std::vector<uint8_t> rx(request.begin(), request.end());
  std::array<uint8_t, 8> reply{0x05, 0xFF, IFCNT, 0x00, 0x00, 0x00, 0x2A, 0};
  reply[7] = crc8(reply.data(), 7);
  rx.insert(rx.end(), reply.begin(), reply.end());
  uint32_t value = 0;
  assert(parse_reply(rx.data(), rx.size(), IFCNT, value) && value == 42);
  assert(!parse_reply(rx.data(), rx.size(), GCONF, value));
  rx.back() ^= 1;
  assert(!parse_reply(rx.data(), rx.size(), IFCNT, value));
  assert(!parse_reply(rx.data(), 7, IFCNT, value));

  // Current scaling matches the datasheet formula (and TMCStepper).
  auto scale = current_scale(0.8f, 0.11f);  // CS would be 13 in the normal range: use the sensitive one.
  assert(scale.vsense && scale.cs == 25 && std::fabs(current_amps(25, true, 0.11f) - 0.796f) < 0.002f);
  auto high = current_scale(1.2f, 0.11f);
  assert(!high.vsense && high.cs == 20 && std::fabs(current_amps(20, false, 0.11f) - 1.160f) < 0.002f);
  assert(current_scale(0.3f, 0.11f).vsense && current_scale(0.3f, 0.11f).cs == 8);
  assert(current_scale(5.0f, 0.11f).cs == 31 && current_scale(0.0f, 0.11f).cs == 0);
  assert(current_amps(scale.cs, scale.vsense, 0.11f) <= 0.8f);  // Rounds down, never above the request.

  // Register values.
  assert(gconf(false) == 0x1C0 && gconf(true) == 0x1C8);  // pdn_disable, mstep_reg_select, multistep_filt (+shaft)
  assert(chopconf(256, false) == 0x10000053 && chopconf(16, false) == 0x14000053 && chopconf(1, true) == 0x18020053);
  assert(ihold_irun(8, 17) == 0x61108);
  assert(tcoolthrs(400) == 30000 && tcoolthrs(0) == 0 && tcoolthrs(1) == 0xFFFFF);
  assert(tpwmthrs(true, 6000) == 0 && tpwmthrs(false, 6000) == 2000);
  assert(coolconf(false) == 0 && coolconf(true) == 0x205);
  assert(valid_microsteps(16) && !valid_microsteps(12) && !valid_microsteps(0));

  auto status = driver_status(0x80000000u | 17u << 16);
  assert(status.standstill && status.current_scale == 17 && !driver_fault(status));
  assert(driver_fault(driver_status(2)) && driver_fault(driver_status(0x04)) && !driver_fault(driver_status(1)));
  assert(driver_status(0xC0).open_load);
  std::cout << "tmc2209_test passed\n";
}
