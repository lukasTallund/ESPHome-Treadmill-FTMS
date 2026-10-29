#include "esphome/components/bike_controller/bc2.h"
#include <cassert>
#include <initializer_list>
#include <iostream>
#include <vector>

using esphome::bike_controller::Bc2Decoder;

static std::vector<uint8_t> frame(uint8_t plus, uint8_t minus, uint8_t count_plus, uint8_t count_minus) {
  std::vector<uint8_t> f{0xfe, 0xef, 0xff, 0xee, 0x02, 0x06, plus, minus, count_plus, count_minus, 0x64, 0, 0, 0};
  uint8_t sum = 0;
  for (size_t i = 5; i < 12; ++i) sum += f[i];
  f[13] = sum;
  return f;
}

int main() {
  Bc2Decoder d;
  // Captured frames (BC2 49886): first frame after connecting, then + clicks.
  std::vector<uint8_t> captured{0xfe, 0xef, 0xff, 0xee, 0x02, 0x06, 0x01, 0x03, 0x07, 0x06, 0x64, 0x00, 0x00, 0x7b};
  assert(d.decode(captured.data(), captured.size()) && d.clicks(0) == 0 && d.battery() == 100);
  auto f = frame(3, 3, 8, 6);
  assert(d.decode(f.data(), f.size()) && d.clicks(0) == 1 && d.clicks(1) == 0);
  // Press and release merged into one frame.
  f = frame(3, 3, 10, 6);
  assert(d.decode(f.data(), f.size()) && d.clicks(0) == 1);
  // Two clicks merged, and - pressed then released separately.
  f = frame(3, 1, 14, 7);
  assert(d.decode(f.data(), f.size()) && d.clicks(0) == 2 && d.clicks(1) == 0);
  f = frame(3, 3, 14, 8);
  assert(d.decode(f.data(), f.size()) && d.clicks(0) == 0 && d.clicks(1) == 1);
  // Long press: pressed, held, released; only the long event.
  f = frame(1, 3, 15, 8);
  assert(d.decode(f.data(), f.size()) && d.clicks(0) == 0 && !d.long_press(0));
  f = frame(2, 3, 16, 8);
  assert(d.decode(f.data(), f.size()) && d.long_press(0) && d.clicks(0) == 0);
  f = frame(3, 3, 17, 8);
  assert(d.decode(f.data(), f.size()) && !d.long_press(0) && d.clicks(0) == 0);
  // A click completed before a new press.
  f = frame(1, 3, 20, 8);
  assert(d.decode(f.data(), f.size()) && d.clicks(0) == 1);
  // Captured with the flag byte set, which is not part of the sum.
  Bc2Decoder flagged;
  std::vector<uint8_t> a{0xfe, 0xef, 0xff, 0xee, 0x02, 0x06, 0x01, 0x03, 0xf3, 0x5e, 0x64, 0x00, 0x01, 0xbf};
  std::vector<uint8_t> b{0xfe, 0xef, 0xff, 0xee, 0x02, 0x06, 0x03, 0x03, 0xf4, 0x5e, 0x64, 0x00, 0x01, 0xc2};
  assert(flagged.decode(a.data(), a.size()) && flagged.decode(b.data(), b.size()) && flagged.clicks(0) == 1);
  // Counter wrap-around.
  Bc2Decoder w;
  f = frame(3, 0, 0xff, 0);
  w.decode(f.data(), f.size());
  f = frame(3, 0, 0x01, 0);
  assert(w.decode(f.data(), f.size()) && w.clicks(0) == 1);
  // The unit reconnects with fresh counters: no burst of clicks, then normal.
  Bc2Decoder r;
  f = frame(3, 3, 0x80, 0x60);
  r.decode(f.data(), f.size());
  f = frame(1, 3, 1, 0);  // counters restarted at 0: -0x60 would be 160 changes
  assert(r.decode(f.data(), f.size()) && r.clicks(0) == 0 && r.clicks(1) == 0);
  f = frame(3, 3, 2, 0);
  assert(r.decode(f.data(), f.size()) && r.clicks(0) == 1 && r.clicks(1) == 0);
  // reset() forgets the old counters.
  r.reset();
  f = frame(3, 1, 7, 9);
  assert(r.decode(f.data(), f.size()) && r.clicks(0) == 0 && r.clicks(1) == 0);
  // Rejected: bad checksum, wrong length.
  f = frame(3, 3, 21, 8);
  f[13] ^= 1;
  assert(!d.decode(f.data(), f.size()) && d.clicks(0) == 0);
  assert(!d.decode(f.data(), 13));
  std::cout << "bc2_test passed\n";
  return 0;
}
