#pragma once
#include <cstddef>
#include <cstdint>

namespace esphome::bike_controller {
// CYCPLUS BC2 shifter: two buttons (+ and -), notifications on the Nordic UART
// TX characteristic (6e400003-...), no pairing or unlock. Frame (14 bytes):
//   fe ef ff ee 02 06 | state+ state- | count+ count- | battery 00 | flag | sum
// The sum covers bytes 5-11; the flag byte toggled when count+ wrapped.
// State: 0 not pressed since start, 1 pressed, 2 held (long press), 3
// released. Each counter advances once per state change. The unit reports
// about twice a second, so a whole click can arrive in one frame; the
// counters recover clicks whose frames were merged or lost.
class Bc2Decoder {
 public:
  enum Event : uint8_t { NONE = 0, CLICK = 1, LONG = 2 };
  static constexpr size_t FRAME = 14;
  // More state changes than this between two frames (about half a second)
  // cannot be presses: the unit restarted its counters, e.g. after it slept
  // and reconnected. The counters resynchronise without events.
  static constexpr uint8_t MAX_CHANGES = 16;

  // Call on every (re)connection: the unit's counters start over.
  void reset() { *this = Bc2Decoder(); }

  // Returns false for a frame that is not a valid BC2 button frame.
  bool decode(const uint8_t *data, size_t size) {
    clicks_[0] = clicks_[1] = 0;
    long_[0] = long_[1] = false;
    static const uint8_t header[] = {0xfe, 0xef, 0xff, 0xee, 0x02, 0x06};
    if (size != FRAME) return false;
    for (size_t i = 0; i < sizeof(header); ++i) if (data[i] != header[i]) return false;
    uint8_t sum = 0;
    for (size_t i = 5; i < FRAME - 2; ++i) sum += data[i];
    if (sum != data[FRAME - 1]) return false;
    battery_ = data[10];
    for (int b = 0; b < 2; ++b) button_(b, data[6 + b], data[8 + b]);
    seen_ = true;
    return true;
  }
  // Since the last frame: completed short clicks and whether a long press
  // started, per button (0 = +, 1 = -). A long press is not also a click.
  int clicks(int button) const { return clicks_[button]; }
  bool long_press(int button) const { return long_[button]; }
  int battery() const { return battery_; }

 private:
  void button_(int b, uint8_t state, uint8_t count) {
    uint8_t changes = static_cast<uint8_t>(count - count_[b]);
    count_[b] = count;
    if (!seen_ || changes == 0 || changes > MAX_CHANGES) {
      state_[b] = state;
      return;
    }
    if (state == 2) {
      if (state_[b] != 2) long_[b] = true;
    } else {
      // Presses and releases alternate: count the releases in this gap. The
      // release that ends a long press is not a click.
      bool down = state_[b] == 1 || state_[b] == 2;
      int releases = down ? (changes + 1) / 2 : changes / 2;
      clicks_[b] = releases - (state_[b] == 2 && releases > 0 ? 1 : 0);
    }
    state_[b] = state;
  }
  uint8_t state_[2]{}, count_[2]{};
  int clicks_[2]{};
  bool long_[2]{};
  int battery_{-1};
  bool seen_{false};
};
}  // namespace esphome::bike_controller
