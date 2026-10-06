#include "dircon_test_support.h"
#include "esphome/components/dircon/cycling_profile.h"
#include "esphome/components/dircon/bike_control.h"
#include <cmath>

static void control_point_tests() {
  BikeControlPoint control;
  bool allowed = true;
  int controls = 0, stops = 0;
  float watts = -1, level = -1, grade = NAN, wind = NAN, crr = NAN, cw = NAN;
  control.can_control = [&] { return allowed; };
  control.on_control = [&] { ++controls; };
  control.on_target_power = [&](float x) { watts = x; };
  control.on_target_resistance = [&](float x) { level = x; };
  control.on_simulation = [&](float g, float w, float c, float d) { grade = g; wind = w; crr = c; cw = d; };
  control.on_stop = [&] { ++stops; };
  auto reply = [&](const Bytes &data) {
    assert(control.write(data));
    return control.response();
  };
  assert(!control.write({}));
  // Targets require Request Control first.
  assert(reply({0x05, 200, 0}) == Bytes({0x80, 0x05, 0x05}) && watts == -1);
  allowed = false;
  assert(reply({0x00}) == Bytes({0x80, 0x00, 0x05}) && !control.controlled());
  allowed = true;
  assert(reply({0x00, 1}) == Bytes({0x80, 0x00, 0x03}));
  assert(reply({0x00}) == Bytes({0x80, 0x00, 0x01}) && control.controlled() && controls == 1);
  assert(reply({0x05, 0xc8, 0x00}) == Bytes({0x80, 0x05, 0x01}) && watts == 200);
  assert(control.status() == Bytes({0x08, 0xc8, 0x00}));
  for (const auto &bad : {Bytes{0x05, 1}, Bytes{0x05, 0xff, 0xff}, Bytes{0x05, 0xd1, 0x07}})
    assert(reply(bad) == Bytes({0x80, 0x05, 0x03}));
  assert(watts == 200);
  assert(reply({0x04, 55}) == Bytes({0x80, 0x04, 0x01}) && std::fabs(level - 5.5f) < 1e-6f); // UINT8, 0.1
  assert(reply({0x04, 0xe8, 0x03}) == Bytes({0x80, 0x04, 0x01}) && level == 100); // SINT16, 0.1
  assert(reply({0x04, 0xe9, 0x03}) == Bytes({0x80, 0x04, 0x03}));
  // Simulation: wind -1.5 m/s, grade 4.25 %, Crr 0.0040, Cw 0.51 kg/m.
  assert(reply({0x11, 0x24, 0xfa, 0xa9, 0x01, 40, 51}) == Bytes({0x80, 0x11, 0x01}));
  assert(std::fabs(grade - 4.25f) < 1e-6f && std::fabs(wind + 1.5f) < 1e-6f);
  assert(std::fabs(crr - 0.004f) < 1e-6f && std::fabs(cw - 0.51f) < 1e-6f);
  assert(control.status() == Bytes({0x12, 0x24, 0xfa, 0xa9, 0x01, 40, 51}));
  assert(reply({0x11, 0, 0, 0x9c, 0xff, 0}) == Bytes({0x80, 0x11, 0x03}));
  assert(reply({0x11, 0, 0, 0x18, 0xfc, 40, 51}) == Bytes({0x80, 0x11, 0x01}) && grade == -10);
  assert(reply({0x07}) == Bytes({0x80, 0x07, 0x01}) && control.status() == Bytes({0x04}));
  assert(reply({0x08, 2}) == Bytes({0x80, 0x08, 0x01}) && stops == 1);
  assert(reply({0x08, 3}) == Bytes({0x80, 0x08, 0x03}));
  assert(reply({0x13, 1}) == Bytes({0x80, 0x13, 0x02})); // Spin down is not supported.
  // Another network client (ownership check fails) cannot change targets.
  allowed = false;
  assert(reply({0x05, 100, 0}) == Bytes({0x80, 0x05, 0x05}) && watts == 200);
  allowed = true;
  assert(reply({0x01}) == Bytes({0x80, 0x01, 0x01}) && !control.controlled() && stops == 2);
  assert(reply({0x05, 100, 0}) == Bytes({0x80, 0x05, 0x05}));
  // A disconnect releases control once and reports permission lost.
  assert(reply({0x00}) == Bytes({0x80, 0x00, 0x01}));
  control.release();
  control.release();
  assert(stops == 3 && !control.controlled() && control.status() == Bytes({0xff}));
}

static void profile_tests() {
  auto install = [](Protocol &protocol) {
    install_cycling_profile(protocol, "999999998", [] { return Bytes{0, 0, 0, 0}; }, [] { return Bytes{2, 0, 0, 0, 0}; },
                            [] { return Bytes{0, 0}; }, [] { return Bytes{0x44, 0x02, 0, 0, 0, 0, 0, 0, 0}; });
  };
  Protocol read_only, bike;
  install(read_only);
  install(bike);
  BikeControlPoint control;
  control.can_control = [] { return true; };
  control.install(bike);
  Session session;
  // Read-only profile is unchanged: no target features or control point.
  assert(read_only.handle(session, request(3, uuid(0x2acc))).payload.back() == 0);
  assert(read_only.handle(session, request(4, uuid(0x2ad9), {0x00})).status == 4);
  auto features = bike.handle(session, request(3, uuid(0x2acc))).payload;
  assert(Bytes(features.begin() + 16, features.end()) == Bytes({0x02, 0x44, 0, 0, 0x0c, 0x20, 0, 0}));
  auto power_range = bike.handle(session, request(3, uuid(0x2ad8))).payload;
  assert(Bytes(power_range.begin() + 16, power_range.end()) == Bytes({0, 0, 0xd0, 0x07, 1, 0}));
  auto resistance_range = bike.handle(session, request(3, uuid(0x2ad6))).payload;
  assert(Bytes(resistance_range.begin() + 16, resistance_range.end()) == Bytes({0, 0, 0xe8, 0x03, 10, 0}));
  // FTMS service characteristics: features, bike data, ranges, control point, status.
  auto ftms = bike.handle(session, request(2, uuid(0x1826))).payload;
  assert(ftms.size() == 16 + 6 * 17);
  assert(bike.handle(session, request(5, uuid(0x2ad9), {1})).status == 0);
  assert(bike.handle(session, request(5, uuid(0x2ada), {1})).status == 0);
  assert(bike.handle(session, request(4, uuid(0x2ad9), {0x00})).status == 0);
  assert(bike.handle(session, request(4, uuid(0x2ad9), {0x05, 150, 0})).status == 0);
  // Responses are notified (DirCon sends them after the write), not read.
  assert(bike.handle(session, request(3, uuid(0x2ad9))).status == 5);
  auto notified = Protocol::notification(uuid(0x2ad9), control.response()).payload;
  assert(Bytes(notified.begin() + 16, notified.end()) == Bytes({0x80, 0x05, 0x01}));
  assert(bike.handle(session, request(4, uuid(0x2ad9), {})).status == 2);
}

int main() {
  control_point_tests();
  profile_tests();
  std::cout << "bike_control_test passed\n";
}
