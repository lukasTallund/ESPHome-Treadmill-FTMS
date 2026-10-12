#include "dircon_test_support.h"
#include "esphome/components/cycling_data/measurement.h"
#include "esphome/components/dircon/cycling_profile.h"

static void cycling_tests() {
  using esphome::cycling_data::CyclingState;
  using esphome::cycling_data::Measurement;
  using esphome::cycling_data::parse_measurement;
  auto sample = [](uint16_t revolutions, uint16_t time, int16_t power = 200) {
    auto raw = static_cast<uint16_t>(power);
    return Bytes{32, 0, uint8_t(raw), uint8_t(raw >> 8), uint8_t(revolutions), uint8_t(revolutions >> 8),
                 uint8_t(time), uint8_t(time >> 8)};
  };
  Measurement decoded;
  assert(parse_measurement({0, 0, 0xff, 0xff}, decoded) && decoded.power == -1 && !decoded.has_crank);
  // Optional balance, torque and wheel fields precede crank data.
  Bytes extended{0x35, 0, 0xfa, 0, 50, 1, 0, 0, 0, 0, 0, 0, 0, 3, 0, 0, 4};
  assert(parse_measurement(extended, decoded));
  assert(decoded.power == 250 && decoded.revolutions == 3 && decoded.event_time == 1024);
  for (const auto &data : {Bytes{}, Bytes{0}, Bytes{32, 0, 10, 0}, Bytes{0, 0x80, 0, 0}, Bytes{0, 0, 0, 0, 0}})
    assert(!parse_measurement(data, decoded));
  for (size_t length = 0; length < extended.size(); ++length)
    assert(!parse_measurement(Bytes(extended.begin(), extended.begin() + length), decoded));
  CyclingState state;
  assert(std::isnan(state.power(0)) && std::isnan(state.cadence(0)));
  assert(state.accept(sample(100, 1024), 0));
  assert(state.power(0) == 200 && std::isnan(state.cadence(0)));
  assert(state.accept(sample(102, 2048, 250), 1000));
  assert(state.cadence(1000) == 120 && state.power(1000) == 250);
  assert(state.power_measurement(1000) == sample(102, 2048, 250));
  assert(state.indoor_bike_measurement(1000, 150) == Bytes({0x44, 0x02, 0, 0, 240, 0, 250, 0, 150}));
  assert(state.accept(sample(102, 2048, 0), 2000));
  assert(state.accept(sample(102, 2048, 0), 3501));
  assert(state.cadence(3501) == 0 && state.power(3501) == 0);
  assert(!state.accept({32, 0, 0, 0}, 5000));
  assert(std::isnan(state.power(8502)) && std::isnan(state.cadence(8502)));
  assert(state.power_measurement(8502) == Bytes({0, 0, 0, 0}));
  assert(state.indoor_bike_measurement(8502, 150) == Bytes({0x44, 0x02, 0, 0, 0, 0, 0, 0, 150}));
  CyclingState negative;
  assert(negative.accept(sample(0, 0, -1), 0));
  assert(negative.indoor_bike_measurement(0, 0) == Bytes({0x44, 0x02, 0, 0, 0, 0, 0xff, 0xff, 0}));
  auto stopped = state.cadence_measurement();
  state.disconnect();
  assert(std::isnan(state.power(3600)) && state.cadence_measurement() == stopped);
  assert(state.accept(sample(0, 0), 9000)); // Pedal counter reset after waking.
  assert(state.cadence_measurement() == stopped);
  assert(state.accept(sample(1, 1024), 10000));
  assert(state.cadence(10000) == 60);
  assert(state.cadence_measurement() == Bytes({2, 103, 0, 0, 12}));
  // Implausible counter resets do not generate a cadence spike on the output.
  auto previous = state.cadence_measurement();
  assert(state.accept(sample(0, 0), 11000));
  assert(std::isnan(state.cadence(11000)) && state.cadence_measurement() == previous);
  CyclingState rollover;
  assert(rollover.accept(sample(65535, 65024), 0xfffffff0));
  assert(rollover.accept(sample(0, 512), 0x10));
  assert(rollover.cadence(0x10) == 60 && rollover.fresh(0x10));

  Protocol bike, treadmill;
  KickrRunProfile kickr;
  kickr.install(treadmill, "999999999");
  install_cycling_profile(bike, "999999998", [&] { return state.power_measurement(11000); },
                          [&] { return state.cadence_measurement(); }, [] { return Bytes{0, 150}; },
                          [&] { return state.indoor_bike_measurement(11000, 150); });
  Session bike_session, run_session;
  auto services = bike.handle(bike_session, {1, 1, 0, 0, {}});
  assert(services.payload.size() == 80); // DIS, read-only FTMS, CPS, CSC, HR.
  assert(bike.handle(bike_session, request(3, uuid(0x2acc))).payload ==
         Bytes({0, 0, 0x2a, 0xcc, 0, 0, 0x10, 0, 0x80, 0, 0, 0x80, 0x5f, 0x9b, 0x34, 0xfb,
                0x02, 0x44, 0, 0, 0, 0, 0, 0}));
  assert(bike.handle(bike_session, request(5, uuid(0x2ad2), {1})).status == 0);
  assert(bike.handle(bike_session, request(3, uuid(0x2ad2))).payload.size() == 25);
  assert(bike.handle(bike_session, request(4, uuid(0x2ad2), {0x11, 0, 0})).status == 5);
  assert(bike.handle(bike_session, request(3, uuid(0x2a37))).payload.back() == 150);
  assert(bike.handle(bike_session, request(5, uuid(0x2a63), {1})).status == 0);
  assert(bike_session.subscribed(uuid(0x2a63)) && run_session.subscriptions.empty());
  assert(bike.handle(bike_session, request(4, uuid(0x2a63), {0x11, 0, 0})).status == 5);
  assert(bike.handle(bike_session, request(4, uuid(0x2ad9), {0x03, 0, 0})).status == 4);
  assert(bike.handle(bike_session, request(4, wahoo_uuid(0xe03e), {0x11, 0, 0})).status == 4);
  assert(treadmill.handle(run_session, request(3, uuid(0x2a63))).status == 4);
}

int main() {
  cycling_tests();
  std::cout << "cycling_data_test passed\n";
}
