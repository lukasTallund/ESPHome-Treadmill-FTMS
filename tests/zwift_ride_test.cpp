#include "esphome/components/dircon/zwift_ride.h"
#include <cassert>
#include <cmath>
#include <iostream>

using namespace treadmill::dircon;

static Packet request(uint8_t type, const UUID &id, const Bytes &value = {}) {
  Packet packet{1, type, 1, 0, {}};
  append(packet.payload, id);
  packet.payload.insert(packet.payload.end(), value.begin(), value.end());
  return packet;
}

int main() {
  using Ride = ZwiftRideController;
  // Button maps: active-low varints, as Zwift Ride controllers send them.
  assert((Ride::buttons_(0) == Bytes{0x23, 0x08, 0xff, 0xff, 0xff, 0xff, 0x0f}));
  assert((Ride::buttons_(Ride::LEFT) == Bytes{0x23, 0x08, 0xfe, 0xff, 0xff, 0xff, 0x0f}));
  assert((Ride::buttons_(Ride::RIGHT) == Bytes{0x23, 0x08, 0xfb, 0xff, 0xff, 0xff, 0x0f}));
  assert((Ride::buttons_(Ride::UP) == Bytes{0x23, 0x08, 0xfd, 0xff, 0xff, 0xff, 0x0f}));
  assert((Ride::buttons_(Ride::DOWN) == Bytes{0x23, 0x08, 0xf7, 0xff, 0xff, 0xff, 0x0f}));

  Protocol protocol;
  Ride ride;
  ride.install(protocol);
  Session session;
  // Discovery: FC82 with sync RX (write), async and sync TX (notify).
  auto services = protocol.handle(session, Packet{1, 1, 1, 0, {}});
  assert(services.status == 0 && services.payload.size() == 16);
  auto characteristics = protocol.handle(session, request(2, Ride::service()));
  assert(characteristics.status == 0 && characteristics.payload.size() == 16 + 3 * 17);
  assert(characteristics.payload[32] == 2 && characteristics.payload[49] == 4 && characteristics.payload[66] == 4);

  Ride::Notification n;
  ride.press(Ride::LEFT, 0);
  assert(!ride.next(n));  // nothing before the handshake
  auto written = protocol.handle(session, request(4, Ride::sync_rx(), {'R', 'i', 'd', 'e', 'O', 'n', 0x01, 0x02}));
  assert(written.status == 0 && ride.connected());
  assert(ride.next(n) && n.id == Ride::sync_tx() && (n.value == Bytes{'R', 'i', 'd', 'e', 'O', 'n'}));
  protocol.handle(session, request(4, Ride::sync_rx(), {0x00, 0x08, 0x10}));
  assert(ride.next(n) && n.id == Ride::sync_tx() && (n.value == Bytes{0x3c, 0x08, 0x10, 0x12, 0x02, 0x08, 0x00}));
  // Requests captured from Zwift: device info, input config, battery, a SET
  // with trainer parameters, the log level and an unknown object.
  protocol.handle(session, request(4, Ride::sync_rx(), {0x00, 0x08, 0x00}));
  assert(ride.next(n) && n.value[0] == 0x3c && n.value[2] == 0x00);
  protocol.handle(session, request(4, Ride::sync_rx(), {0x00, 0x08, 0x80, 0x08}));
  assert(ride.next(n) && (n.value == Bytes{0x3c, 0x08, 0x80, 0x08, 0x12, 0x03, 0x08, 0xff, 0x67}));
  protocol.handle(session, request(4, Ride::sync_rx(), {0x00, 0x08, 0x83, 0x06}));
  assert(ride.next(n) && (n.value == Bytes{0x3c, 0x08, 0x83, 0x06, 0x12, 0x08, 0x08, 0x00, 0x10, 0x64, 0x18, 0x00, 0x20, 0x00}));
  float ratio = 0;
  ride.on_gear_ratio = [&](float r) { ratio = r; };
  assert(!ride.shifting());
  // Captured SETs: simulation parameters without a gear, then gear 8 (1.68).
  protocol.handle(session, request(4, Ride::sync_rx(), {0x3f, 0x08, 0x01, 0x10, 0x00, 0x22, 0x0c, 0x40, 0xec, 0x27, 0x50,
                                                         0xd3, 0x06, 0x58, 0xc8, 0x4c, 0x60, 0x90, 0x03}));
  assert(ride.next(n) && (n.value == Bytes{0x40, 0x08, 0x00, 0x10, 0x00}) && ratio == 0);
  protocol.handle(session, request(4, Ride::sync_rx(), {0x3f, 0x08, 0x01, 0x10, 0x02, 0x22, 0x04, 0x38, 0xa0, 0x83, 0x01}));
  assert(ride.next(n) && (n.value == Bytes{0x40, 0x08, 0x00, 0x10, 0x02}));
  assert(std::fabs(ratio - 1.68f) < 1e-4f && ride.shifting());
  protocol.handle(session, request(4, Ride::sync_rx(), {0x41, 0x08, 0x05}));
  assert(ride.next(n) && (n.value == Bytes{0x3e, 0x08, 0x41, 0x10, 0x00}));
  protocol.handle(session, request(4, Ride::sync_rx(), {0x00, 0x08, 0x07}));
  assert(ride.next(n) && (n.value == Bytes{0x3e, 0x08, 0x00, 0x10, 0x05}));

  ride.press(Ride::RIGHT, 1000);
  assert(ride.next(n) && n.id == Ride::async_tx() && n.value == Ride::buttons_(Ride::RIGHT));
  ride.update(1100);
  assert(!ride.next(n));
  ride.update(1000 + Ride::PRESS_MS);
  assert(ride.next(n) && n.id == Ride::async_tx() && n.value == Ride::buttons_(0));
  // Queued: a direction then A, each released before the next.
  ride.press(Ride::LEFT, 2000);
  ride.press(Ride::A, 2000);
  assert(ride.next(n) && n.value == Ride::buttons_(Ride::LEFT) && !ride.next(n));
  ride.update(2000 + Ride::PRESS_MS);
  assert(ride.next(n) && n.value == Ride::buttons_(0) && !ride.next(n));
  ride.update(2000 + 2 * Ride::PRESS_MS);
  assert(ride.next(n) && n.value == Ride::buttons_(Ride::A));
  ride.update(2000 + 3 * Ride::PRESS_MS);
  assert(ride.next(n) && n.value == Ride::buttons_(0) && !ride.next(n));
  ride.update(5000);  // keep-alive every 5 s
  assert(ride.next(n) && n.id == Ride::sync_tx() && n.value == Ride::buttons_(0));
  ride.disconnect();
  ride.press(Ride::LEFT, 6000);
  assert(!ride.connected() && !ride.shifting() && !ride.next(n));
  std::cout << "zwift_ride_test passed\n";
  return 0;
}
