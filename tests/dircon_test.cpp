#include "dircon_test_support.h"

static void dircon_tests() {
  auto standard = uuid(0x2AD9);
  auto vendor = uuid("A026E03E-0A7D-4AB3-97FA-F1500F9FEB8B");
  assert(standard[2] == 0x2a && standard[3] == 0xd9 && vendor[0] == 0xa0);
  Bytes written;
  Protocol protocol;
  protocol.characteristics = {
    {uuid(0x1826), standard, 10, [] { return Bytes{0x80, 0x03, 0x01}; },
      [&](const Bytes &data) { written = data; return true; }, true},
    {uuid("A026EE0E-0A7D-4AB3-97FA-F1500F9FEB8B"), vendor, 10, [] { return Bytes{}; },
      [&](const Bytes &data) { written = data; return true; }},
    {uuid(0x1814), uuid(0x2A53), 5, [] { return Bytes{2, 0, 3, 170, 0, 0, 0, 0}; }, {}},
  };
  Session session;
  auto discovery = protocol.handle(session, {1, 1, 17, 0, {}});
  assert(discovery.sequence == 17 && discovery.status == 0 && discovery.payload.size() == 48);
  auto chars = protocol.handle(session, request(2, uuid("A026EE0E-0A7D-4AB3-97FA-F1500F9FEB8B")));
  assert(chars.status == 0 && chars.payload.size() == 33);
  assert(std::equal(vendor.begin(), vendor.end(), chars.payload.begin() + 16));
  auto write = protocol.handle(session, request(4, vendor, {0x11, 0x2c, 0x01}));
  assert(write.status == 0 && written == Bytes({0x11, 0x2c, 0x01}));
  auto control_reply = protocol.handle(session, request(4, standard, {0x03, 30, 0}));
  assert(control_reply.status == 0 && control_reply.payload.size() == 19 && control_reply.payload[16] == 0x80);
  assert(protocol.handle(session, request(4, uuid(0x2A53), {1})).status == 5);
  assert(protocol.handle(session, request(3, uuid(0x2A53))).payload[19] == 170);
  assert(protocol.handle(session, request(3, standard)).status == 5);
  assert(protocol.handle(session, request(2, uuid(0x9999))).status == 3);
  assert(protocol.handle(session, request(3, uuid(0x9999))).status == 4);
  assert(protocol.handle(session, request(5, uuid(0x2A53), {1})).status == 0);
  assert(session.subscribed(uuid(0x2A53)));
  assert(protocol.handle(session, request(5, uuid(0x2A53), {2})).status == 2);
  assert(protocol.handle(session, request(5, uuid(0x2A53), {0})).status == 0);
  assert(!session.subscribed(uuid(0x2A53)));
  assert(protocol.handle(session, {2, 1, 0, 0, {}}).status == 7);
  assert(protocol.handle(session, {1, 9, 0, 0, {}}).status == 1);
  assert(protocol.handle(session, {1, 4, 0, 0, {1, 2}}).status == 2);
  protocol.characteristics[0].write = [](const Bytes &) { return false; };
  assert(protocol.handle(session, request(4, standard, {0})).status == 6);

  auto encoded = request(4, vendor, {0x11, 1, 0}).encode();
  for (size_t split = 0; split < encoded.size(); ++split) {
    Decoder decoder;
    Packet packet;
    assert(decoder.push(encoded.data(), split));
    assert(decoder.next(packet) == 0);
    assert(decoder.push(encoded.data() + split, encoded.size() - split));
    assert(decoder.next(packet) == 1 && packet.encode() == encoded);
    assert(decoder.next(packet) == 0);
  }
  Decoder joined;
  assert(joined.push(encoded.data(), encoded.size()));
  assert(joined.push(encoded.data(), encoded.size()));
  Packet packet;
  assert(joined.next(packet) == 1 && joined.next(packet) == 1 && joined.next(packet) == 0);
  uint8_t oversized[] = {1, 4, 0, 0, 0xff, 0xff};
  assert(joined.push(oversized, sizeof(oversized)) && joined.next(packet) == -1);
  assert(grade_command({0x03, 30, 0}) == Bytes({0x11, 0x2c, 0x01}));
  assert(grade_command({0x03, 0xe2, 0xff}) == Bytes({0x11, 0xd4, 0xfe}));
  assert(grade_command({0x11, 0, 0, 0x2c, 0x01, 33, 34}) == Bytes({0x11, 0x2c, 0x01}));
  assert(grade_command({0x03, 0xff, 0x7f}).empty());
  assert(grade_command({0x11, 0}).empty());
}

static void kickr_run_tests() {
  Protocol protocol;
  for (auto id : {0x2acc, 0x2ad5, 0x2ad9, 0x2acd, 0x2ada, 0x2a53, 0x2a54, 0x2a37}) {
    uint16_t service = id == 0x2a37 ? 0x180d : id == 0x2a53 || id == 0x2a54 ? 0x1814 : 0x1826;
    protocol.characteristics.push_back({uuid(service), uuid(id), 15, [] { return Bytes{0}; },
                                       [](const Bytes &) { return true; }, true});
  }
  KickrRunProfile profile;
  bool allowed = true;
  Bytes applied;
  unsigned grade_writes = 0;
  profile.can_control = [&] { return allowed; };
  profile.set_grade = [&](const Bytes &data) { applied = data; ++grade_writes; return true; };
  auto serial = kickr_serial("744DBD738F2C");
  assert(serial.size() == 9 && serial[0] == '9' && serial == kickr_serial("744DBD738F2C"));
  profile.install(protocol, serial);
  Session session;
  auto services = protocol.handle(session, {1, 1, 0, 0, {}});
  Bytes expected;
  for (auto id : {uuid(0x180a), wahoo_uuid(0xee01), wahoo_uuid(0xee0e), uuid(0x1826),
                  uuid(0x1814), wahoo_uuid(0xee06), uuid(0x180d)}) append(expected, id);
  assert(services.status == 0 && services.payload == expected);
  auto chars = protocol.handle(session, request(2, wahoo_uuid(0xee0e)));
  assert(chars.payload.size() == 16 + 3 * 17);
  assert(chars.payload[32] == 6 && chars.payload[49] == 4 && chars.payload[66] == 4);
  auto features = protocol.handle(session, request(3, uuid(0x2acc)));
  assert(Bytes(features.payload.begin() + 16, features.payload.end()) == Bytes({0x08, 0x14, 0, 0, 2, 0, 0, 0}));
  assert(protocol.handle(session, request(3, wahoo_uuid(0xe002))).status == 0);
  auto vendor = wahoo_uuid(0xe03e);
  assert(protocol.handle(session, request(5, vendor, {1})).status == 0);
  assert(protocol.handle(session, request(5, wahoo_uuid(0xe03d), {1})).status == 0);
  auto write = protocol.handle(session, request(4, vendor, {0x11, 0x2c, 0x01}));
  assert(write.status == 0 && write.payload.size() == 16);
  assert(applied == Bytes({0x11, 0x2c, 0x01}) && grade_writes == 1);
  auto control = std::find_if(protocol.characteristics.begin(), protocol.characteristics.end(),
                            [&](const auto &c) { return c.id == vendor; });
  auto notification = Protocol::notification(vendor, control->read());
  assert(notification.type == 6 && notification.payload.size() == 19);
  assert(Bytes(notification.payload.begin() + 16, notification.payload.end()) == Bytes({0xfe, 0x11, 2}));
  assert(profile.status().size() == 20 && profile.status()[0] == 0xff && profile.status()[1] == 1);
  allowed = false;
  assert(profile.status()[1] == 0);
  assert(protocol.handle(session, request(4, vendor, {0x11, 0, 0})).status == 6);
  assert(grade_writes == 1);
  // Setup/physics exchanges are acknowledged without acquiring or exercising motor control.
  assert(protocol.handle(session, request(4, vendor, {0x43, 0, 0, 0, 0, 0, 0})).status == 0);
  assert(protocol.handle(session, request(4, wahoo_uuid(0xe002), {0x20})).status == 0);
  assert(grade_writes == 1);
  allowed = true;
  for (auto invalid : {Bytes{}, Bytes{0x11}, Bytes{0x11, 0}, Bytes{0x46, 0}, Bytes{0x43, 0}})
    assert(!profile.write(invalid));
  assert(grade_writes == 1);
  assert(wahoo_grade_command({0x46, 0, 0}) == Bytes({0x11, 0xf0, 0xd8})); // -100%.
  assert(wahoo_grade_command({0x46, 0xff, 0xff}) == Bytes({0x11, 0x10, 0x27})); // +100%.
  assert(wahoo_grade_command({0x46, 0, 0x80}) == Bytes({0x11, 0, 0}));
  assert(profile.write({0x46, 0x33, 0x83})); // Encoded +2.5%.
  assert(applied == Bytes({0x11, 0xfa, 0}) && grade_writes == 2);
  profile.set_grade = [](const Bytes &) { return false; };
  assert(!profile.write({0x11, 0, 0}));
  auto ftms_write = protocol.handle(session, request(4, uuid(0x2ad9), {0}));
  assert(ftms_write.status == 0 && ftms_write.payload.size() == 16);
}

int main() {
  dircon_tests();
  kickr_run_tests();
  std::cout << "dircon_test passed\n";
}
