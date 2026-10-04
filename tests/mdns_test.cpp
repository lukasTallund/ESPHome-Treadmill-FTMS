#include "dircon_test_support.h"
#include "esphome/components/dircon/mdns_announcement.h"

static void mdns_tests() {
  auto packet = cycling_mdns_announcement("Wahoo KICKR 0000", "bike-test", 36867, {192, 168, 10, 82},
      {std::string("ble-service-uuids=") + CYCLING_SERVICE_UUIDS, "serial-number=123", "mac-address=02-00-00-00-00-01"});
  assert(packet.size() < 1400);
  assert(Bytes(packet.begin(), packet.begin() + 12) == Bytes({0, 0, 0x84, 0, 0, 0, 0, 1, 0, 0, 0, 3}));
  size_t offset = 12;
  auto name = [&](size_t &at) {
    std::string result;
    while (packet.at(at)) {
      size_t length = packet.at(at++);
      assert(length <= 63 && at + length < packet.size());
      result.append(packet.begin() + at, packet.begin() + at + length);
      result += '.';
      at += length;
    }
    ++at;
    return result;
  };
  auto u16 = [&]() { uint16_t n = (packet.at(offset) << 8) | packet.at(offset + 1); offset += 2; return n; };
  for (auto type : {12, 33, 16, 1}) {
    auto owner = name(offset);
    assert(owner == (type == 12 ? "_wahoo-fitness-tnp._tcp.local." :
                     type == 1 ? "bike-test.local." : "Wahoo KICKR 0000._wahoo-fitness-tnp._tcp.local."));
    assert(u16() == type);
    assert(u16() == (type == 12 ? 1 : 0x8001));
    uint32_t ttl = (uint32_t(u16()) << 16); ttl |= u16();
    assert(ttl == (type == 12 || type == 16 ? 4500 : 120));
    auto length = u16();
    size_t end = offset + length;
    assert(end <= packet.size());
    if (type == 12) assert(name(offset) == "Wahoo KICKR 0000._wahoo-fitness-tnp._tcp.local.");
    if (type == 33) { assert(u16() == 0 && u16() == 0 && u16() == 36867); assert(name(offset) == "bike-test.local."); }
    if (type == 16) {
      std::vector<std::string> fields;
      while (offset < end) {
        size_t size = packet.at(offset++);
        assert(offset + size <= end);
        fields.emplace_back(packet.begin() + offset, packet.begin() + offset + size);
        offset += size;
      }
      assert(fields == std::vector<std::string>({std::string("ble-service-uuids=") + CYCLING_SERVICE_UUIDS,
                                                "serial-number=123", "mac-address=02-00-00-00-00-01"}));
    }
    if (type == 1) {
      assert(Bytes(packet.begin() + offset, packet.begin() + end) == Bytes({192, 168, 10, 82}));
      offset = end;
    }
    assert(offset == end);
  }
  assert(offset == packet.size());
  assert(cycling_mdns_announcement(std::string(64, 'x'), "host", 1, {1, 2, 3, 4}, {}).empty());
  assert(cycling_mdns_announcement("bike", "", 1, {1, 2, 3, 4}, {}).empty());
  assert(cycling_mdns_announcement("bike", "host", 0, {1, 2, 3, 4}, {}).empty());
  assert(cycling_mdns_announcement("bike", "host", 1, {1, 2, 3, 4}, {std::string(256, 'x')}).empty());
}

int main() {
  mdns_tests();
  std::cout << "mdns_test passed\n";
}
