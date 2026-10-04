#pragma once

#include "esphome/components/dircon/protocol.h"
#include "esphome/components/dircon/kickr_run.h"
#include <cassert>
#include <iostream>

using namespace treadmill::dircon;

inline Packet request(uint8_t type, UUID id, Bytes value = {}) {
  Packet packet{1, type, 42, 0, {}};
  append(packet.payload, id);
  packet.payload.insert(packet.payload.end(), value.begin(), value.end());
  return packet;
}
