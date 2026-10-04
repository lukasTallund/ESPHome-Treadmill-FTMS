#pragma once
#include "protocol.h"
#include "esphome/components/network/ip_address.h"

namespace esphome::dircon {
bool send_mdns_announcement(const treadmill::dircon::Bytes &data, const network::IPAddress &address);
}
