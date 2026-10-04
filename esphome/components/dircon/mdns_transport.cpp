#include "mdns_transport.h"
#include <lwip/udp.h>
#include <lwip/netif.h>
#include <lwip/tcpip.h>
#include <lwip/priv/tcpip_priv.h>

namespace esphome::dircon {
namespace {
struct MdnsSend {
  tcpip_api_call_data call{};
  const treadmill::dircon::Bytes *data;
  ip_addr_t address;
};
err_t send_on_tcpip(tcpip_api_call_data *call) {
  auto *request = reinterpret_cast<MdnsSend *>(call);
  // Reuse the responder's bound port; a second UDP socket cannot bind 5353.
  udp_pcb *responder = udp_pcbs;
  while (responder && (responder->local_port != 5353 || IP_IS_V6_VAL(responder->local_ip)))
    responder = responder->next;
  if (!responder) return ERR_CONN;
  netif *interface;
  NETIF_FOREACH(interface) {
    if (!netif_is_up(interface) || !netif_is_link_up(interface) ||
        !ip4_addr_cmp(netif_ip4_addr(interface), ip_2_ip4(&request->address))) continue;
    auto *buffer = pbuf_alloc(PBUF_TRANSPORT, request->data->size(), PBUF_RAM);
    if (!buffer) return ERR_MEM;
    auto result = pbuf_take(buffer, request->data->data(), request->data->size());
    ip_addr_t destination;
    IP_ADDR4(&destination, 224, 0, 0, 251);
    auto previous_ttl = responder->mcast_ttl;
    responder->mcast_ttl = 255;
    if (result == ERR_OK) result = udp_sendto_if(responder, buffer, &destination, 5353, interface);
    responder->mcast_ttl = previous_ttl;
    pbuf_free(buffer);
    return result;
  }
  return ERR_IF;
}
}  // namespace
bool send_mdns_announcement(const treadmill::dircon::Bytes &data, const network::IPAddress &address) {
  if (data.empty() || data.size() > 1400 || !address.is_set() || !address.is_ip4()) return false;
  MdnsSend request;
  request.data = &data;
  request.address = static_cast<ip_addr_t>(address);
  return tcpip_api_call(send_on_tcpip, &request.call) == ERR_OK;
}
}  // namespace esphome::dircon
