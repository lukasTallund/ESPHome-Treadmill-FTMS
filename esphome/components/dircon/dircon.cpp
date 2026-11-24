#include "dircon.h"
#include "mdns_announcement.h"
#include "mdns_transport.h"

#include "esphome/core/log.h"
#include "esphome/core/helpers.h"
#include "esphome/core/alloc_helpers.h"  // get_mac_address() since ESPHome 2026.11
#include "esphome/core/application.h"
#include "esphome/components/network/util.h"
#ifdef USE_ESP32_BLE_SERVER
#include "esphome/components/esp32_ble_server/ble_server.h"
#endif
#include <lwip/sockets.h>
#include <mdns.h>
#include <cerrno>
#include <fcntl.h>

namespace esphome::dircon {
using namespace treadmill::dircon;
static const char *const TAG = "dircon";

#ifdef USE_ESP32_BLE_SERVER
void Dircon::add_characteristic(const std::string &service, const std::string &id, uint8_t properties,
                               esp32_ble_server::BLECharacteristic *characteristic) {
  auto key = uuid(id);
  protocol_.characteristics.push_back({uuid(service), key, properties,
      [characteristic]() { return characteristic->get_value(); },
      [this, characteristic, key](const Bytes &data) { return write_(characteristic, key, data); },
      key == uuid(0x2AD9) || key == uuid(0x2A55)});
}
#endif
bool Dircon::has_clients() const {
  for (const auto &client : clients_) if (client.fd >= 0) return true;
  return false;
}
bool Dircon::can_control_() const {
#ifdef USE_ESP32_BLE_SERVER
  auto *ble = esp32_ble_server::global_ble_server;
  if (ble == nullptr || ble->get_connected_client_count() != 0) return false;
#endif
  return owner_ < 0 || owner_ == current_client_;
}
// The bike's identity changed once ("-bike2", 0A) after Zwift had cached it
// with the Zwift Ride service and kept reconnecting to look for it.
std::string Dircon::identity_serial_() const {
  return kickr_serial(get_mac_address() + (ride_only_ ? "-ride" : "-bike2"));
}
std::string Dircon::identity_mac_() const {
  auto mac = get_mac_address_pretty();
  mac.replace(0, 2, ride_only_ ? "06" : "0A");
  std::replace(mac.begin(), mac.end(), ':', '-');
  return mac;
}
std::string Dircon::service_uuids_() const {
  return ride_only_ ? "0000fc82-0000-1000-8000-00805f9b34fb" : CYCLING_SERVICE_UUIDS;
}
#ifdef USE_ESP32_BLE_SERVER
bool Dircon::write_(esp32_ble_server::BLECharacteristic *characteristic, const UUID &id, const Bytes &data) {
  if (cycling_) return false;
  auto *ble = esp32_ble_server::global_ble_server;
  bool control = id == uuid(0x2AD9) || id == uuid("a026e03e-0a7d-4ab3-97fa-f1500f9feb8b");
  if (control && (ble == nullptr || ble->get_connected_client_count() != 0 ||
                  (owner_ >= 0 && owner_ != current_client_))) {
    ESP_LOGW(TAG, "Write rejected: BLE clients=%u, network owner=%d, writer=%d",
             ble == nullptr ? 0U : static_cast<unsigned>(ble->get_connected_client_count()), owner_, current_client_);
    return false;
  }
  if (id == uuid(0x2AD9) && (data[0] == 0x03 || data[0] == 0x11)) {
    auto grade = grade_command(data);
    uint8_t result = 0x03;
    if (!grade.empty() && grade_characteristic_ != nullptr && grade_characteristic_->write_from_transport(grade))
      result = 0x01;
    characteristic->set_value({0x80, data[0], result});
    if (result == 0x01) owner_ = current_client_;
    return true;
  }
  if (!characteristic->write_from_transport(data)) return false;
  if (control) owner_ = current_client_;
  return true;
}
#endif
bool Dircon::listen_() {
  listener_ = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (listener_ < 0) return false;
  int one = 1;
  setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port_);
  address.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(listener_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0 ||
      listen(listener_, clients_.size()) < 0 || fcntl(listener_, F_SETFL, O_NONBLOCK) < 0) {
    ::close(listener_);
    listener_ = -1;
    return false;
  }
  ESP_LOGI(TAG, "Listening on TCP %u", port_);
  return true;
}
void Dircon::setup() {
  if (cycling_) {
    cycling_hostname_ = std::string(ride_only_ ? "dircon-ride-" : "dircon-bike-") + kickr_serial(get_mac_address() + "-" + std::to_string(port_));
    if (ride_only_) {
      // Device Information and the controller only.
      auto serial = identity_serial_();
      protocol_.characteristics.clear();
      protocol_.characteristics.push_back({uuid(0x180a), uuid(0x2a29), 1, [] { return Bytes{'E', 'S', 'P', 'H', 'o', 'm', 'e'}; }, {}});
      protocol_.characteristics.push_back({uuid(0x180a), uuid(0x2a25), 1, [serial] { return Bytes(serial.begin(), serial.end()); }, {}});
      zwift_ride_.on_write = [this](const Bytes &data) {
        ESP_LOGD(TAG, "TCP %u client %d Zwift Ride write: %s", port_, current_client_, format_hex_pretty(data).c_str());
      };
      zwift_ride_.on_gear_ratio = [this](float ratio) {
        ESP_LOGI(TAG, "Zwift gear ratio %.2f", ratio);
        ride_gear_trigger_.trigger(ratio);
      };
      zwift_ride_.install(protocol_);
    } else {
      install_cycling_profile(protocol_, identity_serial_(),
                              [this] { return cycling_power_; }, [this] { return cycling_cadence_; },
                              [this] { return cycling_hr_; }, [this] { return cycling_indoor_bike_; });
    }
    if (controllable_) {
      bike_control_.can_control = [this] { return can_control_(); };
      bike_control_.on_control = [this] {
        owner_ = current_client_;
        ESP_LOGI(TAG, "TCP %u client %d controls resistance", port_, current_client_);
      };
      bike_control_.on_target_power = [this](float watts) { target_power_trigger_.trigger(watts); };
      bike_control_.on_target_resistance = [this](float level) { target_resistance_trigger_.trigger(level); };
      bike_control_.on_simulation = [this](float grade, float wind, float crr, float cw) {
        simulation_trigger_.trigger(grade, wind, crr, cw);
      };
      bike_control_.on_stop = [this] { control_stop_trigger_.trigger(); };
      bike_control_.install(protocol_);
    }
  } else {
    kickr_run_.can_control = [this] { return can_control_(); };
    kickr_run_.set_grade = [this](const Bytes &data) {
#ifdef USE_ESP32_BLE_SERVER
      if (grade_characteristic_ == nullptr || !grade_characteristic_->write_from_transport(data)) return false;
#else
      return false;
#endif
      owner_ = current_client_;
      return true;
    };
    kickr_run_.install(protocol_, kickr_serial(get_mac_address()));
  }
  last_listen_attempt_ = millis() - 5000;
  last_name_attempt_ = millis() - 5000;
}
void Dircon::dump_config() { ESP_LOGCONFIG(TAG, "DirCon: %s, TCP %u, opt-in network transport", name_.c_str(), port_); }
void Dircon::close_(size_t index) {
  auto &client = clients_[index];
  if (client.fd >= 0) {
    ESP_LOGI(TAG, "Network client %u disconnected", static_cast<unsigned>(index));
    ::close(client.fd);
  }
  client = Client{};
  if (owner_ == static_cast<int>(index)) {
    owner_ = -1;
    if (cycling_) bike_control_.release();
  }
  if (zwift_ride_.connected() && !has_clients()) {
    zwift_ride_.disconnect();
    ESP_LOGI(TAG, "Zwift Ride controller disconnected");
  }
}
void Dircon::on_shutdown() {
  if (cycling_ && cycling_host_registered_) {
    char hostname[65];
    if (mdns_hostname_get(hostname) == ESP_OK)
      mdns_delegate_hostname_remove(cycling_hostname_.c_str());
    cycling_host_registered_ = false;
  }
  for (size_t i = 0; i < clients_.size(); ++i) close_(i);
  if (listener_ >= 0) ::close(listener_);
  listener_ = -1;
  instance_named_ = false;
}
bool Dircon::queue_(Client &client, const Packet &packet) {
  auto bytes = packet.encode();
  if (client.pending.size() + bytes.size() > 4096) return false;
  if (client.pending.empty()) client.pending_since = millis();
  client.pending.insert(client.pending.end(), bytes.begin(), bytes.end());
  return true;
}
bool Dircon::flush_(Client &client) {
  if (client.pending.empty()) return true;
  if (millis() - client.pending_since > 5000) return false;
  auto count = send(client.fd, client.pending.data(), client.pending.size(), 0);
  if (count < 0) return errno == EAGAIN || errno == EWOULDBLOCK;
  if (count == 0) return false;
  client.pending.erase(client.pending.begin(), client.pending.begin() + count);
  return true;
}
void Dircon::notify_(Client &client, const UUID &id) {
  for (const auto &c : protocol_.characteristics) if (c.id == id) {
    if (!queue_(client, Protocol::notification(id, c.read()))) {
      auto index = static_cast<size_t>(&client - clients_.data());
      close_(index);
    }
    return;
  }
}
bool Dircon::advertise_() {
  char hostname[65];
  if (mdns_hostname_get(hostname) != ESP_OK) return false;
  esp_err_t error;
  if (cycling_) {
    mdns_ip_addr_t address{};
    bool have_address = false;
    for (const auto &ip : network::get_ip_addresses()) {
      if (ip.is_set() && ip.is_ip4()) {
        address.addr.type = ESP_IPADDR_TYPE_V4;
        address.addr.u_addr.ip4 = static_cast<esp_ip4_addr_t>(ip);
        have_address = true;
        break;
      }
    }
    if (!have_address) return false;
    error = mdns_hostname_exists(cycling_hostname_.c_str())
        ? mdns_delegate_hostname_set_address(cycling_hostname_.c_str(), &address)
        : mdns_delegate_hostname_add(cycling_hostname_.c_str(), &address);
    if (error != ESP_OK) {
      ESP_LOGW(TAG, "Could not register cycling host '%s': %s; retrying",
               cycling_hostname_.c_str(), esp_err_to_name(error));
      return false;
    }
    cycling_host_registered_ = true;
    // Distinct locally administered identity prevents Zwift merging both devices by MAC.
    auto mac = identity_mac_();
    auto serial = identity_serial_();
    auto uuids = service_uuids_();
    mdns_txt_item_t txt[] = {{"mac-address", mac.c_str()}, {"serial-number", serial.c_str()},
                             {"ble-service-uuids", uuids.c_str()}};
    error = mdns_service_add_for_host(name_.c_str(), "_wahoo-fitness-tnp", "_tcp", cycling_hostname_.c_str(), port_, txt, 3);
  } else {
    // Select this instance explicitly: the cycling instance can be first in the native mDNS list.
    error = mdns_service_instance_name_set_for_host(name_.c_str(), "_wahoo-fitness-tnp", "_tcp", nullptr, name_.c_str());
    if (error == ESP_ERR_NOT_FOUND)
      error = mdns_service_instance_name_set_for_host(App.get_name().c_str(), "_wahoo-fitness-tnp", "_tcp", nullptr, name_.c_str());
  }
  if (error == ESP_OK) ESP_LOGI(TAG, "Advertising DirCon as '%s' on TCP %u", name_.c_str(), port_);
  else ESP_LOGW(TAG, "Could not advertise '%s': %s; retrying", name_.c_str(), esp_err_to_name(error));
  return error == ESP_OK;
}
void Dircon::loop() {
  if (!network::is_connected()) { on_shutdown(); return; }
  if (!instance_named_ && millis() - last_name_attempt_ >= 5000) {
    last_name_attempt_ = millis();
    instance_named_ = advertise_();
  }
  if (cycling_ && instance_named_ && millis() - last_cycling_announcement_ >= 5000) {
    last_cycling_announcement_ = millis();
    char hostname[65];
    if (mdns_hostname_get(hostname) == ESP_OK) {
      auto mac = identity_mac_();
      for (const auto &ip : network::get_ip_addresses()) {
        if (!ip.is_set() || !ip.is_ip4()) continue;
        auto raw = static_cast<ip_addr_t>(ip);
        auto ipv4 = ntohl(ip4_addr_get_u32(ip_2_ip4(&raw)));
        auto packet = cycling_mdns_announcement(name_, cycling_hostname_, port_,
            {uint8_t(ipv4 >> 24), uint8_t(ipv4 >> 16), uint8_t(ipv4 >> 8), uint8_t(ipv4)},
            {"ble-service-uuids=" + service_uuids_(),
             "serial-number=" + identity_serial_(), "mac-address=" + mac});
        if (!send_mdns_announcement(packet, ip)) {
          ESP_LOGW(TAG, "Could not send cycling discovery announcement; retrying");
        } else {
          ESP_LOGD(TAG, "Sent separate cycling PTR answer with SRV/TXT/A additional records");
        }
        break;
      }
    }
  }
  if (listener_ < 0) {
    if (millis() - last_listen_attempt_ < 5000) return;
    last_listen_attempt_ = millis();
    if (!listen_()) { ESP_LOGW(TAG, "Could not open listener; retrying"); return; }
  }
  int fd = accept(listener_, nullptr, nullptr);
  if (fd >= 0) {
    bool accepted = false;
    for (auto &client : clients_) if (client.fd < 0) {
      if (fcntl(fd, F_SETFL, O_NONBLOCK) < 0) break;
      int one = 1;
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
      client.fd = fd;
      accepted = true;
      ESP_LOGI(TAG, "TCP %u (%s): network client connected", port_, name_.c_str());
      break;
    }
    if (!accepted) ::close(fd);
  }
  for (size_t i = 0; i < clients_.size(); ++i) {
    auto &client = clients_[i];
    if (client.fd < 0) continue;
    uint8_t bytes[512];
    int count = recv(client.fd, bytes, sizeof(bytes), 0);
    if (count == 0 || (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) { close_(i); continue; }
    if (count > 0 && !client.decoder.push(bytes, count)) { close_(i); continue; }
    Packet request;
    int state;
    unsigned processed = 0;
    while (client.fd >= 0 && processed++ < 8 && (state = client.decoder.next(request)) != 0) {
      if (state < 0) { close_(i); break; }
      current_client_ = i;
      auto reply = protocol_.handle(client.session, request);
      ESP_LOGD(TAG, "TCP %u client %u: type=%u seq=%u status=%u data=%s",
               port_, static_cast<unsigned>(i), request.type, request.sequence, reply.status,
               format_hex_pretty(request.payload).c_str());
      if (request.type == 3) {
        ESP_LOGD(TAG, "Client %u: read reply=%s", static_cast<unsigned>(i), format_hex_pretty(reply.payload).c_str());
      }
      current_client_ = -1;
      if (!queue_(client, reply)) { close_(i); break; }
      if (reply.status == 0 && request.type == 4 && request.payload.size() >= 17) {
        UUID id;
        std::copy_n(request.payload.begin(), 16, id.begin());
        if ((id == uuid(0x2AD9) || id == uuid(0x2A55) || id == wahoo_uuid(0xe03e)) &&
            client.session.subscribed(id)) notify_(client, id);
        // Machine status changes go to every subscriber, not only the writer.
        if (cycling_ && controllable_ && id == uuid(0x2AD9))
          for (auto &other : clients_)
            if (other.fd >= 0 && other.session.subscribed(uuid(0x2ADA))) notify_(other, uuid(0x2ADA));
      }
    }
    if (client.fd >= 0 && !flush_(client)) close_(i);
  }
  if (ride_only_) {
    bool was_connected = zwift_ride_.connected();
    zwift_ride_.update(millis());
    ZwiftRideController::Notification notification;
    while (zwift_ride_.next(notification)) {
      if (notification.id == ZwiftRideController::sync_tx())
        ESP_LOGD(TAG, "Zwift Ride reply: %s", format_hex_pretty(notification.value).c_str());
      for (size_t i = 0; i < clients_.size(); ++i)
        if (clients_[i].fd >= 0 && clients_[i].session.subscribed(notification.id) &&
            !queue_(clients_[i], Protocol::notification(notification.id, notification.value))) close_(i);
    }
    if (!was_connected && zwift_ride_.connected()) ESP_LOGI(TAG, "Zwift Ride controller connected");
  }
  if (has_clients() && millis() - last_poll_ >= 1000) {
    last_poll_ = millis();
    poll_trigger_.trigger();
    for (auto &client : clients_) if (client.fd >= 0) {
      current_client_ = static_cast<int>(&client - clients_.data());
      if (client.session.subscribed(wahoo_uuid(0xe03d))) {
        notify_(client, wahoo_uuid(0xe03d));
        if (client.fd >= 0 && !queue_(client, Protocol::notification(wahoo_uuid(0xe03d), Bytes(4, 0))))
          close_(static_cast<size_t>(current_client_));
      }
      // Only measurements are repeated. Control replies are emitted once above.
      auto subscriptions = client.session.subscriptions;
      for (const auto &id : subscriptions) {
        if (id == uuid(0x2AD9) || id == uuid(0x2A55) || id == wahoo_uuid(0xe03e) ||
            id == wahoo_uuid(0xe03d) || id == wahoo_uuid(0xe002) || id == wahoo_uuid(0xe004) ||
            id == wahoo_uuid(0xe03b) || id == wahoo_uuid(0xe040) ||
            id == wahoo_uuid(0xe023) || id == wahoo_uuid(0xe018) || (cycling_ && id == uuid(0x2ADA)) ||
            id == ZwiftRideController::async_tx() || id == ZwiftRideController::sync_tx()) continue;
        if (client.fd >= 0) notify_(client, id);
      }
      current_client_ = -1;
    }
  }
}
}  // namespace esphome::dircon
