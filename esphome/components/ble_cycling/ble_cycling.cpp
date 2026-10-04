#include "ble_cycling.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"

namespace esphome::ble_cycling {
static const char *const TAG = "ble_cycling";
void BleCycling::dump_config() { ESP_LOGCONFIG(TAG, "Favero BLE Cycling Power receiver: %s", parent()->address_str()); }
void BleCycling::publish_() {
  if (power_sensor_) power_sensor_->publish_state(state_.power(millis()));
  if (cadence_sensor_) cadence_sensor_->publish_state(state_.cadence(millis()));
}
void BleCycling::loop() {
  if (millis() - published_ < 1000) return;
  published_ = millis();
  publish_();
}
void BleCycling::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t,
                                    esp_ble_gattc_cb_param_t *param) {
  switch (event) {
    case ESP_GATTC_DISCONNECT_EVT:
    case ESP_GATTC_CLOSE_EVT:
      handle_ = 0;
      state_.disconnect();
      publish_();
      ESP_LOGI(TAG, "Pedal disconnected; cycling measurements expired");
      break;
    case ESP_GATTC_SEARCH_CMPL_EVT: {
      auto *characteristic = parent()->get_characteristic(0x1818, 0x2a63);
      if (!characteristic) {
        ESP_LOGW(TAG, "Cycling Power Measurement 1818/2A63 not found");
        break;
      }
      handle_ = characteristic->handle;
      auto status = parent()->register_for_notify(handle_);
      if (status != ESP_OK) ESP_LOGW(TAG, "Could not subscribe to pedal: %d", status);
      break;
    }
    case ESP_GATTC_REG_FOR_NOTIFY_EVT:
      if (param->reg_for_notify.handle == handle_ && param->reg_for_notify.status == ESP_GATT_OK) {
        node_state = esp32_ble_tracker::ClientState::ESTABLISHED;
        ESP_LOGI(TAG, "Subscribed to Favero power and crank cadence");
      }
      break;
    case ESP_GATTC_NOTIFY_EVT:
      if (handle_ != 0 && param->notify.handle == handle_) {
        Bytes data(param->notify.value, param->notify.value + param->notify.value_len);
        bool first = !state_.fresh(millis());
        if (!state_.accept(data, millis())) {
          ESP_LOGW(TAG, "Rejected malformed Cycling Power packet (%u bytes)", static_cast<unsigned>(param->notify.value_len));
          break;
        }
        if (first || millis() - logged_ >= 5000) {
          logged_ = millis();
          ESP_LOGI(TAG, "Power %.0f W, cycling cadence %.1f RPM", state_.power(millis()), state_.cadence(millis()));
          ESP_LOGD(TAG, "Cycling Power raw: %s", format_hex_pretty(data).c_str());
        }
        publish_();
      }
      break;
    default:
      break;
  }
}
}  // namespace esphome::ble_cycling
