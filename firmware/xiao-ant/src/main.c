#include "sdk_config.h"
#include "nrf.h"
#include "nrf_sdm.h"
#include "nrf_soc.h"
#include "ant_interface.h"
#include "ant_sdm.h"
#include "nrfx_uart.h"
#include "telemetry.h"
#include <stdio.h>

// Roles and device IDs come from ESP32 over UART ([CFG:...]), so every board
// runs the same image. No channel opens before the first configuration.
// Channels: 0 footpod TX, 1 HR RX, 2 SDM cadence RX, 3 bicycle power RX,
// 4 background scan (any device).
#define BRIDGE_CHANNELS 5
#define SDM_TYPE 124

static const nrfx_uart_t uart = NRFX_UART_INSTANCE(0);
static uint8_t rx_bytes[2], tx_buffer[200];
static volatile bool tx_busy;
static volatile uint16_t rx_head, rx_tail;
static volatile bool rx_overflow;
static uint8_t rx_ring[256];
static bridge_state_t state;
static ant_sdm_profile_t footpod;
static uint16_t hr_sequence, cadence_sequence, power_sequence;
static power_state_t power_state;
static uint32_t last_cadence_ms, broadcast_failures, frames, stale_events;
static uint32_t last_line_ms, last_uart_reset_ms, uart_resets;
static bool cadence_valid;
static char pending_hr[64], pending_cadence[64], pending_power[64], pending_config[96];
static char pending_battery[32], pending_scan[64];
static bool hr_pending, cadence_pending, power_pending, config_pending, battery_pending, scan_pending;
// Last RSSI per channel (dBm) from extended messages, for diagnostics.
static int8_t last_rssi[BRIDGE_CHANNELS];
static uint32_t rssi_ms[BRIDGE_CHANNELS], battery_ms;
static int16_t last_battery = -1;
static scan_table_t scan_table;
static bridge_config_t roles_config;
// Per channel: assigned once, currently open, close requested, the device ID
// it was opened with (0 = wildcard) and the master a wildcard paired with.
static bool assigned[BRIDGE_CHANNELS], is_open[BRIDGE_CHANNELS], closing[BRIDGE_CHANNELS];
static uint16_t requested[BRIDGE_CHANNELS], paired[BRIDGE_CHANNELS];
// The device number is set per configuration before the channel opens.
SDM_SENS_CHANNEL_CONFIG_DEF(footpod, 0, 1, 1, 0);
static void footpod_event(ant_sdm_profile_t *profile, ant_sdm_evt_t event) { (void)profile; (void)event; }
SDM_SENS_PROFILE_CONFIG_DEF(footpod, ANT_SDM_PAGE_2, footpod_event);

static uint32_t milliseconds(void) {
  static uint32_t previous, elapsed_ms, remainder;
  uint32_t current = NRF_RTC2->COUNTER;
  uint64_t scaled = (uint64_t)((current - previous) & 0xffffff) * 1000 + remainder;
  previous = current;
  elapsed_ms += scaled / 1024;
  remainder = scaled % 1024;
  return elapsed_ms;
}
static bool send_line(const char *line) {
  if (tx_busy || strlen(line) > sizeof(tx_buffer)) return false;
  size_t length = strlen(line);
  memcpy(tx_buffer, line, length);
  tx_busy = true;
  if (nrfx_uart_tx(&uart, tx_buffer, length) != NRFX_SUCCESS) { tx_busy = false; return false; }
  return true;
}
// Two one-byte buffers keep one always armed; an error drops both.
static void uart_arm(void) {
  nrfx_uart_rx(&uart, &rx_bytes[0], 1);
  nrfx_uart_rx(&uart, &rx_bytes[1], 1);
}
static void uart_event(nrfx_uart_event_t const *event, void *context) {
  (void)context;
  if (event->type == NRFX_UART_EVT_TX_DONE) { tx_busy = false; return; }
  if (event->type == NRFX_UART_EVT_RX_DONE) {
    uint16_t next = (rx_head + 1) & 255;
    if (next == rx_tail) rx_overflow = true;
    else { rx_ring[rx_head] = *event->data.rxtx.p_data; rx_head = next; }
    nrfx_uart_rx(&uart, event->data.rxtx.p_data, 1);
  } else if (event->type == NRFX_UART_EVT_ERROR) {
    uart_arm();
  }
}
static void uart_start(void) {
  nrfx_uart_config_t config = NRFX_UART_DEFAULT_CONFIG;
  config.pseltxd = 43;  // XIAO D6, P1.11
  config.pselrxd = 44;  // XIAO D7, P1.12
  if (nrfx_uart_init(&uart, &config, uart_event) != NRFX_SUCCESS) return;
  // Keep the receiver running between bytes: without this the driver stops
  // RX after every byte, and bytes arriving while the SoftDevice blocks our
  // interrupt were lost until reception fell out of step for good.
  nrfx_uart_rx_enable(&uart);
  uart_arm();
}
static void fault(uint32_t id, uint32_t pc, uint32_t info) {
  (void)id; (void)pc; (void)info;
  NVIC_SystemReset();
}
static void check(uint32_t result) {
  if (result != NRF_SUCCESS) {
    char line[64];
    snprintf(line, sizeof(line), "[ANT BOOT error=0x%08lx]\n", (unsigned long)result);
    send_line(line);
    // Do not run a partially configured radio.
    while (true) {}
  }
}
void app_error_handler(uint32_t error, uint32_t line, const uint8_t *file) { (void)line; (void)file; check(error); }
void app_error_handler_bare(uint32_t error) { check(error); }
void app_error_fault_handler(uint32_t id, uint32_t pc, uint32_t info) { fault(id, pc, info); }
void assert_nrf_callback(uint16_t line, const uint8_t *file) { (void)line; (void)file; check(1); }

static void assign_receiver(uint8_t channel, uint16_t period, uint8_t ext_assign) {
  check(sd_ant_channel_assign(channel, CHANNEL_TYPE_SLAVE, 0, ext_assign));
  check(sd_ant_channel_radio_freq_set(channel, 57));
  check(sd_ant_channel_period_set(channel, period));
  // Search at low priority so a missing HRM cannot starve footpod TX.
  check(sd_ant_channel_rx_search_timeout_set(channel, 0));
  check(sd_ant_channel_low_priority_rx_search_timeout_set(channel, 255));
}
static uint16_t chip_footpod_id(void) {
  uint16_t id = (uint16_t)(NRF_FICR->DEVICEID[0] ^ (NRF_FICR->DEVICEID[0] >> 16));
  return id ? id : 1;
}
static bool wanted(uint8_t channel, uint16_t *device) {
  static const uint8_t roles[BRIDGE_CHANNELS] = {BRIDGE_ROLE_FOOTPOD, BRIDGE_ROLE_HR, BRIDGE_ROLE_CADENCE,
                                                 BRIDGE_ROLE_POWER, BRIDGE_ROLE_SCAN};
  const uint16_t ids[BRIDGE_CHANNELS] = {roles_config.footpod ? roles_config.footpod : chip_footpod_id(), roles_config.hr,
                                         roles_config.cadence, roles_config.power, 0};
  *device = ids[channel];
  return roles_config.roles & roles[channel];
}
static uint16_t current_id(uint8_t channel) {
  uint16_t device = 0;
  uint8_t type, transmission;
  if (assigned[channel]) check(sd_ant_channel_id_get(channel, &device, &type, &transmission));
  return device;
}
// Moves one channel toward the configuration. Closing is asynchronous: the
// channel reopens with its new ID on EVENT_CHANNEL_CLOSED.
static void sync_channel(uint8_t channel) {
  uint16_t device;
  bool enable = wanted(channel, &device);
  if (closing[channel]) return;
  if (is_open[channel]) {
    if (enable && requested[channel] == device) return;
    // Wrong state: the channel already closed itself; its close event follows.
    uint32_t result = sd_ant_channel_close(channel);
    if (result != NRF_ANT_ERROR_CHANNEL_IN_WRONG_STATE) check(result);
    closing[channel] = true;
    return;
  }
  if (!enable) return;
  if (channel == 0) {
    if (!assigned[0]) {
      check(ant_sdm_sens_init(&footpod, SDM_SENS_CHANNEL_CONFIG(footpod), SDM_SENS_PROFILE_CONFIG(footpod)));
      footpod.page_80 = ANT_COMMON_page80(1, 255, 1);
      footpod.SDM_PROFILE_capabilities.time_is_valid = true;
      footpod.SDM_PROFILE_capabilities.distance_is_valid = true;
      footpod.SDM_PROFILE_capabilities.speed_is_valid = true;
      footpod.SDM_PROFILE_status.location = ANT_SDM_LOCATION_OTHER;
    }
    footpod.page_81 = ANT_COMMON_page81(1, 0, device);
    check(sd_ant_channel_id_set(0, device, SDM_TYPE, 1));
    check(ant_sdm_sens_open(&footpod));
  } else {
    // Device type 0 on the scan channel is a wildcard for any device type.
    static const uint8_t types[BRIDGE_CHANNELS] = {0, 120, SDM_TYPE, 11, 0};
    // ANT+ Bicycle Power (device type 11) broadcasts at 8182/32768 s.
    static const uint16_t periods[BRIDGE_CHANNELS] = {0, 8070, 8134, 8182, 8192};
    // The scan channel keeps searching in the background instead of locking
    // on to the first device, so it reports every device it hears.
    if (!assigned[channel]) assign_receiver(channel, periods[channel], channel == 4 ? EXT_PARAM_ALWAYS_SEARCH : 0);
    check(sd_ant_channel_id_set(channel, device, types[channel], 0));
    check(sd_ant_channel_open(channel));
  }
  requested[channel] = device;
  assigned[channel] = is_open[channel] = true;
}
static void apply_config(const bridge_config_t *next) {
  // ESP32 repeats the configuration periodically; only changes are acknowledged.
  bool changed = next->roles != roles_config.roles || next->hr != roles_config.hr || next->cadence != roles_config.cadence ||
                 next->power != roles_config.power || next->footpod != roles_config.footpod;
  roles_config = *next;
  for (uint8_t channel = 0; channel < BRIDGE_CHANNELS; ++channel) sync_channel(channel);
  if (changed) {
    uint16_t footpod_device;
    bool footpod_on = wanted(0, &footpod_device);
    snprintf(pending_config, sizeof(pending_config), "[ANT CFG roles=%02X hr=%u cadence=%u power=%u footpod=%u]\n",
             roles_config.roles, roles_config.hr, roles_config.cadence, roles_config.power, footpod_on ? footpod_device : 0);
    config_pending = true;
  }
}
// Reported device: the configured ID, or for a wildcard the paired master's.
static uint16_t source_id(uint8_t channel, uint16_t configured) {
  if (configured) return configured;
  if (!paired[channel]) paired[channel] = current_id(channel);
  return paired[channel];
}
static void radio_setup(void) {
  nrf_clock_lf_cfg_t clock = { .source = NRF_CLOCK_LF_SRC_XTAL, .accuracy = NRF_CLOCK_LF_ACCURACY_20_PPM };
  check(sd_softdevice_enable(&clock, fault, ANT_LICENSE_KEY));
  // Keep the crystal running: on the internal RC oscillator 115200 baud
  // drifts enough to corrupt UART bytes.
  check(sd_clock_hfclk_request());
  static uint8_t ant_memory[ANT_ENABLE_GET_REQUIRED_SPACE(BRIDGE_CHANNELS, 0, 0, 32)] __attribute__((aligned(4)));
  ANT_ENABLE config = { .ucTotalNumberOfChannels = BRIDGE_CHANNELS, .ucNumberOfEncryptedChannels = 0,
      .usNumberOfEvents = 32, .pucMemoryBlockStartLocation = ant_memory,
      .usMemoryBlockByteSize = sizeof(ant_memory) };
  check(sd_ant_enable(&config));
  static const uint8_t network_key[8] = BRIDGE_NETWORK_KEY;
  check(sd_ant_network_address_set(0, network_key));
  // Received messages carry the sender's channel ID and RSSI.
  check(sd_ant_lib_config_set(ANT_LIB_CONFIG_MESG_OUT_INC_DEVICE_ID | ANT_LIB_CONFIG_MESG_OUT_INC_RSSI));
}
static void read_uart(uint32_t now) {
  static char line[64];
  static size_t length;
  static bool dropping;
  if (rx_overflow) { rx_overflow = false; dropping = true; length = 0; }
  while (rx_tail != rx_head) {
    uint8_t c = rx_ring[rx_tail];
    rx_tail = (rx_tail + 1) & 255;
    if (c == '\n') {
      if (!dropping) {
        line[length] = 0;
        tm_frame_t frame;
        bridge_config_t next;
        if (bridge_tm_parse(line, &frame)) { bridge_update(&state, &frame, now); ++frames; last_line_ms = now; }
        else if (bridge_config_parse(line, &next)) { apply_config(&next); last_line_ms = now; }
      }
      dropping = false; length = 0;
    } else if (c != '\r') {
      if (length < sizeof(line) - 1 && !dropping) line[length++] = c;
      else dropping = true;
    }
  }
}
static void update_footpod(uint32_t now) {
  bridge_tick(&state, now);
  if (cadence_valid && now - last_cadence_ms > 5000) { cadence_valid = false; state.cadence16 = 0; }
  footpod.SDM_PROFILE_speed = bridge_speed256(&state, now);
  footpod.SDM_PROFILE_distance = state.distance16;
  footpod.SDM_PROFILE_time = (uint16_t)(state.time_ms / 5);
  footpod.SDM_PROFILE_cadence = bridge_stale(&state, now) || !state.latest.speed ? 0 : state.cadence16;
  footpod.SDM_PROFILE_strides = state.strides_scaled / (16U * 60000U);
  footpod.SDM_PROFILE_capabilities.cadency_is_valid = cadence_valid;
  footpod.SDM_PROFILE_status.state = footpod.SDM_PROFILE_speed ? ANT_SDM_USE_STATE_ACTIVE : ANT_SDM_USE_STATE_INACTIVE;
}
static void ant_events(uint32_t now) {
  ant_evt_t event;
  for (unsigned i = 0; i < 16; ++i) {
    uint32_t result = sd_ant_event_get(&event.channel, &event.event, event.message.aucMessage);
    if (result == NRF_ERROR_NOT_FOUND) return;
    check(result);
    if (event.channel >= BRIDGE_CHANNELS) continue;
    if (event.event == EVENT_CHANNEL_CLOSED) {
      // Search timeout or reconfiguration: reopen if the role is still wanted.
      is_open[event.channel] = closing[event.channel] = false;
      paired[event.channel] = 0;
      if (event.channel == 3) power_state.seen = false;
      sync_channel(event.channel);
    } else if (event.channel == 0) {
      ant_sdm_sens_evt_handler(&event, &footpod);
      if (event.event == EVENT_TRANSFER_TX_FAILED) ++broadcast_failures;
    } else if (event.event == EVENT_RX) {
      uint8_t *data = event.message.ANT_MESSAGE_aucPayload;
      bridge_ext_t ext = bridge_ext_parse(event.message.ANT_MESSAGE_ucExtMesgBF, event.message.ANT_MESSAGE_aucExtData);
      if (ext.has_rssi) { last_rssi[event.channel] = ext.rssi; rssi_ms[event.channel] = now; }
      uint8_t battery;
      if (event.channel == 1 && bridge_hr_battery(data, &battery) &&
          (battery != last_battery || now - battery_ms >= 60000) && !battery_pending) {
        last_battery = battery;
        battery_ms = now;
        snprintf(pending_battery, sizeof(pending_battery), "[HRB:%u:%u]\n", source_id(1, roles_config.hr), battery);
        battery_pending = true;
      }
      if (event.channel == 4) {
        if (ext.has_id && !scan_pending && bridge_scan_should_report(&scan_table, ext.device, ext.type, now)) {
          snprintf(pending_scan, sizeof(pending_scan), "[SCAN:%u:%u:%u:%d:%02X%02X%02X%02X%02X%02X%02X%02X]\n",
                   ext.device, ext.type, ext.transmission, ext.has_rssi ? ext.rssi : 0,
                   data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7]);
          scan_pending = true;
        }
      } else if (event.channel == 1 && data[7]) {
        snprintf(pending_hr, sizeof(pending_hr), "[HR:%u:%u:%u]\n", source_id(1, roles_config.hr), data[7], hr_sequence);
        hr_pending = true;
      } else if (event.channel == 2 && (data[0] == 2 || data[0] == 3)) {
        ant_sdm_page2_data_t page = DEFAULT_ANT_SDM_PAGE2();
        ant_sdm_page_2_decode(data + 1, &page);
        state.cadence16 = page.cadence;
        cadence_valid = true; last_cadence_ms = now;
        // Standard SDM cadence is strides/minute; UART uses total steps/minute.
        unsigned cadence10 = ((uint32_t)page.cadence * 20 + 8) / 16;
        snprintf(pending_cadence, sizeof(pending_cadence), "[CAD:%u:%u:%u]\n", source_id(2, roles_config.cadence), cadence10, cadence_sequence);
        cadence_pending = true;
      } else if (event.channel == 3) {
        power_report_t report;
        if (bridge_power_page(&power_state, data, now, &report)) {
          snprintf(pending_power, sizeof(pending_power), "[PWR:%u:%u:%u:%u]\n",
                   source_id(3, roles_config.power), report.watts, report.cadence, power_sequence);
          power_pending = true;
        }
      }
    }
  }
}
int main(void) {
  uart_start();
  NRF_WDT->CRV = 5 * 32768;
  NRF_WDT->RREN = 1;
  NRF_WDT->TASKS_START = 1;
  radio_setup();
  NRF_RTC2->PRESCALER = 31;
  NRF_RTC2->TASKS_START = 1;
  // ESP32 answers BOOT with the configuration.
  send_line("[ANT BOOT node_start=ok config=waiting]\n");
  uint32_t tick = 0, diagnostic = 0;
  bool was_stale = true;
  while (true) {
    NRF_WDT->RR[0] = WDT_RR_RR_Reload;
    uint32_t now = milliseconds();
    read_uart(now);
    // ESP32 sends a valid line at least every 5 s (configuration), on the
    // treadmill every 0.7 s: silence means reception is stuck, so restart it.
    if (now - last_line_ms > 6000 && now - last_uart_reset_ms > 6000) {
      last_uart_reset_ms = now;
      ++uart_resets;
      nrfx_uart_uninit(&uart);
      tx_busy = false;
      uart_start();
    }
    if (is_open[0] && now - tick >= 20) { tick = now; update_footpod(now); }
    ant_events(now);
    if (hr_pending && send_line(pending_hr)) { hr_pending = false; ++hr_sequence; }
    if (cadence_pending && send_line(pending_cadence)) { cadence_pending = false; ++cadence_sequence; }
    if (power_pending && send_line(pending_power)) { power_pending = false; ++power_sequence; }
    if (config_pending && send_line(pending_config)) config_pending = false;
    if (battery_pending && send_line(pending_battery)) battery_pending = false;
    if (scan_pending && send_line(pending_scan)) scan_pending = false;
    bool stale = bridge_stale(&state, now);
    if (stale && !was_stale) ++stale_events;
    was_stale = stale;
    if (now - diagnostic >= 5000) {
      diagnostic = now;
      // Channel states (0 off, 1 assigned, 2 searching, 3 tracking) and the
      // receive channels' recent RSSI, to tell missing devices from weak links.
      char status[BRIDGE_CHANNELS + 1], rssi[48];
      size_t used = 0;
      for (uint8_t c = 0; c < BRIDGE_CHANNELS; ++c) {
        uint8_t channel_status = 0;
        if (assigned[c]) check(sd_ant_channel_status_get(c, &channel_status));
        status[c] = (char)('0' + (channel_status & STATUS_CHANNEL_STATE_MASK));
        if (c == 0) continue;
        bool fresh = rssi_ms[c] && now - rssi_ms[c] < 10000;
        used += snprintf(rssi + used, sizeof(rssi) - used, fresh ? "%s%d" : "%s-", c > 1 ? "," : "", last_rssi[c]);
      }
      status[BRIDGE_CHANNELS] = 0;
      char line[200];
      snprintf(line, sizeof(line),
               "[ANT%s frames=%lu stale_events=%lu event=%lu broadcast_failures=%lu roles=%02X uart_resets=%lu"
               " ch_status=%s rssi=%s]\n",
               stale ? " STALE" : "", (unsigned long)frames, (unsigned long)stale_events,
               (unsigned long)stale_events, (unsigned long)broadcast_failures, roles_config.roles,
               (unsigned long)uart_resets, status, rssi);
      send_line(line);
    }
  }
}
