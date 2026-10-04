#include "sdk_config.h"
#include "nrf.h"
#include "nrf_sdm.h"
#include "nrf_soc.h"
#include "ant_interface.h"
#include "ant_sdm.h"
#include "nrfx_uart.h"
#include "telemetry.h"
#include <stdio.h>

#if BRIDGE_HR_DEVICE_ID < 1 || BRIDGE_HR_DEVICE_ID > 65535 || BRIDGE_FOOTPOD_DEVICE_ID < 1 || BRIDGE_FOOTPOD_DEVICE_ID > 65535
#error "Configure valid HR and footpod ANT device IDs"
#endif
#if BRIDGE_CADENCE_DEVICE_ID < 0 || BRIDGE_CADENCE_DEVICE_ID > 65535 || BRIDGE_CADENCE_DEVICE_ID == BRIDGE_FOOTPOD_DEVICE_ID
#error "Cadence ID must be zero or a valid external SDM device ID"
#endif

static const nrfx_uart_t uart = NRFX_UART_INSTANCE(0);
static uint8_t rx_byte, tx_buffer[160];
static volatile bool tx_busy;
static volatile uint16_t rx_head, rx_tail;
static volatile bool rx_overflow;
static uint8_t rx_ring[256];
static bridge_state_t state;
static ant_sdm_profile_t footpod;
static uint16_t hr_sequence, cadence_sequence;
static uint32_t last_cadence_ms, broadcast_failures, frames, stale_events;
static bool cadence_valid;
static char pending_hr[64], pending_cadence[64];
static bool hr_pending, cadence_pending;
SDM_SENS_CHANNEL_CONFIG_DEF(footpod, 0, 1, BRIDGE_FOOTPOD_DEVICE_ID, 0);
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
static void uart_event(nrfx_uart_event_t const *event, void *context) {
  (void)context;
  if (event->type == NRFX_UART_EVT_TX_DONE) { tx_busy = false; return; }
  if (event->type == NRFX_UART_EVT_RX_DONE) {
    uint16_t next = (rx_head + 1) & 255;
    if (next == rx_tail) rx_overflow = true;
    else { rx_ring[rx_head] = rx_byte; rx_head = next; }
  }
  if (event->type == NRFX_UART_EVT_RX_DONE || event->type == NRFX_UART_EVT_ERROR)
    nrfx_uart_rx(&uart, &rx_byte, 1);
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

static void receive_channel(uint8_t channel, uint16_t device, uint8_t type, uint16_t period) {
  check(sd_ant_channel_assign(channel, CHANNEL_TYPE_SLAVE, 0, 0));
  check(sd_ant_channel_id_set(channel, device, type, 0));
  check(sd_ant_channel_radio_freq_set(channel, 57));
  check(sd_ant_channel_period_set(channel, period));
  // Search at low priority so a missing HRM cannot starve footpod TX.
  check(sd_ant_channel_rx_search_timeout_set(channel, 0));
  check(sd_ant_channel_low_priority_rx_search_timeout_set(channel, 255));
  check(sd_ant_channel_open(channel));
}
static void radio_setup(void) {
  nrf_clock_lf_cfg_t clock = { .source = NRF_CLOCK_LF_SRC_XTAL, .accuracy = NRF_CLOCK_LF_ACCURACY_20_PPM };
  check(sd_softdevice_enable(&clock, fault, ANT_LICENSE_KEY));
  static uint8_t ant_memory[ANT_ENABLE_GET_REQUIRED_SPACE(3, 0, 0, 32)] __attribute__((aligned(4)));
  ANT_ENABLE config = { .ucTotalNumberOfChannels = 3, .ucNumberOfEncryptedChannels = 0,
      .usNumberOfEvents = 32, .pucMemoryBlockStartLocation = ant_memory,
      .usMemoryBlockByteSize = sizeof(ant_memory) };
  check(sd_ant_enable(&config));
  static const uint8_t network_key[8] = BRIDGE_NETWORK_KEY;
  check(sd_ant_network_address_set(0, network_key));
  check(ant_sdm_sens_init(&footpod, SDM_SENS_CHANNEL_CONFIG(footpod), SDM_SENS_PROFILE_CONFIG(footpod)));
  footpod.page_80 = ANT_COMMON_page80(1, 255, 1);
  footpod.page_81 = ANT_COMMON_page81(1, 0, BRIDGE_FOOTPOD_DEVICE_ID);
  footpod.SDM_PROFILE_capabilities.time_is_valid = true;
  footpod.SDM_PROFILE_capabilities.distance_is_valid = true;
  footpod.SDM_PROFILE_capabilities.speed_is_valid = true;
  footpod.SDM_PROFILE_status.location = ANT_SDM_LOCATION_OTHER;
  check(ant_sdm_sens_open(&footpod));
  receive_channel(1, BRIDGE_HR_DEVICE_ID, 120, 8070);
  if (BRIDGE_CADENCE_DEVICE_ID) receive_channel(2, BRIDGE_CADENCE_DEVICE_ID, 124, 8134);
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
        if (bridge_tm_parse(line, &frame)) { bridge_update(&state, &frame, now); ++frames; }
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
    if (event.channel == 0) {
      ant_sdm_sens_evt_handler(&event, &footpod);
      if (event.event == EVENT_TRANSFER_TX_FAILED) ++broadcast_failures;
    } else if (event.event == EVENT_CHANNEL_CLOSED) {
      check(sd_ant_channel_open(event.channel));
    } else if (event.event == EVENT_RX) {
      uint8_t *data = event.message.ANT_MESSAGE_aucPayload;
      if (event.channel == 1 && data[7]) {
        snprintf(pending_hr, sizeof(pending_hr), "[HR:%u:%u:%u]\n", BRIDGE_HR_DEVICE_ID, data[7], hr_sequence);
        hr_pending = true;
      } else if (event.channel == 2 && (data[0] == 2 || data[0] == 3)) {
        ant_sdm_page2_data_t page = DEFAULT_ANT_SDM_PAGE2();
        ant_sdm_page_2_decode(data + 1, &page);
        state.cadence16 = page.cadence;
        cadence_valid = true; last_cadence_ms = now;
        // Standard SDM cadence is strides/minute; UART uses total steps/minute.
        unsigned cadence10 = ((uint32_t)page.cadence * 20 + 8) / 16;
        snprintf(pending_cadence, sizeof(pending_cadence), "[CAD:%u:%u:%u]\n", BRIDGE_CADENCE_DEVICE_ID, cadence10, cadence_sequence);
        cadence_pending = true;
      }
    }
  }
}
int main(void) {
  nrfx_uart_config_t config = NRFX_UART_DEFAULT_CONFIG;
  config.pseltxd = 43;  // XIAO D6, P1.11
  config.pselrxd = 44;  // XIAO D7, P1.12
  check(nrfx_uart_init(&uart, &config, uart_event));
  check(nrfx_uart_rx(&uart, &rx_byte, 1));
  NRF_WDT->CRV = 5 * 32768;
  NRF_WDT->RREN = 1;
  NRF_WDT->TASKS_START = 1;
  radio_setup();
  NRF_RTC2->PRESCALER = 31;
  NRF_RTC2->TASKS_START = 1;
  char boot[128];
  snprintf(boot, sizeof(boot), "[ANT BOOT node_start=ok hr_device=%u cadence_device=%u footpod_device=%u]\n",
           BRIDGE_HR_DEVICE_ID, BRIDGE_CADENCE_DEVICE_ID, BRIDGE_FOOTPOD_DEVICE_ID);
  send_line(boot);
  uint32_t tick = 0, diagnostic = 0;
  bool was_stale = true;
  while (true) {
    NRF_WDT->RR[0] = WDT_RR_RR_Reload;
    uint32_t now = milliseconds();
    read_uart(now);
    if (now - tick >= 20) { tick = now; update_footpod(now); }
    ant_events(now);
    if (hr_pending && send_line(pending_hr)) { hr_pending = false; ++hr_sequence; }
    if (cadence_pending && send_line(pending_cadence)) { cadence_pending = false; ++cadence_sequence; }
    bool stale = bridge_stale(&state, now);
    if (stale && !was_stale) ++stale_events;
    was_stale = stale;
    if (now - diagnostic >= 5000) {
      diagnostic = now;
      char line[160];
      snprintf(line, sizeof(line), "[ANT%s frames=%lu stale_events=%lu event=%lu broadcast_failures=%lu]\n",
               stale ? " STALE" : "", (unsigned long)frames, (unsigned long)stale_events,
               (unsigned long)stale_events, (unsigned long)broadcast_failures);
      send_line(line);
    }
  }
}
