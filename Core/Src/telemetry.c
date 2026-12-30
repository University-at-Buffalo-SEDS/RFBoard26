#include "board_clock_us.h"
#include "rf_sedsnet_links.h"
#include "can_tx_queue.h"
#include "board_commissioning.h"

#ifdef TELEMETRY_ENABLED
extern int telemetry_router_enter(void);
extern int telemetry_router_leave(void);
#endif
#include "can_tx_queue.h"
#include "board_health.h"
#ifdef TELEMETRY_USE_TLSF
#include "telemetry_tlsf.h"
#endif
// telemetry.c
#include "telemetry.h"
#include "telemetry_rate.h"
#include "av_bay_underglow.h"
#include "timesync_step_policy.h"
#include "radio_turn_grid.h"
#include "flight_state_cache.h"
#include "board_recovery_transport.h"
#include "board_recovery_floor.h"
#include "network_stamp.h"
#include "sim_network_probe.h"
#include "board_can_priority.h"
#include "ota_stream.h"

#include "app_threadx.h"
#include "can_bus.h"
#include "radio.h"
#include "sedsnet_config.h"
#ifdef TELEMETRY_ENABLED
#include <seds/corelib.h> /* SAFETY, LOG (docs/corelib.md) */
#endif
#include "board_packet_store.h"
#include "stm32g4xx_hal.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "rf_stdio.h"

#ifndef TELEMETRY_ENABLED
static void print_data_no_telem(void *data, size_t len) {
  (void)data;
  (void)len;
}
#endif

#if defined(__GNUC__) || defined(__clang__)
#define UNUSED_FUNCTION __attribute__((unused))
#else
#define UNUSED_FUNCTION
#endif

#ifndef TELEMETRY_TIMESYNC_MASTER_PRIO
#define TELEMETRY_TIMESYNC_MASTER_PRIO (-1)
#endif

#ifndef SEDS_FIRMWARE_SIM_TEST
#define SEDS_FIRMWARE_SIM_TEST 0
#endif

#ifndef TELEMETRY_TIMESYNC_SOURCE_TIMEOUT_MS
#define TELEMETRY_TIMESYNC_SOURCE_TIMEOUT_MS 5000U
#endif

#ifndef TELEMETRY_TIMESYNC_ANNOUNCE_INTERVAL_MS
#define TELEMETRY_TIMESYNC_ANNOUNCE_INTERVAL_MS 2000U
#endif

#ifndef TELEMETRY_TIMESYNC_REQUEST_INTERVAL_MS
#define TELEMETRY_TIMESYNC_REQUEST_INTERVAL_MS 2000U
#endif

/* RF leads SEDSnet time only from GPS UTC. Its tick runs from the HSI
 * (about 1%) and is not disciplined by the receiver, so after the last valid
 * GPS date/time it keeps the source role for at most this long (worst case
 * about 0.3 s of drift), then yields to the GS as a consumer. */
#ifndef TELEMETRY_TIMESYNC_GPS_HOLDOVER_MS
#define TELEMETRY_TIMESYNC_GPS_HOLDOVER_MS 30000U
#endif

#ifndef COMMAND_TRACE_PRINTS
#define COMMAND_TRACE_PRINTS 0
#endif

#ifndef TX_TIMER_TICKS_PER_SECOND
#error "TX_TIMER_TICKS_PER_SECOND must be defined by ThreadX."
#endif

#define TELEMETRY_TIMESYNC_ROLE_CONSUMER 0U
#define TELEMETRY_TIMESYNC_ROLE_SOURCE 1U
#define TELEMETRY_FLIGHT_CAN_ID 0x101U
#define TELEMETRY_FLIGHT_HEARTBEAT_CAN_ID 0x001U

static uint32_t telemetry_flight_can_id(const uint8_t *bytes, size_t len, uint8_t priority) {
  return board_can_arbitration_id(bytes, len, priority,
      sim_probe_packed_data_type(bytes, len), (uint32_t)SEDS_DT_HEARTBEAT,
      TELEMETRY_FLIGHT_HEARTBEAT_CAN_ID);
}
#define TELEMETRY_ROUTER_RETRY_MS 500U
#define TELEMETRY_SERVICE_RETRY_MS 5000U
#define TELEMETRY_SERVICE_TIMESYNC 0x1U
#define TELEMETRY_SERVICE_OTA 0x2U
#define TELEMETRY_SERVICE_UNDERGLOW 0x4U
#define TELEMETRY_SERVICE_FLIGHT_STATE 0x8U
/* The safety types (k_telemetry_safety) were not declared urgent. */
#define TELEMETRY_SERVICE_SAFETY 0x10U
#define TELEMETRY_SERVICE_ALL 0x1FU

#ifndef RF_SEDSNET_MEMORY_POOL_SIZE
#define RF_SEDSNET_MEMORY_POOL_SIZE 34816U
#endif
#ifndef RF_SEDSNET_QUEUE_BUDGET
#define RF_SEDSNET_QUEUE_BUDGET 9984U
#endif
/* RFD serial break (S6) of the selected profile, ms. */
#ifdef RFD_PROFILE_SERIAL_BREAK_MS
#define RF_RFD_SERIAL_BREAK_MS RFD_PROFILE_SERIAL_BREAK_MS
#else
#define RF_RFD_SERIAL_BREAK_MS 10U
#endif
#ifndef RF_SEDSNET_MAX_RECENT_RX_IDS
#define RF_SEDSNET_MAX_RECENT_RX_IDS 16U
#endif
#ifndef RF_SEDSNET_STARTING_ALLOCATION
#define RF_SEDSNET_STARTING_ALLOCATION 1024U
#endif
/* At 64 kbit/s with a 40% airtime share, a 1 KiB frame blocks the
 * non-preemptible modem path for about 327 ms. Short schema chunks bound
 * that interval to about 67 ms while leaving ordinary telemetry intact. */
#define RF_RADIO_MAX_FRAME_BYTES 192U
#define RF_CAN_MAX_FRAME_BYTES CAN_TX_ALIGNED_FRAME_BYTES
/* These are side-wide receive dictionaries. Four entries cannot retain
 * the GroundStation control flows or the combined FC/PowerBoard CAN flows.
 * Keep them bounded; allocator admission still protects packet/schema work. */
#define RF_CAN_SIDE_TRANSPORT_TEMPLATES 16U
#define RF_RADIO_SIDE_TRANSPORT_TEMPLATES 16U

_Static_assert(RF_SEDSNET_QUEUE_BUDGET >=
                   (RF_SEDSNET_MAX_RECENT_RX_IDS * sizeof(uint64_t)) +
                       (2U * RF_SEDSNET_STARTING_ALLOCATION),
               "SEDSNet pool must leave space after recent IDs and initial RX/TX queues");

static uint8_t g_can_rx_subscribed = 0U;
static uint8_t g_radio_rx_subscribed = 0U;
static int32_t g_can_side_id = -1;
static int32_t g_radio_side_id = -1;
static uint8_t g_local_unix_valid = 0U;
static uint64_t g_local_unix_ms = 0ULL;
static uint32_t g_local_unix_set_ms = 0U;
static uint32_t g_router_retry_after_ms = 0U;
static uint8_t g_radio_link_seen = 0U;

extern void telemetry_memory_profile_mark(uint32_t stage);

static uint8_t g_discovery_schema_announced = 0U;
static uint32_t g_discovery_schema_retry_ms = 0U;

RouterState g_router = {.r = NULL, .created = 0U, .start_time = 0ULL};

/* Exported simulator/HIL health signals. A linked-bay test requires both a
 * remote discovery topology change and a valid SEDSNet network clock. */
#define RF_HEALTH_PROBE __attribute__((used, externally_visible))
#if SEDS_FIRMWARE_SIM_TEST
volatile uint32_t g_rf_memory_counters[16] RF_HEALTH_PROBE;
volatile uint32_t g_rf_memory_snapshot_tick RF_HEALTH_PROBE;
#endif
volatile uint32_t g_telemetry_discovery_seen RF_HEALTH_PROBE = 0U;
volatile uint32_t g_telemetry_timesync_valid RF_HEALTH_PROBE = 0U;
volatile uint32_t g_telemetry_network_ready RF_HEALTH_PROBE = 0U;
/* Optional router services that failed to start (TELEMETRY_SERVICE_* bits).
 * The CAN<->radio relay, discovery and BOARD_HEALTH keep running; failed
 * services are retried on a bounded schedule and reported in BOARD_HEALTH. */
volatile uint32_t g_telemetry_service_faults RF_HEALTH_PROBE = 0U;
volatile int32_t g_telemetry_service_last_error RF_HEALTH_PROBE = 0;
#ifdef TELEMETRY_ENABLED
static uint32_t g_telemetry_service_retry_ms = 0U;
static void telemetry_retry_services_locked(void);
#endif
volatile uint32_t g_telemetry_peer_mask RF_HEALTH_PROBE = 0U;
volatile uint32_t g_sim_heartbeat_attempts RF_HEALTH_PROBE = 0U;
volatile uint32_t g_sim_heartbeat_ok RF_HEALTH_PROBE = 0U;
volatile uint32_t g_sim_heartbeat_fail RF_HEALTH_PROBE = 0U;
volatile uint32_t g_sim_heartbeat_wire_tx RF_HEALTH_PROBE = 0U;
volatile uint32_t g_sim_radio_egress_peer_mask RF_HEALTH_PROBE = 0U;
volatile uint32_t g_telemetry_timesync_queued RF_HEALTH_PROBE = 0U;
volatile uint32_t g_sim_gps_publish_attempts RF_HEALTH_PROBE = 0U;
volatile uint32_t g_sim_gps_publish_ok RF_HEALTH_PROBE = 0U;
volatile uint32_t g_sim_avionics_telemetry_ingress RF_HEALTH_PROBE = 0U;
volatile uint32_t g_sim_avionics_telemetry_radio_egress RF_HEALTH_PROBE = 0U;

static SedsResult telemetry_send_can_packet(const uint8_t *bytes, size_t len, uint8_t priority);

static uint64_t tx_raw_now_ms_locked(void) {
  const uint32_t ticks32 = (uint32_t)tx_time_get();
  return ((uint64_t)ticks32 * 1000ULL) / (uint64_t)TX_TIMER_TICKS_PER_SECOND;
}

static UNUSED_FUNCTION uint64_t tx_raw_now_ms(void *user) {
  (void)user;
  return tx_raw_now_ms_locked();
}

/* Without GPS UTC the board is a consumer: a Source announces even without a
 * date, and its uptime would anchor relayed boards that never correct it. */
static uint8_t telemetry_timesync_is_source(void) {
  return (TELEMETRY_TIMESYNC_MASTER_PRIO >= 0 && g_local_unix_valid) ? 1U : 0U;
}

static uint64_t telemetry_timesync_priority(void) {
  // Holdover consumers must yield when RF (1) or GroundStation (50) returns.
  return telemetry_timesync_is_source() ? (uint64_t)TELEMETRY_TIMESYNC_MASTER_PRIO : 100ULL;
}

static uint32_t telemetry_timesync_role(void) {
  return telemetry_timesync_is_source() ? TELEMETRY_TIMESYNC_ROLE_SOURCE
                                        : TELEMETRY_TIMESYNC_ROLE_CONSUMER;
}

static SedsResult telemetry_send_can_packet(const uint8_t *bytes, size_t len, uint8_t priority) {
  if (priority == 254U) can_tx_queue_watch_next();
  const HAL_StatusTypeDef status =
      can_bus_send_large(bytes, len, telemetry_flight_can_id(bytes, len, priority));
  /* A send refused before the queue (recovery) must not leave the watch
   * armed for the next unrelated packet. */
  if (priority == 254U) can_tx_queue_watch_disarm();
  return status == HAL_OK ? SEDS_OK : SEDS_IO;
}

static bool telemetry_unix_ms_to_utc(uint64_t unix_ms, int32_t *year, uint8_t *month,
                                     uint8_t *day, uint8_t *hour, uint8_t *minute,
                                     uint8_t *second, uint16_t *millisecond) {
  static const uint16_t days_before_month[12] = {0U,   31U,  59U,  90U,  120U, 151U,
                                                 181U, 212U, 243U, 273U, 304U, 334U};
  uint64_t whole_seconds = unix_ms / 1000ULL;
  const uint64_t days_since_epoch = whole_seconds / 86400ULL;
  uint32_t seconds_of_day = (uint32_t)(whole_seconds % 86400ULL);
  int32_t y = 1970;
  uint64_t days = days_since_epoch;

  if (!year || !month || !day || !hour || !minute || !second || !millisecond) {
    return false;
  }

  while (1) {
    const uint32_t y_u32 = (uint32_t)y;
    const uint8_t leap =
        ((y_u32 % 4U) == 0U && ((y_u32 % 100U) != 0U || (y_u32 % 400U) == 0U)) ? 1U : 0U;
    const uint32_t days_in_year = leap ? 366U : 365U;
    if (days < days_in_year) {
      uint8_t m = 1U;
      uint32_t day_of_year = (uint32_t)days;
      for (; m <= 12U; ++m) {
        uint32_t month_start = days_before_month[m - 1U];
        uint32_t month_end =
            (m < 12U) ? days_before_month[m] : (uint32_t)(leap ? 366U : 365U);
        /* In a leap year February ends a day later and every later month starts a
         * day later (adding the day from March on only made 29 February "March 0"). */
        if (leap && m > 2U) month_start += 1U;
        if (leap && m >= 2U && m < 12U) month_end += 1U;
        if (day_of_year < month_end) {
          *year = y;
          *month = m;
          *day = (uint8_t)(day_of_year - month_start + 1U);
          *hour = (uint8_t)(seconds_of_day / 3600U);
          *minute = (uint8_t)((seconds_of_day % 3600U) / 60U);
          *second = (uint8_t)(seconds_of_day % 60U);
          *millisecond = (uint16_t)(unix_ms % 1000ULL);
          return true;
        }
      }
      return false;
    }
    days -= days_in_year;
    ++y;
  }
}

static SedsResult telemetry_apply_local_unix_time_locked(SedsRouter *router) {
  int32_t year = 0;
  uint8_t month = 0;
  uint8_t day = 0;
  uint8_t hour = 0;
  uint8_t minute = 0;
  uint8_t second = 0;
  uint16_t millisecond = 0;

  if (!router || !telemetry_timesync_is_source() || !g_local_unix_valid) {
    return SEDS_OK;
  }

  if (!telemetry_unix_ms_to_utc(g_local_unix_ms, &year, &month, &day, &hour, &minute,
                                &second, &millisecond)) {
    return SEDS_BAD_ARG;
  }

  return seds_router_set_local_network_datetime_millis(router, year, month, day, hour, minute,
                                                       second, millisecond);
}

#ifdef TELEMETRY_ENABLED
/* Safety traffic outranks SEDSnet network control (time sync); data stays
 * below. SEDSnet's urgent table, through CoreLib SAFETY (docs/corelib.md):
 * the same two types this board declared before. */
SEDS_CORE_SAFETY_TABLE(k_telemetry_safety, SEDS_DT_ABORT, SEDS_DT_FLIGHT_COMMAND);

/* Service TELEMETRY_SERVICE_SAFETY. Every type is checked before any is
 * declared (an unknown type declares none; a full urgent table keeps the
 * ones declared before it). A refusal never stops the board: like any failed
 * service it is printed ("failed services 0x10"), reported in BOARD_HEALTH
 * word 6 bit 20 and retried every TELEMETRY_SERVICE_RETRY_MS. The type it
 * stopped at is seds_core_safety_failed_type(). */
static SedsResult telemetry_declare_safety_locked(SedsRouter *router) {
  (void)router;
  return seds_core_declare_safety_types(&k_telemetry_safety) == SEDS_CORE_OK ? SEDS_OK : SEDS_ERR;
}
#endif

static SedsResult telemetry_configure_timesync_locked(SedsRouter *router) {
  SedsResult result;

  if (!router) {
    return SEDS_BAD_ARG;
  }

#if SEDS_FIRMWARE_SIM_TEST
  /* The simulator GPS exercises SPI but does not synthesize an NMEA date.
   * Seed only qualification builds so the linked firmware must complete the
   * real SEDSNet time-sync exchange; production still waits for valid GPS. */
  if (TELEMETRY_TIMESYNC_MASTER_PRIO >= 0 && !g_local_unix_valid) {
    g_local_unix_ms = 1767225600000ULL + tx_raw_now_ms_locked();
    g_local_unix_valid = 1U;
  }
#endif

  result = seds_router_configure_timesync(
      router, true, telemetry_timesync_role(), telemetry_timesync_priority(),
      (uint64_t)TELEMETRY_TIMESYNC_SOURCE_TIMEOUT_MS,
      (uint64_t)TELEMETRY_TIMESYNC_ANNOUNCE_INTERVAL_MS,
      (uint64_t)TELEMETRY_TIMESYNC_REQUEST_INTERVAL_MS);
  if (result != SEDS_OK) {
    return result;
  }

  return telemetry_apply_local_unix_time_locked(router);
}

uint64_t telemetry_now_ms(void) { return tx_raw_now_ms_locked(); }

static uint64_t telemetry_unix_ms_locked(void) {
#ifndef TELEMETRY_ENABLED
  return g_local_unix_valid ? g_local_unix_ms : 0ULL;
#else
  uint64_t unix_ms = 0ULL;

  if (g_router.r && seds_router_get_network_time_ms(g_router.r, &unix_ms) == SEDS_OK) {
    return unix_ms;
  }

  if (telemetry_timesync_is_source() && g_local_unix_valid) {
    return g_local_unix_ms;
  }

  return 0ULL;
#endif
}

uint64_t telemetry_unix_ms(void) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return 0;
#endif
  uint64_t result = telemetry_unix_ms_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave()) return 0;
#endif
  return result;
}


uint64_t telemetry_unix_s(void) { return telemetry_unix_ms() / 1000ULL; }

uint8_t telemetry_unix_is_valid(void) { return telemetry_unix_ms() != 0ULL ? 1U : 0U; }

#ifndef TELEMETRY_GPS_UTC_ERROR_MS
/* NMEA parse jitter after the max-of-16 filter (no PPS on this board). */
#define TELEMETRY_GPS_UTC_ERROR_MS 20
#endif

/* Reports GPS UTC minus network time to RF's time source (the GS) in its
 * time sync requests. The NMEA reporting delay is NOT removed here: the GS
 * learns it against NTP and subtracts it (it depends on the receiver's
 * output and on this parser, and must be measured, not assumed). Parse
 * latency only delays the stamp, so the largest of the last 16 fixes (4 s)
 * is the least delayed. */
static void telemetry_report_gps_utc_locked(uint64_t gps_epoch_ms) {
#ifdef TELEMETRY_ENABLED
  static int64_t window[16];
  static uint8_t count, head;
  uint64_t net_ms = 0ULL;
  if (g_router.r == NULL || gps_epoch_ms == 0ULL ||
      seds_router_get_network_time_ms(g_router.r, &net_ms) != SEDS_OK) {
    return;
  }
  window[head] = (int64_t)gps_epoch_ms - (int64_t)net_ms;
  head = (uint8_t)((head + 1U) % 16U);
  if (count < 16U) count++;
  int64_t best = window[0];
  for (uint8_t i = 1U; i < count; i++) {
    if (window[i] > best) best = window[i];
  }
  (void)seds_router_set_utc_reference_offset(
      g_router.r, true, best * 1000LL,
      (uint32_t)TELEMETRY_GPS_UTC_ERROR_MS * 1000U);
#else
  (void)gps_epoch_ms;
#endif
}

static void telemetry_set_unix_time_ms_locked(uint64_t unix_ms) {
#ifdef TELEMETRY_ENABLED
  const uint8_t was_source = telemetry_timesync_is_source();
#endif
  g_local_unix_ms = unix_ms;
  g_local_unix_valid = (unix_ms != 0ULL) ? 1U : 0U;
  g_local_unix_set_ms = (uint32_t)tx_raw_now_ms_locked();
  telemetry_report_gps_utc_locked(unix_ms);

#ifdef TELEMETRY_ENABLED
  if (g_router.r != NULL) {
    /* A role change resets SEDSnet time state; configuring re-applies GPS time. */
    (void)(telemetry_timesync_is_source() != was_source
               ? telemetry_configure_timesync_locked(g_router.r)
               : telemetry_apply_local_unix_time_locked(g_router.r));
  }
#endif
}

void telemetry_set_unix_time_ms(uint64_t unix_ms) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return;
#endif
  telemetry_set_unix_time_ms_locked(unix_ms);
#ifdef TELEMETRY_ENABLED
  (void)telemetry_router_leave();
#endif
}


static SedsResult tx_send_with_priority(const uint8_t *bytes, size_t len,
                                        uint8_t priority, void *user);

SedsResult tx_send(const uint8_t *bytes, size_t len, void *user) {
  return tx_send_with_priority(bytes, len, 0U, user);
}


#if TELEMETRY_TIMESYNC_PROBE
/* Simulator-only: (board_now_us, network us) as lo/hi words. The simulator
 * samples every g_telemetry_timesync_* symbol; the ThreadX tick and SysTick
 * VAL are aliased to probe names by the linker (CMake, same option). */
volatile uint32_t g_telemetry_timesync_probe_mono_lo __attribute__((used));
volatile uint32_t g_telemetry_timesync_probe_mono_hi __attribute__((used));
volatile uint32_t g_telemetry_timesync_probe_net_lo __attribute__((used));
volatile uint32_t g_telemetry_timesync_probe_net_hi __attribute__((used));
/* Sim-only: the reported error bound (us, UINT32_MAX unknown) and lock state
 * at the same instant, to check the bound against the probe's real error. */
volatile uint32_t g_telemetry_timesync_probe_bound_us __attribute__((used));
volatile uint32_t g_telemetry_timesync_probe_state __attribute__((used));
#endif

/* Router microseconds: board_now_us() in node_now_since_ms's epoch. */
static uint64_t node_now_since_us(void) {
  return board_now_us() - g_router.start_time * 1000ULL;
}

/* A board_now_us() stamp on the router clock (us). */
static uint64_t telemetry_router_us(uint64_t board_us) {
  return board_us - g_router.start_time * 1000ULL;
}

static uint64_t node_now_since_ms(void *user) {
  (void)user;
  const RouterState s = g_router;
  const uint64_t now = tx_raw_now_ms_locked();
  /* Construction and initial maintenance also need an advancing clock. */
  return now - s.start_time;
}

static SedsResult tx_send_with_priority(const uint8_t *bytes, size_t len,
                                        uint8_t priority, void *user) {
  (void)user;

  if (!bytes || len == 0U) {
    return SEDS_BAD_ARG;
  }
  sim_probe_observe_can_tx(bytes, len);

  return telemetry_send_can_packet(bytes, len, priority);
}

/* Driver queue check: a relayed reliable copy every owner already ACKed. */
static uint8_t telemetry_radio_frame_obsolete(const uint8_t *frame, size_t len) {
  return (g_router.r && g_radio_side_id >= 0 &&
          seds_router_relayed_frame_satisfied(g_router.r, (uint32_t)g_radio_side_id, frame, len))
             ? 1U : 0U;
}

#if defined(SEDS_ENABLE_FEC) && SEDS_ENABLE_FEC && !RFBOARD_LORA_SCHEDULER
/* radio.c's writer protects the compact bundles it packs (radio_fec.h):
 * protect one frame of the radio side, or (frame NULL) flush an overdue
 * block; repairs go to `emit` after the router lock is released. */
static SedsResult telemetry_radio_fec(const uint8_t *frame, size_t len, SedsTransmitFn emit,
                                      void *user) {
  SedsResult result = SEDS_ERR;
  if (!telemetry_router_enter()) return result;
  if (g_router.r && g_radio_side_id >= 0) {
    const uint32_t side = (uint32_t)g_radio_side_id;
    result = (SedsResult)(frame ? seds_router_fec_protect_frame(g_router.r, side, frame, len,
                                                                emit, user)
                                : seds_router_fec_flush_side(g_router.r, side, false, emit, user));
  }
  (void)telemetry_router_leave();
  return result;
}
#endif

static SedsResult radio_tx_send(const uint8_t *bytes, size_t len,
                                uint8_t priority, void *user) {
  (void)user;
  HAL_StatusTypeDef status;

  if (!bytes || len == 0U) {
    return SEDS_BAD_ARG;
  }
  /* SEDSnet network control (time sync) is priority 254: watch the frame so
   * its exchange is stamped at UART TX-complete, not at queueing. */
  if (priority == 254U) {
    radio_uart_watch_frame(bytes, len);
  }

#if SEDS_FIRMWARE_SIM_TEST
  g_sim_radio_egress_peer_mask |= sim_probe_peer_bit_packed(bytes, len);
  {
    const uint32_t ty = sim_probe_packed_data_type(bytes, len);
    if (ty == (uint32_t)SEDS_DT_GPS_SATELLITE_NUMBER ||
        ty == (uint32_t)SEDS_DT_IMU_DATA ||
        ty == (uint32_t)SEDS_DT_BATTERY_VOLTAGE) {
      g_sim_avionics_telemetry_radio_egress++;
    }
  }
#endif

  status = radio_uart_send_bytes_priority(bytes, len, priority);
  return (status == HAL_OK) ? SEDS_OK : SEDS_IO;
}

static void telemetry_can_rx_locked(const uint8_t *data, size_t len, void *user) {
  (void)user;
  /* Recovery envelopes are for the ground hosts. Only the RRLS-unwrapped
   * canonical uplink is eligible for routing or radio-link liveness. */
  if (radio_uart_current_rx_is_command_frame() && data && len >= 3U &&
      data[0] == 'R' && data[1] == 'R' && data[2] == 1U) {
    return;
  }
  sim_probe_observe_packed(data, len);
#if SEDS_FIRMWARE_SIM_TEST
  {
    const uint32_t ty = sim_probe_packed_data_type(data, len);
    if (ty == (uint32_t)SEDS_DT_IMU_DATA ||
        ty == (uint32_t)SEDS_DT_BATTERY_VOLTAGE) {
      g_sim_avionics_telemetry_ingress++;
    }
  }
#endif

#ifdef TELEMETRY_ENABLED
  if (!data || len == 0U) {
    return;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return;
  }

  if (g_can_side_id >= 0) {
    (void)(can_bus_current_rx_us() != 0U
        ? seds_router_receive_packed_from_side_at(g_router.r, (uint32_t)g_can_side_id, data, len,
                                                  telemetry_router_us(can_bus_current_rx_us()))
        : seds_router_receive_packed_from_side(g_router.r, (uint32_t)g_can_side_id, data, len));
  } else {
    (void)seds_router_receive_packed(g_router.r, data, len);
  }
  g_telemetry_discovery_seen = 1U;
#else
  (void)data;
  (void)len;
#endif
}

static void telemetry_can_rx(const uint8_t *data, size_t len, void *user) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return;
#endif
  telemetry_can_rx_locked(data, len, user);
#ifdef TELEMETRY_ENABLED
  (void)telemetry_router_leave();
#endif
}


/* Radio copies of one Abort/command are routed once per window: filtered on
 * radio ingress, so the router's own CAN retransmissions are untouched. */
volatile uint32_t g_telemetry_radio_copies_dropped RF_HEALTH_PROBE = 0U;
#ifdef TELEMETRY_ENABLED
static radio_can_dedupe_t g_radio_copies;
static uint8_t telemetry_radio_copy_type(uint32_t ty) {
  return ty == (uint32_t)SEDS_DT_ABORT || ty == (uint32_t)SEDS_DT_FLIGHT_STATE ||
      ty == (uint32_t)SEDS_DT_VALVE_COMMAND || ty == (uint32_t)SEDS_DT_FLIGHT_COMMAND ||
      ty == (uint32_t)SEDS_DT_ACTUATOR_COMMAND;
}
/* 1: a copy already routed within the window (drop it); records first copies. */
static uint8_t telemetry_radio_copy_dropped(const uint8_t *data, size_t len) {
  const uint32_t ty = sim_probe_packed_data_type(data, len);
  const uint32_t key = len <= 0xFFFFU && telemetry_radio_copy_type(ty)
      ? radio_can_dedupe_key(ty, data, (uint16_t)len) : 0U;
  const uint32_t now = HAL_GetTick();
  if (radio_can_dedupe_seen(&g_radio_copies, key, now)) {
    ++g_telemetry_radio_copies_dropped;
    return 1U;
  }
  radio_can_dedupe_note(&g_radio_copies, key, now);
  return 0U;
}
#endif

static void telemetry_radio_rx_locked(const uint8_t *data, size_t len, void *user) {
  (void)user;
  if (radio_uart_handle_profile_request(data, len,
          radio_uart_current_rx_is_command_frame())) return;
  sim_probe_observe_packed(data, len);

#ifdef TELEMETRY_ENABLED
  if (!data || len == 0U) {
    return;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return;
  }

#if COMMAND_TRACE_PRINTS
  rf_printf("Radio uplink RX: kind=%s len=%u preview=",
            radio_uart_current_rx_is_command_frame() ? "command" : "data",
            (unsigned)len);
  for (size_t i = 0U; i < len && i < 12U; i++) {
    rf_printf("%02X%s", data[i], (i + 1U < len && i + 1U < 12U) ? " " : "");
  }
  if (len > 12U) {
    rf_printf(" ...");
  }
  rf_printf("\r\n");
#endif

  if (telemetry_radio_copy_dropped(data, len)) {
    g_radio_link_seen = 1U;
    return;
  }
  if (g_radio_side_id >= 0) {
    /* Stamped with the UART RX event that completed the frame. */
    (void)seds_router_receive_packed_from_side_at(
        g_router.r, (uint32_t)g_radio_side_id, data, len,
        telemetry_router_us(radio_uart_last_rx_us()));
  } else {
    (void)seds_router_receive_packed(g_router.r, data, len);
  }
  g_radio_link_seen = 1U;
  g_telemetry_discovery_seen = 1U;
#else
  (void)data;
  (void)len;
#endif
}

static void telemetry_radio_rx(const uint8_t *data, size_t len, void *user) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return;
#endif
  telemetry_radio_rx_locked(data, len, user);
#ifdef TELEMETRY_ENABLED
  (void)telemetry_router_leave();
#endif
}


static void rx_asynchronous_locked(const uint8_t *bytes, size_t len) {
#ifndef TELEMETRY_ENABLED
  (void)bytes;
  (void)len;
  return;
#else
  if (!bytes || len == 0U) {
    return;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return;
  }

  if (g_can_side_id >= 0) {
    (void)(can_bus_current_rx_us() != 0U
        ? seds_router_receive_packed_from_side_at(g_router.r, (uint32_t)g_can_side_id, bytes, len,
                                                  telemetry_router_us(can_bus_current_rx_us()))
        : seds_router_receive_packed_from_side(g_router.r, (uint32_t)g_can_side_id, bytes, len));
  } else {
    (void)seds_router_receive_packed(g_router.r, bytes, len);
  }
#endif
}

void rx_asynchronous(const uint8_t *bytes, size_t len) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return;
#endif
  rx_asynchronous_locked(bytes, len);
#ifdef TELEMETRY_ENABLED
  (void)telemetry_router_leave();
#endif
}


static UNUSED_FUNCTION void rx_synchronous_locked(const uint8_t *bytes, size_t len) {
#ifndef TELEMETRY_ENABLED
  (void)bytes;
  (void)len;
  return;
#else
  if (!bytes || len == 0U) {
    return;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return;
  }

  if (g_can_side_id >= 0) {
    (void)(can_bus_current_rx_us() != 0U
        ? seds_router_receive_packed_from_side_at(g_router.r, (uint32_t)g_can_side_id, bytes, len,
                                                  telemetry_router_us(can_bus_current_rx_us()))
        : seds_router_receive_packed_from_side(g_router.r, (uint32_t)g_can_side_id, bytes, len));
  } else {
    (void)seds_router_receive_packed(g_router.r, bytes, len);
  }
#endif
}

static UNUSED_FUNCTION void rx_synchronous(const uint8_t *bytes, size_t len) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return;
#endif
  rx_synchronous_locked(bytes, len);
#ifdef TELEMETRY_ENABLED
  (void)telemetry_router_leave();
#endif
}


static void telemetry_update_network_health(SedsRouter *router) {
#if SEDS_FIRMWARE_SIM_TEST
  /* Fixed counters allocate nothing and stay off production RX paths. */
  const uint32_t now = HAL_GetTick();
  if ((uint32_t)(now - g_rf_memory_snapshot_tick) >= 100U) {
    uint32_t counters[16];
    if (seds_router_copy_memory_counters(router, counters, 16U) == 16) {
      for (unsigned i = 0; i < 16U; ++i) g_rf_memory_counters[i] = counters[i];
    }
    g_rf_memory_snapshot_tick = now;
  }
#endif

  uint64_t network_time_ms = 0ULL;
  if (seds_router_get_network_time_ms(router, &network_time_ms) == SEDS_OK) {
    g_telemetry_timesync_valid = 1U;
  }
  if (g_telemetry_discovery_seen != 0U && g_radio_link_seen != 0U &&
      g_telemetry_timesync_valid != 0U) {
    g_telemetry_network_ready = 1U;
  }
}

/* Bounded GPS holdover: past it, the board drops back to a consumer. The
 * simulator seed stands in for a permanent fix. */
#ifdef TELEMETRY_ENABLED
static void telemetry_expire_gps_time_locked(void) {
#if !SEDS_FIRMWARE_SIM_TEST
  if (g_local_unix_valid && (uint32_t)((uint32_t)tx_raw_now_ms_locked() - g_local_unix_set_ms) >
                                TELEMETRY_TIMESYNC_GPS_HOLDOVER_MS) {
    telemetry_set_unix_time_ms_locked(0ULL);
  }
#endif
}
#endif

#if RADIO_TURN_PERIOD_MS > 0 && !RFBOARD_LORA_SCHEDULER
/* Air turns on network time: refresh the radio's grid phase every pass and
 * queue one beacon per grid turn while locked. */
static void telemetry_service_turn_grid_locked(SedsRouter *router) {
  static uint32_t beacon_turn = UINT32_MAX;
  uint64_t net_ms = 0ULL;
  SedsTimeSyncStatus ts;
  const uint8_t have_time = seds_router_get_network_time_ms(router, &net_ms) == SEDS_OK;
  const uint8_t have_status = seds_router_get_timesync_status(router, &ts) == SEDS_OK;
  const uint8_t locked = radio_turn_grid_locked(have_time, have_status,
                                                have_status ? ts.error_bound_us : UINT32_MAX);
  radio_uart_set_turn_grid(locked, (uint32_t)(net_ms % RADIO_TURN_PERIOD_MS));
  if (!locked || !radio_turn_beacon_due(net_ms, RADIO_TURN_PERIOD_MS, beacon_turn)) return;
  uint8_t beacon[RADIO_TURN_BEACON_LEN];
  radio_turn_beacon_build(beacon, net_ms, RADIO_TURN_PERIOD_MS, flight_state_cache_has_value(),
                          flight_state_cache_value());
  if (radio_uart_queue_command_frame(beacon, RADIO_TURN_BEACON_LEN) == HAL_OK)
    beacon_turn = (uint32_t)(net_ms / RADIO_TURN_PERIOD_MS);
}
#endif

static SedsResult telemetry_poll_timesync_locked(void) {
#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  if (init_telemetry_router() != SEDS_OK) {
    return SEDS_ERR;
  }

  telemetry_expire_gps_time_locked();

  bool did_queue = false;
  board_commissioning_service();
  (void)flight_state_cache_poll(g_router.r);
  {
    /* RF leads network time from GPS when the station is out of reach:
     * follow the station's step policy from the flight state it holds. */
    static int8_t steps_applied = -1;
    const bool allowed = timesync_steps_allowed_for(flight_state_cache_has_value(),
                                                    flight_state_cache_value());
    if (steps_applied != (int8_t)allowed &&
        seds_router_set_timesync_steps_allowed(g_router.r, allowed) == SEDS_OK) {
      steps_applied = (int8_t)allowed;
    }
  }
  {
    const uint8_t *sent;
    size_t sent_len;
    uint64_t sent_us;
    if (g_radio_side_id >= 0 && radio_uart_take_watched_sent(&sent, &sent_len, &sent_us)) {
      (void)seds_router_note_frame_sent(g_router.r, (uint32_t)g_radio_side_id, sent, sent_len,
                                        telemetry_router_us(sent_us));
    }
  }
  {
    const uint8_t *can_sent;
    size_t can_sent_len;
    uint64_t can_sent_us;
    if (g_can_side_id >= 0 && can_tx_queue_take_watched_sent(&can_sent, &can_sent_len, &can_sent_us)) {
      (void)seds_router_note_frame_sent(g_router.r, (uint32_t)g_can_side_id, can_sent, can_sent_len,
                                        telemetry_router_us(can_sent_us));
    }
  }
#if TELEMETRY_TIMESYNC_PROBE
  {
    uint64_t net_us;
    if (seds_router_get_network_time_us(g_router.r, &net_us) == SEDS_OK) {
      const uint64_t mono_us = board_now_us();
      g_telemetry_timesync_probe_mono_lo = (uint32_t)mono_us;
      g_telemetry_timesync_probe_mono_hi = (uint32_t)(mono_us >> 32U);
      g_telemetry_timesync_probe_net_lo = (uint32_t)net_us;
      g_telemetry_timesync_probe_net_hi = (uint32_t)(net_us >> 32U);
      SedsTimeSyncStatus probe_ts;
      if (seds_router_get_timesync_status(g_router.r, &probe_ts) == SEDS_OK) {
        g_telemetry_timesync_probe_bound_us = probe_ts.error_bound_us;
        g_telemetry_timesync_probe_state = probe_ts.state;
      }
    }
  }
#endif
  const SedsResult result = seds_router_poll_timesync(g_router.r, &did_queue);
  if (did_queue) {
    g_telemetry_timesync_queued++;
  }
#if RADIO_TURN_PERIOD_MS > 0 && !RFBOARD_LORA_SCHEDULER
  telemetry_service_turn_grid_locked(g_router.r);
#endif
  telemetry_update_network_health(g_router.r);
  return result;
#endif
}

SedsResult telemetry_poll_timesync(void) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = telemetry_poll_timesync_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult telemetry_announce_discovery_locked(void) {
#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  if (init_telemetry_router() != SEDS_OK) {
    return SEDS_ERR;
  }

  return seds_router_announce_discovery(g_router.r);
#endif
}

SedsResult telemetry_announce_discovery(void) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = telemetry_announce_discovery_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult telemetry_poll_discovery_locked(void) {
#ifdef TELEMETRY_ENABLED
  if (g_router.r) board_health_poll(g_router.r);
#endif

#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  if (init_telemetry_router() != SEDS_OK) {
    return SEDS_ERR;
  }

  bool did_queue = false;
  /* Cadence polling advertises routes, not schema. Publish the complete local
   * catalog once after startup so existing relays learn newly added types.
   * Leave queue processing running between bounded retries on queue pressure. */
  const uint64_t now = tx_raw_now_ms_locked();
  if (g_discovery_schema_retry_ms == 0U ||
      (int32_t)((uint32_t)now - g_discovery_schema_retry_ms) >= 0) {
    if (!g_discovery_schema_announced) {
      g_discovery_schema_retry_ms = (uint32_t)now + 1000U;
      if (!g_discovery_schema_retry_ms) g_discovery_schema_retry_ms = 1U;
      if (seds_router_announce_discovery(g_router.r) == SEDS_OK) {
        g_discovery_schema_announced = 1U;
      }
    }
  }
  telemetry_retry_services_locked();
  const SedsResult result = seds_router_poll_discovery(g_router.r, &did_queue);
  if (result == SEDS_OK) {
    sim_probe_emit_heartbeat(g_router.r, telemetry_now_ms());
    (void)av_bay_underglow_poll(g_router.r);
  }
  telemetry_update_network_health(g_router.r);
  return result;
#endif
}

SedsResult telemetry_poll_discovery(void) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = telemetry_poll_discovery_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


#ifdef TELEMETRY_USE_TLSF
static bool radio_admission_probe(size_t additional, size_t largest, uint32_t work)
{
  if (work == SEDS_MEMORY_WORK_SMALL_PROTECTED)
    return telemetry_tlsf_admit_small_protected(additional, largest);
  return telemetry_tlsf_admit(additional, largest);
}
#endif

static SedsResult Board_Recovery_handler(const SedsPacketView *packet, void *user)
{
  (void)user;
  return board_recovery_handle(g_router.r, packet, SEDS_EP_BOARD_RECOVERY,
      (uint32_t)(((uint64_t)tx_time_get() * 1000U) / TX_TIMER_TICKS_PER_SECOND));
}

static const SedsLocalEndpointDesc locals[] = {
      {
          .endpoint = SEDS_EP_BOARD_RECOVERY,
          .packet_handler = Board_Recovery_handler,
          .packed_handler = NULL,
          .user = NULL,
      },
};

#ifdef TELEMETRY_ENABLED
/* Start the optional services named in `wanted`; returns the still-failed
 * subset. Each initializer tolerates being repeated after a failure. */
static uint32_t telemetry_start_services_locked(SedsRouter *r, uint32_t wanted) {
  /* Bit i of TELEMETRY_SERVICE_* is entry i; kept as one table and one
   * diagnostic line to stay inside the simulator image's flash budget. */
  static SedsResult (*const start[4])(SedsRouter *) = {
      telemetry_configure_timesync_locked, ota_stream_init,
      av_bay_underglow_init, flight_state_cache_init};
  uint32_t failed = 0U;
  /* The safety types first, before time sync, as they always were. */
  if ((wanted & TELEMETRY_SERVICE_SAFETY) != 0U) {
    const SedsResult result = telemetry_declare_safety_locked(r);
    if (result != SEDS_OK) {
      failed |= TELEMETRY_SERVICE_SAFETY;
      g_telemetry_service_last_error = (int32_t)result;
    }
  }
  for (uint32_t i = 0U; i < 4U; i++) {
    if ((wanted & (1UL << i)) == 0U) continue;
    const SedsResult result = start[i](r);
    if (result != SEDS_OK) {
      failed |= 1UL << i;
      g_telemetry_service_last_error = (int32_t)result;
    }
    if (i == 0U) telemetry_memory_profile_mark(4U);
    else if (i == 1U) telemetry_memory_profile_mark(5U);
  }
  g_telemetry_service_faults = (g_telemetry_service_faults & ~wanted) | failed;
  if (failed != 0U) {
    /* 1 timesync, 2 OTA stream/storage, 4 underglow, 8 flight-state cache,
     * 0x10 safety types. */
    rf_printf("Error: failed services 0x%lx (%d)\r\n", (unsigned long)failed,
              (int)g_telemetry_service_last_error);
    g_telemetry_service_retry_ms =
        (uint32_t)tx_raw_now_ms_locked() + TELEMETRY_SERVICE_RETRY_MS;
  }
  return failed;
}

/* Bounded background retry of failed optional services (router lock held). */
static void telemetry_retry_services_locked(void) {
  if (!g_router.r || g_telemetry_service_faults == 0U) return;
  const uint32_t now = (uint32_t)tx_raw_now_ms_locked();
  if ((int32_t)(now - g_telemetry_service_retry_ms) < 0) return;
  (void)telemetry_start_services_locked(g_router.r, g_telemetry_service_faults);
}
#endif

static SedsResult init_telemetry_router_locked(void) {
#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  SedsRouter *r = NULL;
  SedsResult result = SEDS_OK;

  if (g_router.created && g_router.r) {
    return SEDS_OK;
  }

  const uint64_t init_now_ms = tx_raw_now_ms_locked();
  telemetry_memory_profile_mark(0U);

  /* Establish the router clock epoch before constructing the router or adding
   * either side. Those operations schedule discovery and time-sync deadlines.
   * Resetting start_time afterward moves the monotonic clock backwards and can
   * postpone the first cross-side discovery refresh until the raw boot uptime
   * is reached a second time. */
  g_router.start_time = init_now_ms;

  if (!g_can_rx_subscribed) {
    if (can_bus_subscribe_rx(telemetry_can_rx, NULL) == HAL_OK) {
      g_can_rx_subscribed = 1U;
    } else {
      rf_printf("Error: can_bus_subscribe_rx failed\r\n");
    }
  }

  if (!g_radio_rx_subscribed) {
    if (radio_uart_subscribe_rx(telemetry_radio_rx, NULL) == HAL_OK) {
      g_radio_rx_subscribed = 1U;
    } else {
      rf_printf("Error: radio_uart_subscribe_rx failed\r\n");
    }
  }

  const SedsRuntimeMemoryConfig memory = {
      .max_queue_budget = RF_SEDSNET_QUEUE_BUDGET,
      .max_recent_rx_ids = RF_SEDSNET_MAX_RECENT_RX_IDS,
      .starting_queue_size = RF_SEDSNET_STARTING_ALLOCATION,
      .queue_grow_step = 1.0,
  };
#ifdef TELEMETRY_USE_TLSF
  seds_set_memory_admission_probe_v2(radio_admission_probe);
#endif
  result = board_packet_store_init();
  if (result != SEDS_OK) return result;

  /* Size the retransmit interval to the radio ACK round trip. On the
   * faithful RFD900x2 model with carrier sense the RF->GS reliable ACK round
   * trip measured p50 239 ms, p95 505 ms, p99 574 ms; at 250 ms about half of
   * all reliable frames went out again before their ACK could return. Keep
   * the same ~4.5-second total retry window and all queue/memory limits. */
  SedsRuntimeTuningConfig tuning;
  result = seds_get_runtime_tuning_config(&tuning);
  if (result != SEDS_OK) return result;
  tuning.reliable_retransmit_ms = 550U;
  tuning.reliable_max_retries = 8U;
  /* Never try zstd payload compression on transmit. ZSTD_compress keeps a
   * 3.8 KiB context on the stack and then mallocs a ~30 KiB workspace from
   * the newlib heap, which here is under 2 KiB, so every attempt failed and
   * the payload went out uncompressed anyway. The attempt ran inside the
   * router's side-TX callback chain and took the telemetry thread to within
   * 812 B of its 14 KiB stack under full-bay traffic. Receiving is unchanged. */
  result = seds_set_runtime_tuning_config(&tuning);
  if (result != SEDS_OK) return result;
  /* CoreLib's read-modify-write of the same tuning (docs/corelib.md):
   * payload_compress_threshold = SIZE_MAX (no zstd, see above) and
   * batch_max_delay_ms = 0. SEDSnet 11 delta batching stays off on this
   * board: data frames leave at once, as with 10.0.x. The firmware is also
   * built without SEDSNET_BATCH_DELTA (cmake/sedsnet_fetch.cmake); 0 is the
   * off value. */
  if (seds_core_tuning_no_batch(true) != SEDS_CORE_OK) return SEDS_ERR;

  r = seds_router_new_with_memory(node_now_since_ms, NULL, locals, sizeof(locals)/sizeof(locals[0]),
                                  SEDS_ROUTER_E2E_DISABLED, 0U, &memory);

  seds_set_clock_us(node_now_since_us);
  if (!r) {
    rf_printf("Error: failed to create router\r\n");
    g_router.r = NULL;
    g_router.created = 0U;
    g_can_side_id = -1;
    g_radio_side_id = -1;

    return SEDS_ERR;
  }
  if (seds_router_set_preferred_discovery_master(r, "GS", 2U) != SEDS_OK) {
    rf_printf("Error: GS discovery master\r\n");
    seds_router_free(r);
    return SEDS_ERR;
  }
  telemetry_memory_profile_mark(1U);

  g_can_side_id = seds_router_add_side_packed_profile_with_priority(
      r, "can", 3U, tx_send_with_priority, NULL, false,
      SEDS_SIDE_TRANSPORT_PROFILE_IPV6_LIKE, RF_CAN_MAX_FRAME_BYTES, 0U,
      RF_CAN_SIDE_TRANSPORT_TEMPLATES);
  if (g_can_side_id < 0) {
    rf_printf("Error: failed to add CAN side: %ld\r\n", (long)g_can_side_id);
    g_can_side_id = -1;
  }
  telemetry_memory_profile_mark(2U);

  /* The RFD900x already provides its own acknowledged/retried radio link.
   * Adding SEDSNet hop ACKs on top of that kept old control packets in the
   * relay queue and eventually starved CAN-to-ground application traffic.
   * Register both relay sides before configuring services so discovery can
   * advertise and incrementally update the complete two-sided topology from
   * the first poll, matching the working Gateway relay lifecycle. */
  g_radio_side_id = seds_router_add_side_packed_profile_with_priority(
      r, "radio", 5U, radio_tx_send, NULL, false,
      SEDS_SIDE_TRANSPORT_PROFILE_IPV6_LIKE, RF_RADIO_MAX_FRAME_BYTES, 0U,
      RF_RADIO_SIDE_TRANSPORT_TEMPLATES);
  if (g_radio_side_id < 0) {
    rf_printf("Error: failed to add radio side: %ld\r\n", (long)g_radio_side_id);
    g_radio_side_id = -1;
  } else {
    /* RFD time sync path: after the TX-complete and RX stamps each frame byte
     * costs 64 kbit/s air (125 us) plus the receiving 115200 UART (86.8 us).
     * The GS's responses carry a 1 B mesh wrapper (RR v2 self-checked
     * marker) its requests lack: +1 x 211.8 / 2 us of fixed asymmetry. */
    (void)seds_router_set_side_timesync_path(r, (uint32_t)g_radio_side_id, 211800U, 105900);
    /* Physical minimum one-way delay after the stamps, besides the per-byte
     * part: the modem closes a packet S6 (serial break) after the last byte,
     * then TX setup (4 ms + 0-3 ms) and air framing, whose sum the bench
     * only bounds from below by the 4 ms setup. A true lower bound: the
     * reported error bound rests on it (an exchange whose round trip exceeds
     * it by x is off by at most x/2). */
    (void)seds_router_set_side_timesync_min_delay(
        r, (uint32_t)g_radio_side_id, (RF_RFD_SERIAL_BREAK_MS + 4U) * 1000000U);
    /* Each stamp's own uncertainty: the RX stamp comes from the UART event,
     * which IDLE raises one byte time (86.8 us) after the last byte, plus
     * ISR latency under ThreadX critical sections; the TX stamp from the
     * transmit-complete interrupt. 250 us covers both with margin. */
    (void)seds_router_set_side_timesync_stamp_uncertainty(
        r, (uint32_t)g_radio_side_id, 250000U);
    radio_uart_set_obsolete_check(telemetry_radio_frame_obsolete);
  }
#if defined(SEDS_ENABLE_COMPACT_BUNDLE) && SEDS_ENABLE_COMPACT_BUNDLE
  {
    /* Same ordered table on every SEDS build (GS SEDS_NODE_TABLE); append only. */
    static const char *const node_table[] = {"GS", "RRLS", "RF", "FC", "PB", "AB", "VB", "GB", "DAQ"};
    (void)seds_set_node_table(node_table, sizeof node_table / sizeof node_table[0]);
  }
  /* The radio link carries SEDSnet compact bundles (whole stack, no fallback). */
  if (g_radio_side_id >= 0 &&
      seds_router_set_side_compact_bundle(r, (uint32_t)g_radio_side_id, true) != SEDS_OK) {
    rf_printf("Error: radio compact bundle\r\n");
  } else {
    radio_uart_set_compact_bundle(1U);
  }
#endif
  if (g_can_side_id < 0 || g_radio_side_id < 0) {
    /* The failing side was printed above; only this path frees the router. */
    seds_router_free(r);
    g_router.r = NULL;
    g_router.created = 0U;
    g_can_side_id = -1;
    g_radio_side_id = -1;

    return SEDS_ERR;
  }
#if !RFBOARD_LORA_SCHEDULER && defined(SEDS_ENABLE_LATEST_VALUE_EGRESS)
  if (seds_router_set_latest_value_side(r, g_radio_side_id) != SEDS_OK) {
    rf_printf("Error: radio pending-value side\r\n");
    seds_router_free(r);
    g_router.r = NULL;
    g_router.created = 0U;
    g_can_side_id = -1;
    g_radio_side_id = -1;

    return SEDS_ERR;
  }
#endif
  /* SEDSnet 9: declared CAN/radio link estimates and radio FEC parameters. */
  rf_sedsnet_configure_links(r, g_can_side_id, g_radio_side_id, RF_RFD_SERIAL_BREAK_MS);
#if defined(SEDS_ENABLE_FEC) && SEDS_ENABLE_FEC && !RFBOARD_LORA_SCHEDULER
  radio_uart_set_fec(telemetry_radio_fec);
#endif
  telemetry_memory_profile_mark(3U);

  /* The router and both relay sides exist. Everything below is an optional
   * service: a failure is recorded and retried in the background, but it
   * must never free the router. Freeing it here announced DISCOVERY_LEAVE,
   * dropped every CAN<->radio frame and hid FC/PB from the ground until the
   * next 500 ms retry, forever, when the failure was persistent. */
  g_discovery_schema_announced = 0U;
  g_discovery_schema_retry_ms = 0U;
  g_telemetry_service_faults = 0U;
  (void)telemetry_start_services_locked(r, TELEMETRY_SERVICE_ALL);
  telemetry_memory_profile_mark(6U);

  /* Prime the first source announcement after the router clock and sides are
   * fully live.  This avoids depending on a later scheduler tick to make a
   * newly booted bay discover a valid network clock. A failure here is not
   * a service fault: the regular timesync poll repeats it. */
  {
    bool did_queue = false;
    result = seds_router_poll_timesync(r, &did_queue);
    if (result == SEDS_OK && did_queue) g_telemetry_timesync_queued++;
  }

  /* The recovery floor (the last Reset's station stamp) was cached before
   * threads started. Its time-base epoch bounds the network's from below, so
   * a whole-stack power cycle cannot reuse an epoch older than the floor. */
  {
    uint64_t floor_key = 0U;
    if (board_recovery_floor_cached_cutoff(&floor_key) && network_stamp_epoch(floor_key) != 0U) {
      (void)seds_router_raise_time_epoch(r, network_stamp_epoch(floor_key), NULL);
    }
  }
  /* Publish only a complete router. RX and lazy producers share its mutex. */
  board_recovery_transport_set_router(r);
  g_router.r = r;
  g_router.created = 1U;
  return SEDS_OK;
#endif
}
SedsResult init_telemetry_router(void)
{
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result;
#ifdef TELEMETRY_ENABLED
  const uint32_t now_ms = (uint32_t)tx_raw_now_ms_locked();
  if (g_router.created && g_router.r) {
    result = SEDS_OK;
  } else if (g_router_retry_after_ms != 0U &&
             (int32_t)(now_ms - g_router_retry_after_ms) < 0) {
    result = SEDS_IO;
  } else {
    result = init_telemetry_router_locked();
    if (result == SEDS_OK) {
      g_router_retry_after_ms = 0U;
    } else {
      g_router_retry_after_ms = now_ms + TELEMETRY_ROUTER_RETRY_MS;
      if (g_router_retry_after_ms == 0U) g_router_retry_after_ms = 1U;
    }
  }
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#else
  result = init_telemetry_router_locked();
#endif
  return result;
}


static inline SedsElemKind guess_kind_from_elem_size(size_t elem_size) {
  if (elem_size == 4U || elem_size == 8U) {
    return SEDS_EK_FLOAT;
  }
  return SEDS_EK_UNSIGNED;
}

static SedsResult log_telemetry_synchronous_locked(SedsDataType data_type, const void *data,
                                     size_t element_count, size_t element_size) {
#ifdef TELEMETRY_ENABLED
  if (!data || element_count == 0U || element_size == 0U) {
    return SEDS_BAD_ARG;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return SEDS_ERR;
  }

  return seds_router_log_typed(g_router.r, data_type, data, element_count, element_size,
                               guess_kind_from_elem_size(element_size));
#else
  (void)data_type;
  print_data_no_telem((void *)data, element_count * element_size);
  return SEDS_OK;
#endif
}

SedsResult log_telemetry_synchronous(SedsDataType data_type, const void *data,
                                     size_t element_count, size_t element_size) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = log_telemetry_synchronous_locked(data_type, data, element_count, element_size);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult log_telemetry_asynchronous_locked(SedsDataType data_type, const void *data,
                                      size_t element_count, size_t element_size) {
#ifdef TELEMETRY_ENABLED
  if (!data || element_count == 0U || element_size == 0U) {
    return SEDS_BAD_ARG;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return SEDS_ERR;
  }

  /*
   * The CAN and radio transports already own their hardware queues.  Queueing
   * the same packet in SEDSNet as well causes burst traffic to grow a second,
   * fragmented heap-backed queue before the telemetry thread can drain it.
   * Dispatch into the transport immediately; the transport scheduler still
   * controls when bytes reach the wire.
   */
  if ((data_type == SEDS_DT_GPS_DATA || data_type == SEDS_DT_GPS_NAV)) ++g_sim_gps_publish_attempts;
  const SedsResult result = seds_router_log_typed(
      g_router.r, data_type, data, element_count, element_size,
      guess_kind_from_elem_size(element_size));
  if ((data_type == SEDS_DT_GPS_DATA || data_type == SEDS_DT_GPS_NAV) && result == SEDS_OK) ++g_sim_gps_publish_ok;
  return result;
#else
  (void)data_type;
  print_data_no_telem((void *)data, element_count * element_size);
  return SEDS_OK;
#endif
}

/* As log_telemetry_asynchronous, stamped age_ms before now in network time
 * (when the value was measured, e.g. when a GPS fix was read). Without
 * network time the router's own stamp is used. */
SedsResult log_telemetry_asynchronous_aged(SedsDataType data_type, const void *data,
                                           size_t element_count, size_t element_size,
                                           uint32_t age_ms) {
#ifdef TELEMETRY_ENABLED
  if (!data || element_count == 0U || element_size == 0U) return SEDS_BAD_ARG;
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
  SedsResult result;
  uint64_t network_ms = 0ULL;
  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    result = SEDS_ERR;
  } else if (seds_router_get_network_time_ms(g_router.r, &network_ms) == SEDS_OK &&
             network_ms > (uint64_t)age_ms) {
    const uint64_t stamp = network_ms - (uint64_t)age_ms;
    if ((data_type == SEDS_DT_GPS_DATA || data_type == SEDS_DT_GPS_NAV)) ++g_sim_gps_publish_attempts;
    result = seds_router_log_typed_ex(g_router.r, data_type, data, element_count, element_size,
                                      guess_kind_from_elem_size(element_size), &stamp, 0);
    if ((data_type == SEDS_DT_GPS_DATA || data_type == SEDS_DT_GPS_NAV) && result == SEDS_OK) ++g_sim_gps_publish_ok;
  } else {
    result = log_telemetry_asynchronous_locked(data_type, data, element_count, element_size);
  }
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
  return result;
#else
  (void)age_ms;
  return log_telemetry_asynchronous(data_type, data, element_count, element_size);
#endif
}

SedsResult log_telemetry_asynchronous(SedsDataType data_type, const void *data,
                                      size_t element_count, size_t element_size) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = log_telemetry_asynchronous_locked(data_type, data, element_count, element_size);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult log_telemetry_string_asynchronous_locked(SedsDataType data_type, const char *str) {
#ifdef TELEMETRY_ENABLED
  if (!str) {
    return SEDS_BAD_ARG;
  }

  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return SEDS_ERR;
  }

  return seds_router_log_string_ex(g_router.r, data_type, str, strlen(str), NULL, 0);
#else
  (void)data_type;
  (void)str;
  return SEDS_OK;
#endif
}

SedsResult log_telemetry_string_asynchronous(SedsDataType data_type, const char *str) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = log_telemetry_string_asynchronous_locked(data_type, str);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult dispatch_tx_queue_locked(void) {
#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return SEDS_ERR;
  }

  return seds_router_process_tx_queue(g_router.r);
#endif
}

SedsResult dispatch_tx_queue(void) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = dispatch_tx_queue_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult process_rx_queue_locked(void) {
#ifndef TELEMETRY_ENABLED
  return SEDS_OK;
#else
  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return SEDS_ERR;
  }

  return seds_router_process_rx_queue(g_router.r);
#endif
}

SedsResult process_rx_queue(void) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = process_rx_queue_locked();
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult dispatch_tx_queue_timeout_locked(uint32_t timeout_ms) {
#ifndef TELEMETRY_ENABLED
  (void)timeout_ms;
  return SEDS_OK;
#else
  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return SEDS_ERR;
  }

  return seds_router_process_tx_queue_with_timeout(g_router.r, timeout_ms);
#endif
}

SedsResult dispatch_tx_queue_timeout(uint32_t timeout_ms) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = dispatch_tx_queue_timeout_locked(timeout_ms);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult process_rx_queue_timeout_locked(uint32_t timeout_ms) {
#ifndef TELEMETRY_ENABLED
  (void)timeout_ms;
  return SEDS_OK;
#else
  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return SEDS_ERR;
  }

  return seds_router_process_rx_queue_with_timeout(g_router.r, timeout_ms);
#endif
}

SedsResult process_rx_queue_timeout(uint32_t timeout_ms) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = process_rx_queue_timeout_locked(timeout_ms);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


static SedsResult process_all_queues_timeout_locked(uint32_t timeout_ms) {
#ifndef TELEMETRY_ENABLED
  (void)timeout_ms;
  return SEDS_OK;
#else
  if (!g_router.r && init_telemetry_router() != SEDS_OK) {
    return SEDS_ERR;
  }

  /* The service loop polls discovery and time sync itself, once per pass
   * (telemetry_poll_discovery / telemetry_poll_timesync). Drain only, so the
   * SDK does not run both polls a second time inside every pass. */
  return seds_router_drain_queues_with_timeout(g_router.r, timeout_ms);
#endif
}

SedsResult process_all_queues_timeout(uint32_t timeout_ms) {
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_enter()) return SEDS_BAD_ARG;
#endif
  SedsResult result = process_all_queues_timeout_locked(timeout_ms);
#ifdef TELEMETRY_ENABLED
  if (!telemetry_router_leave() && result == SEDS_OK) return SEDS_ERR;
#endif
  return result;
}


/* The error log is CoreLib LOG (docs/corelib.md), bound to this board's
 * router, mutex, stdout and SEDS_DT_TELEMETRY_ERROR by board_corelib_port.h.
 * These are the board's names for it. */
SedsResult log_error_asynchronous(const char *fmt, ...) {
#ifndef TELEMETRY_ENABLED
  (void)fmt;
  return SEDS_OK;
#else
  va_list args;
  SedsResult result;

  va_start(args, fmt);
  result = seds_core_log_error_v(true, fmt, args);
  va_end(args);
  return result;
#endif
}

SedsResult log_error_synchronous(const char *fmt, ...) {
#ifndef TELEMETRY_ENABLED
  (void)fmt;
  return SEDS_OK;
#else
  va_list args;
  SedsResult result;

  va_start(args, fmt);
  result = seds_core_log_error_v(false, fmt, args);
  va_end(args);
  return result;
#endif
}

SedsResult log_error_asyncronous(const char *fmt, ...) {
#ifndef TELEMETRY_ENABLED
  (void)fmt;
  return SEDS_OK;
#else
  va_list args;
  SedsResult result;

  va_start(args, fmt);
  result = seds_core_log_error_v(true, fmt, args);
  va_end(args);
  return result;
#endif
}

SedsResult log_error_syncronous(const char *fmt, ...) {
#ifndef TELEMETRY_ENABLED
  (void)fmt;
  return SEDS_OK;
#else
  va_list args;
  SedsResult result;

  va_start(args, fmt);
  result = seds_core_log_error_v(false, fmt, args);
  va_end(args);
  return result;
#endif
}

SedsResult print_telemetry_error(const int32_t error_code) {
#ifndef TELEMETRY_ENABLED
  (void)error_code;
  return SEDS_OK;
#else
  /* "Error: <SEDSnet's text>\r\n" on stdout (rf_printf). */
  return seds_core_print_error(error_code);
#endif
}

void die(const char *fmt, ...) {
  char buf[128];
  va_list args;

  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  while (1) {
    rf_printf("FATAL: %s\r\n", buf);
    HAL_Delay(1000);
  }
}
