#include "board_health.h"
#include "board_temperature.h"
#include "board_uptime.h"
#include "board_watchdog.h"
#include "rfd_modem_port.h"
#include "telemetry.h"
#include "main.h"
#include "seds/core/health.h"
#include <stdint.h>
#include <stdbool.h>
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "Board diagnostic words require little-endian encoding"
#endif
#ifdef TELEMETRY_USE_TLSF
extern volatile uint32_t g_telemetry_tlsf_live_bytes, g_telemetry_tlsf_peak_bytes, g_telemetry_tlsf_region_bytes, g_telemetry_tlsf_failures;
#endif
extern uint32_t board_health_can_rx_drops(void);
extern int telemetry_router_enter(void);
extern int telemetry_router_leave(void);
extern uint32_t board_health_uart_rx_drops(void);
extern void board_health_radio_tx_timing(uint32_t words[6]);
extern volatile uint32_t g_telemetry_service_faults;

void board_health_poll(SedsRouter *router)
{
#ifdef TELEMETRY_ENABLED
  static uint32_t last_report_ms;
  static uint32_t failures;
  if (!router) return;
  const uint64_t uptime = board_uptime_ticks();
  const uint32_t now = (uint32_t)uptime;
  if ((uint32_t)(now - last_report_ms) < 5000U) return;
  last_report_ms = now;
  board_temperature_poll();

  /* Words 0..4 and the TLSF words are the layout every board shares
   * (CoreLib HEALTH); word 6 and words 11..23 are this board's. */
  uint32_t words[SEDS_CORE_HEALTH_WORDS];
  seds_core_health_begin(words, uptime, BOARD_UPTIME_FREQUENCY_HZ);
  const uint32_t saved = __get_PRIMASK(); __disable_irq();
  words[5] = g_watchdog_reset_flags;
  /* Watchdog pending mask in bits 0..15; optional router services that failed
   * to start (telemetry.c TELEMETRY_SERVICE_*) in bits 16..23. */
  words[6] = (g_watchdog_missing_mask & 0xFFFFU) |
             ((g_telemetry_service_faults & 0xFFU) << 16U);
#ifdef TELEMETRY_USE_TLSF
  /* Exact existing occupied-byte counters. Avoid interrupt-disabled heap
   * walks, and do not mislabel occupied headroom as contiguous free space. */
  seds_core_health_put_tlsf(words, g_telemetry_tlsf_live_bytes, g_telemetry_tlsf_peak_bytes,
                            g_telemetry_tlsf_region_bytes, g_telemetry_tlsf_failures);
#endif
  words[12] = board_health_can_rx_drops();
  words[1] |= 8U; words[14] = board_health_uart_rx_drops();
  /* RF-only tagged block in words otherwise used for SD/ADC; flags 16/32/128 stay clear. */
  board_health_radio_tx_timing(&words[16]);
  __set_PRIMASK(saved);
  /* RF-only RFD modem check result in words 13/15/22; flags 4/32/64 stay clear. */
  {
    uint32_t modem[3];
    rfd_modem_port_status_words(modem);
    words[13] = modem[0]; words[15] = modem[1]; words[22] = modem[2];
  }
  words[11] = (uint32_t)seds_memory_admission_rejected();
  words[23] = failures;
  words[1] |= board_temperature_health_flags();
  if (!telemetry_router_enter()) { ++failures; return; }
  /* Network time quality in word 6 bits 24..31 (SEDSnet health byte). */
  {
    SedsTimeSyncStatus ts;
    if (seds_router_get_timesync_status(router, &ts) == SEDS_OK) {
      words[6] |= (uint32_t)ts.health_byte << 24U;
    }
  }
  /* Static UInt32 schema + exact little-endian bytes: use the existing
   * bounded byte path without pulling every generic numeric converter in. */
  const SedsResult result = seds_router_log_bytes_ex(router, SEDS_DT_BOARD_HEALTH,
      (const uint8_t *)words, sizeof(words), NULL, true);
  const int released = telemetry_router_leave();
  if (result != SEDS_OK || !released) ++failures;
#else
  (void)router;
#endif
}
