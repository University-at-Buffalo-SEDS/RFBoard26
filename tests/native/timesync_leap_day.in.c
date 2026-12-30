/* RF hands SEDSnet a valid date on leap days (actual SDK, live functions).
 * RF is the network's GPS time source: each fix goes through
 * telemetry_set_unix_time_ms_locked() -> telemetry_unix_ms_to_utc() ->
 * seds_router_set_local_network_datetime_millis(). 29 February used to come
 * out as "March 0", which SEDSnet rejects, so RF could not lead with GPS time
 * on a leap day. Each date runs on a fresh RF + relayed consumer pair. */
#include "sedsnet.h"
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define TX_TIMER_TICKS_PER_SECOND 1000U
#define TELEMETRY_ENABLED 1
#define SEDS_FIRMWARE_SIM_TEST 0
#define TELEMETRY_TIMESYNC_MASTER_PRIO (1)
#define TELEMETRY_TIMESYNC_ROLE_CONSUMER 0U
#define TELEMETRY_TIMESYNC_ROLE_SOURCE 1U
#define TELEMETRY_TIMESYNC_SOURCE_TIMEOUT_MS 5000U
#define TELEMETRY_TIMESYNC_ANNOUNCE_INTERVAL_MS 2000U
#define TELEMETRY_TIMESYNC_REQUEST_INTERVAL_MS 2000U
#define TELEMETRY_GPS_UTC_ERROR_MS 20
#define SEDS_DT_ABORT ((uint32_t)135612662U)
#define SEDS_DT_FLIGHT_COMMAND ((uint32_t)223048036U)
@@HOLDOVER@@

typedef struct {SedsRouter *r; uint8_t created; uint64_t start_time;} RouterState;
static RouterState g_router;
static uint8_t g_local_unix_valid;
static uint64_t g_local_unix_ms;
static uint32_t g_local_unix_set_ms;
static uint64_t mono_ms = 1000U;
static unsigned long tx_time_get(void) { return (unsigned long)mono_ms; }
static uint64_t now_cb(void *user) { (void)user; return mono_ms; }

@@TELEMETRY:tx_raw_now_ms_locked@@
@@TELEMETRY:telemetry_timesync_is_source@@
@@TELEMETRY:telemetry_timesync_priority@@
@@TELEMETRY:telemetry_timesync_role@@
@@TELEMETRY:telemetry_unix_ms_to_utc@@
@@TELEMETRY:telemetry_apply_local_unix_time_locked@@
@@TELEMETRY:telemetry_configure_timesync_locked@@
@@TELEMETRY:telemetry_report_gps_utc_locked@@
@@TELEMETRY:telemetry_set_unix_time_ms_locked@@
@@TELEMETRY:telemetry_expire_gps_time_locked@@

/* A bounded wire between the two routers, delivered outside SDK callbacks. */
typedef struct {uint8_t bytes[2048]; size_t len;} Frame;
typedef struct {Frame frames[64]; unsigned count;} Wire;
static Wire to_peer, to_rf;
static unsigned rf_announces;
static uint64_t last_announce_time;

static void note_rf_frame(const uint8_t *bytes, size_t len) {
  SedsOwnedPacket *pkt = seds_pkt_unpack_owned(bytes, len);
  if (!pkt) return;
  SedsPacketView view;
  /* RF also relays the consumer's own holdover announces; count RF's. */
  if (seds_owned_pkt_view(pkt, &view) == SEDS_OK && view.ty == SEDS_DT_TIME_SYNC_ANNOUNCE &&
      view.sender_len == 2U && memcmp(view.sender, "RF", 2U) == 0) {
    rf_announces++;
    assert(view.payload_len == 2U * sizeof(uint64_t));
    memcpy(&last_announce_time, view.payload + sizeof(uint64_t), sizeof(uint64_t));
  }
  seds_owned_pkt_free(pkt);
}
static SedsResult wire_tx(const uint8_t *bytes, size_t len, void *user) {
  Wire *wire = (Wire *)user;
  if (wire == &to_peer) note_rf_frame(bytes, len);
  if (wire->count == 64U || len > sizeof wire->frames[0].bytes) return SEDS_OK;
  memcpy(wire->frames[wire->count].bytes, bytes, len);
  wire->frames[wire->count++].len = len;
  return SEDS_OK;
}
static void deliver(Wire *wire, SedsRouter *dst) {
  Wire copy = *wire;
  wire->count = 0U;
  for (unsigned i = 0; i < copy.count; i++)
    (void)seds_router_receive_packed(dst, copy.frames[i].bytes, copy.frames[i].len);
}

static SedsRouter *peer;
static void run_ms(uint64_t duration, uint64_t gps_epoch_base) {
  for (uint64_t t = 0; t < duration; t += 50U) {
    mono_ms += 50U;
    if (mono_ms % 1000U == 0U) telemetry_set_unix_time_ms_locked(gps_epoch_base + mono_ms);
    telemetry_expire_gps_time_locked();
    bool queued = false;
    assert(seds_router_poll_timesync(g_router.r, &queued) == SEDS_OK);
    assert(seds_router_poll_timesync(peer, &queued) == SEDS_OK);
    for (int round = 0; round < 4; round++) {
      (void)seds_router_process_all_queues(g_router.r);
      (void)seds_router_process_all_queues(peer);
      deliver(&to_peer, peer);
      deliver(&to_rf, g_router.r);
    }
  }
}

static long long diff_ms(uint64_t a, uint64_t b) { return (long long)a - (long long)b; }

static void check_date(uint64_t gps_ms, int32_t year, uint8_t month, uint8_t day) {
  int32_t y = 0; uint8_t mo = 0, d = 0, h = 0, mi = 0, s = 0; uint16_t ms = 0;
  assert(telemetry_unix_ms_to_utc(gps_ms, &y, &mo, &d, &h, &mi, &s, &ms));
  /* Reported now, enforced after SEDSnet has had its say on this date. */
  const bool date_ok = y == year && mo == month && d == day;
  if (!date_ok)
    printf("BAD_DATE %lld-%02u-%02u want %lld-%02u-%02u\n", (long long)y, mo, d,
           (long long)year, month, day);

  memset(&g_router, 0, sizeof g_router);
  memset(&to_peer, 0, sizeof to_peer);
  memset(&to_rf, 0, sizeof to_rf);
  g_local_unix_valid = 0U;
  g_local_unix_ms = 0U;
  rf_announces = 0U;
  last_announce_time = 0U;
  g_router.r = seds_router_new(now_cb, NULL, NULL, 0);
  peer = seds_router_new(now_cb, NULL, NULL, 0);
  assert(g_router.r && peer);
  assert(seds_router_set_sender_id(g_router.r, "RF", 2) == SEDS_OK);
  assert(seds_router_set_sender_id(peer, "AB", 2) == SEDS_OK);
  assert(seds_router_add_side_packed(g_router.r, "CAN", 3, wire_tx, &to_peer, false) >= 0);
  assert(seds_router_add_side_packed(peer, "CAN", 3, wire_tx, &to_rf, false) >= 0);
  assert(seds_router_configure_timesync(peer, true, 0U, 100U, 5000U, 2000U, 2000U) == SEDS_OK);
  assert(telemetry_configure_timesync_locked(g_router.r) == SEDS_OK);
  assert(!telemetry_timesync_is_source());

  /* The GPS fix: RF becomes the source and hands SEDSnet this date. */
  const uint64_t base = gps_ms - mono_ms;
  telemetry_set_unix_time_ms_locked(gps_ms);
  assert(telemetry_timesync_is_source());
  assert(telemetry_apply_local_unix_time_locked(g_router.r) == SEDS_OK);
  uint64_t rf_now = 0U, peer_now = 0U;
  assert(seds_router_get_network_time_ms(g_router.r, &rf_now) == SEDS_OK);
  assert(rf_now + 50U >= gps_ms && rf_now <= gps_ms + 50U);

  run_ms(6000U, base);
  assert(rf_announces >= 2U);
  assert(last_announce_time + 6100U >= base + mono_ms && last_announce_time <= base + mono_ms);
  assert(seds_router_get_network_time_ms(g_router.r, &rf_now) == SEDS_OK);
  assert(seds_router_get_network_time_ms(peer, &peer_now) == SEDS_OK);
  assert(rf_now + 250U >= base + mono_ms && rf_now <= base + mono_ms + 250U);
  assert(peer_now + 250U >= base + mono_ms && peer_now <= base + mono_ms + 250U);
  assert(date_ok);
  printf("DATE %04lld-%02u-%02u ok rf_error_ms=%lld peer_error_ms=%lld announces=%u\n",
         (long long)year, month, day, diff_ms(rf_now, base + mono_ms),
         diff_ms(peer_now, base + mono_ms), rf_announces);
  seds_router_free(peer);
  seds_router_free(g_router.r);
  peer = NULL;
  g_router.r = NULL;
}

int main(int argc, char **argv) {
  setvbuf(stdout, NULL, _IONBF, 0); /* keep lines printed before a failed assert */
  assert(argc == 2);
  assert(seds_schema_register_json_file(argv[1], strlen(argv[1])) == SEDS_OK);
  /* Noon, so the 6 s run stays inside the day; 2024-02-29 also at its last second. */
  check_date(1709078400000ULL + 43200000ULL, 2024, 2, 28);
  check_date(1709164800000ULL + 43200000ULL, 2024, 2, 29);
  check_date(1709164800000ULL + 86399000ULL - 6500ULL, 2024, 2, 29);
  check_date(1709251200000ULL + 43200000ULL, 2024, 3, 1);
  check_date(1835308800000ULL + 43200000ULL, 2028, 2, 28);
  check_date(1835395200000ULL + 43200000ULL, 2028, 2, 29);
  check_date(1835481600000ULL + 43200000ULL, 2028, 3, 1);
  check_date(1798502400000ULL + 43200000ULL, 2026, 12, 29);
  check_date(4107456000000ULL + 43200000ULL, 2100, 2, 28);
  check_date(4107542400000ULL + 43200000ULL, 2100, 3, 1);
  printf("LEAP_DAY_ALL_OK\n");
  return 0;
}
