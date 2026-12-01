#pragma once
/* RF air turns on SEDSnet network time, the per-turn beacon, and the CAN
 * duplicate filter for radio copies (docs/rfd900-air-budget.md, "Turn grid").
 * Pure helpers: no HAL, no router, so host tests compile them directly. */
#include <stdint.h>

/* The grid is locked while network time is valid and its error bound is at
 * most a quarter of the ground stations' slot guard (GroundStation26 slot
 * plan: ~4 ms of each slot guard is network-time error). */
#define RADIO_TURN_GRID_MAX_ERROR_US 4000U
/* The beacon is queued only this early in the grid turn, so it still starts
 * inside RF's 60 ms share of a 200 ms turn (30% of the period). */
#define RADIO_TURN_BEACON_LATEST_PCT 20U

/* Beacon: UART command frame (A6 5B) payload, 6 bytes. Wire item added with
 * the turn grid; GroundStation26 parses it (docs/backend/rfd-modem-check.md). */
#define RADIO_TURN_BEACON_LEN 6U
#define RADIO_TURN_BEACON_VERSION 1U
#define RADIO_TURN_BEACON_FLAG_LOCKED 0x01U
#define RADIO_TURN_BEACON_FLAG_ABORTED 0x02U
#define RADIO_TURN_BEACON_ABORTED_STATE 15U

static inline uint8_t radio_turn_grid_locked(uint8_t have_time, uint8_t have_status,
                                             uint32_t error_bound_us) {
  return have_time && have_status && error_bound_us <= RADIO_TURN_GRID_MAX_ERROR_US;
}

/* Fills the beacon for network time `net_ms`; flight state 0xFF = unknown. */
static inline void radio_turn_beacon_build(uint8_t out[RADIO_TURN_BEACON_LEN], uint64_t net_ms,
                                           uint32_t period_ms, uint8_t has_state,
                                           uint8_t state) {
  out[0] = 0x52U; /* 'R' */
  out[1] = 0x42U; /* 'B' */
  out[2] = RADIO_TURN_BEACON_VERSION;
  out[3] = (uint8_t)(net_ms / period_ms);
  out[4] = (uint8_t)(RADIO_TURN_BEACON_FLAG_LOCKED |
      (has_state && state == RADIO_TURN_BEACON_ABORTED_STATE ? RADIO_TURN_BEACON_FLAG_ABORTED : 0U));
  out[5] = has_state ? state : 0xFFU;
}

/* Whether this grid turn still needs its beacon: once per turn index (the
 * caller stores the index once the beacon is queued), and only early enough
 * in the turn. */
static inline uint8_t radio_turn_beacon_due(uint64_t net_ms, uint32_t period_ms,
                                            uint32_t last_turn) {
  const uint32_t turn = (uint32_t)(net_ms / period_ms);
  if (turn == last_turn ||
      (uint32_t)(net_ms % period_ms) >= period_ms * RADIO_TURN_BEACON_LATEST_PCT / 100U)
    return 0U;
  return 1U;
}

/* Radio-ingress duplicate filter for copies of Abort and commands. The
 * station now repeats an Abort in its safety slot every turn and the RRLS in
 * its own slot, all byte-identical copies of one SEDSnet packet; the router's
 * 16-entry recent-ID filter rolls over in well under a second of AV-bay
 * traffic and would route a copy to CAN again. A packet whose exact bytes
 * (type, length, trailing CRC32) arrived within the window is not routed
 * again; the first copy always is. Applied on radio ingress only, never to
 * the router's own CAN retransmissions. The window is shorter than the
 * station SDK's retry span (400 ms steps over 4.8 s), so a lost end-to-end
 * ACK is still answered by a later re-send. */
#define RADIO_CAN_DEDUPE_ENTRIES 8U
#define RADIO_CAN_DEDUPE_WINDOW_MS 1000U
typedef struct {
  uint32_t key[RADIO_CAN_DEDUPE_ENTRIES], at_ms[RADIO_CAN_DEDUPE_ENTRIES];
  uint8_t next;
} radio_can_dedupe_t;

/* One packet's identity: its type, length and trailing CRC32 (canonical and
 * side-transport frames end in the CRC32 of their other bytes). 0: none. */
static inline uint32_t radio_can_dedupe_key(uint32_t type, const uint8_t *bytes, uint16_t len) {
  if (len < 5U) return 0U;
  const uint32_t crc = (uint32_t)bytes[len - 4U] | ((uint32_t)bytes[len - 3U] << 8U) |
      ((uint32_t)bytes[len - 2U] << 16U) | ((uint32_t)bytes[len - 1U] << 24U);
  const uint32_t key = crc ^ type ^ ((uint32_t)len * 0x9E3779B1U);
  return key ? key : 1U;
}

/* 1: an identical copy left within the window; drop this one. */
static inline uint8_t radio_can_dedupe_seen(const radio_can_dedupe_t *c, uint32_t key,
                                            uint32_t now_ms) {
  for (uint32_t i = 0U; key && i < RADIO_CAN_DEDUPE_ENTRIES; ++i)
    if (c->key[i] == key && (uint32_t)(now_ms - c->at_ms[i]) < RADIO_CAN_DEDUPE_WINDOW_MS)
      return 1U;
  return 0U;
}

/* Records a copy that was routed. */
static inline void radio_can_dedupe_note(radio_can_dedupe_t *c, uint32_t key, uint32_t now_ms) {
  if (!key) return;
  c->key[c->next] = key;
  c->at_ms[c->next] = now_ms;
  c->next = (uint8_t)((c->next + 1U) % RADIO_CAN_DEDUPE_ENTRIES);
}
