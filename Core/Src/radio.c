#include "radio.h"
#include "launchcore/image.h"
#include "uart_dma_rx.h"
#include "recovery_mesh.h"
#include "recovery_profile.h"
#include "radio_fec.h"
#include "main.h"
#include "sedsnet_config.h"
#include "tx_api.h"
#include <string.h>
#include "board_clock_us.h"
#include <stdint.h>
#include <stdio.h>

/* Tune these */
#define RADIO_UART_RX_BUF_SIZE         256
#define RADIO_UART_MAX_SUBSCRIBERS     8
#define RADIO_UART_TX_TIMEOUT_FLOOR_MS 100U
#define RADIO_UART_TX_TIMEOUT_MARGIN_MS 100U
/* Legacy E22 mode pins only require RADIO_E22_MODE_SETTLE_MS before AUX becomes
 * authoritative. A multi-second hold lets discovery fill the bounded radio
 * queue before its first byte can drain, delaying route convergence and
 * discarding the control packets needed to establish it. */
#define RADIO_UART_TX_STARTUP_DELAY_MS 5U
#define RADIO_UART_FRAME_SYNC_0        0xA5U
#define RADIO_UART_FRAME_SYNC_1        0x5AU
#define RADIO_UART_COMMAND_SYNC_0      0xA6U
#define RADIO_UART_COMMAND_SYNC_1      0x5BU
#define RADIO_UART_ASCII_SYNC_0        0xA7U
#define RADIO_UART_ASCII_SYNC_1        0x7AU
#define RADIO_UART_FRAME_HEADER_SIZE   4U
#define RADIO_UART_MAX_PAYLOAD_SIZE    1024U
#define RADIO_UART_FRAME_BUF_SIZE      (RADIO_UART_FRAME_HEADER_SIZE + RADIO_UART_MAX_PAYLOAD_SIZE)
#define RADIO_PACKET_SERVICE_CREDIT_CAP_MS (2U * 55U)
#define RADIO_UART_SCHED_FALLBACK_FLOW 0U
#define RADIO_UART_SCHED_CONTROL_FLOW  0xFFFFFFFFUL
#define RADIO_UART_PRIORITY_DISCOVERY       255U
#define RADIO_UART_PRIORITY_NETWORK_CONTROL 254U
#define RADIO_UART_PRIORITY_USER_MAX        253U
#define RADIO_UART_CLASS_APPLICATION         0U
#define RADIO_UART_CLASS_DISCOVERY           1U
#define RADIO_UART_CLASS_NETWORK_CONTROL     2U

/* How many RX chunks we can queue from ISR */
#ifndef RADIO_UART_RX_RING_DEPTH
#define RADIO_UART_RX_RING_DEPTH    4
#endif

#ifndef RADIO_UART_TX_QUEUE_DEPTH
#define RADIO_UART_TX_QUEUE_DEPTH   2
#endif

#ifndef RADIO_UART_TX_QUEUE_SLOTS
#define RADIO_UART_TX_QUEUE_SLOTS   12U
#endif

/* A continuously active RFD900x can refill the ISR ring while the telemetry
 * thread is draining it. Bound each pass so CAN routing, SEDSNet timers, and
 * outbound UART service cannot be starved by ingress forever. */
#ifndef RADIO_UART_RX_SERVICE_BUDGET
#define RADIO_UART_RX_SERVICE_BUDGET 8U
#endif

#ifndef RADIO_UART_SIM_RX_BYTE_BUDGET
#define RADIO_UART_SIM_RX_BYTE_BUDGET 128U
#endif

#define RADIO_UART_TX_QUEUE_BYTE_CAPACITY \
  (RADIO_UART_TX_QUEUE_DEPTH * RADIO_UART_FRAME_BUF_SIZE)
#define RADIO_UART_TX_CONTROL_RESERVE_BYTES 256U
#define RADIO_UART_TX_CONTROL_RESERVE_SLOTS 2U
/* Keep ordinary encoded history close to the UART. The SDK owns refused
 * work before encoding; protected controls retain the existing reserve. */
#ifndef RADIO_UART_TX_NORMAL_LOOKAHEAD_BYTES
#define RADIO_UART_TX_NORMAL_LOOKAHEAD_BYTES (192U + RADIO_UART_FRAME_HEADER_SIZE)
#endif
_Static_assert(RADIO_UART_TX_QUEUE_BYTE_CAPACITY >=
                   RADIO_UART_FRAME_BUF_SIZE + RADIO_UART_TX_CONTROL_RESERVE_BYTES,
               "Radio queue must hold a full schema frame plus control reserve");
_Static_assert(RADIO_UART_TX_QUEUE_SLOTS > RADIO_UART_TX_CONTROL_RESERVE_SLOTS,
               "Radio queue must retain general-traffic slots");

#ifndef RADIO_UART_TX_MAX_AGE_MS
#define RADIO_UART_TX_MAX_AGE_MS 1500U
#endif

#ifndef RADIO_UART_TX_FRAMES_PER_SERVICE
#define RADIO_UART_TX_FRAMES_PER_SERVICE 1U
#endif

#ifndef COMMAND_TRACE_PRINTS
#define COMMAND_TRACE_PRINTS 0
#endif

#ifndef RFBOARD_RADIO_LISTEN_ONLY
#define RFBOARD_RADIO_LISTEN_ONLY 0
#endif

// Modem MAC arbitration remains in RFD firmware. Capacity backpressure keeps
// UART admission below shared air capacity; only legacy LoRa uses AUX/turns.
#ifndef RFBOARD_LORA_SCHEDULER
#define RFBOARD_LORA_SCHEDULER 0
#endif

/* Async transparent modems may wait for a serial idle boundary before
 * emitting a short packet. This is independent of LoRa MAC/AUX gating. */
#ifndef RADIO_PACKET_GAP_MS
#define RADIO_PACKET_GAP_MS 15U
#endif
#ifndef RADIO_PACKET_BURST_MS
#define RADIO_PACKET_BURST_MS 250U
#endif
#if RADIO_PACKET_GAP_MS > 1000U || RADIO_PACKET_BURST_MS > 500U
#error "RFD packet gap/burst bounds exceed supported ranges"
#endif

#ifndef RADIO_AIR_BIT_RATE_BPS
#if RFBOARD_LORA_SCHEDULER
#define RADIO_AIR_BIT_RATE_BPS 64000U
#else
#define RADIO_AIR_BIT_RATE_BPS 30000U
#endif
#endif

#ifndef RADIO_AIR_SHARE_PERCENT
#if RFBOARD_LORA_SCHEDULER
#define RADIO_AIR_SHARE_PERCENT 40U
#else
#define RADIO_AIR_SHARE_PERCENT 100U
#endif
#endif

#if RADIO_AIR_SHARE_PERCENT < 1 || RADIO_AIR_SHARE_PERCENT > 100
#error "Radio air share must be between 1 and 100 percent"
#endif

#ifndef RADIO_AIR_FRAME_OVERHEAD_BYTES
#define RADIO_AIR_FRAME_OVERHEAD_BYTES 16U
#endif

#if RADIO_AIR_BIT_RATE_BPS < 1200 || RADIO_AIR_BIT_RATE_BPS > 1000000
#error "Radio air rate must be between 1200 and 1000000 bits per second"
#endif
#if RADIO_AIR_FRAME_OVERHEAD_BYTES > 256
#error "Radio frame overhead must be no more than 256 bytes"
#endif

#ifndef RADIO_TX_COOLDOWN_MS
#define RADIO_TX_COOLDOWN_MS 0U
#endif

#if RFBOARD_LORA_SCHEDULER && defined(RADIO_E22_M0_GPIO_Port) && defined(RADIO_E22_M0_Pin) && \
    defined(RADIO_E22_M1_GPIO_Port) && defined(RADIO_E22_M1_Pin)
#define RADIO_E22_HAS_MODE_PINS 1
#else
#define RADIO_E22_HAS_MODE_PINS 0
#endif

#if RFBOARD_LORA_SCHEDULER && defined(RADIO_E22_AUX_GPIO_Port) && defined(RADIO_E22_AUX_Pin)
#define RADIO_E22_HAS_AUX_PIN 1
#else
#define RADIO_E22_HAS_AUX_PIN 0
#endif

#ifndef RADIO_E22_MODE_SETTLE_MS
#define RADIO_E22_MODE_SETTLE_MS 2U
#endif

typedef struct {
  radio_rx_cb_t cb;
  void *user;
} radio_sub_t;

typedef struct {
  uint16_t len;
  uint8_t  data[RADIO_UART_RX_BUF_SIZE];
} radio_rx_item_t;

typedef struct {
  uint16_t len;
  uint32_t flow_id;
  uint32_t enqueued_ms;
  uint8_t priority;
  uint8_t is_heartbeat;
  uint8_t control_class;
  uint8_t data[RADIO_UART_FRAME_BUF_SIZE];
  uint8_t uart_frames; /* Uses the existing trailing alignment byte. */
} radio_tx_item_t;

typedef struct {
  uint16_t len;
  uint16_t offset;
  uint32_t flow_id;
  uint32_t enqueued_ms;
  uint8_t priority;
  uint8_t is_heartbeat;
  uint8_t control_class;
  uint8_t uart_frames; /* Uses the existing descriptor padding byte. */
} radio_tx_queue_item_t;

static UART_HandleTypeDef *g_huart = NULL;
static uint8_t g_rx_buf[RADIO_UART_RX_BUF_SIZE];
static uint16_t g_rx_dma_position;
static radio_sub_t g_subs[RADIO_UART_MAX_SUBSCRIBERS];
static uint8_t g_frame_buf[RADIO_UART_FRAME_BUF_SIZE];
/* Bound a corrupted length header without scanning arbitrary packet payloads
 * for sync bytes. Unsigned elapsed time remains valid across tick wrap. */
#define RADIO_PARTIAL_FRAME_TIMEOUT_MS 2000U
static uint32_t g_partial_frame_started_ms;
static uint8_t g_partial_frame_waiting;
static uint16_t g_frame_len = 0U; /* Frame capacity is fixed at 1028 bytes. */
static uint8_t g_current_rx_is_command_frame = 0U;

/* ISR -> thread ring buffer */
#define RADIO_UART_RX_RING_BYTES (RADIO_UART_RX_RING_DEPTH * RADIO_UART_RX_BUF_SIZE)
#if RADIO_UART_RX_RING_BYTES <= UINT16_MAX
typedef uint16_t radio_rx_index_t;
#else
typedef uint32_t radio_rx_index_t;
#endif
static volatile radio_rx_index_t g_rx_head = 0; /* pop index */
static volatile radio_rx_index_t g_rx_tail = 0; /* push index */
static volatile radio_rx_index_t g_rx_count = 0;
/* Short IDLE callbacks must consume only their bytes, not a full DMA slot.
 * This retains the existing capacity and saves the old per-slot lengths. */

static uint8_t g_rx_ring[RADIO_UART_RX_RING_BYTES];
static volatile uint32_t g_rx_isr_chunks = 0;
static volatile uint32_t g_rx_isr_bytes = 0;
static volatile uint32_t g_rx_isr_drops = 0;
volatile uint32_t g_radio_rx_frames_ok = 0;
static volatile uint32_t g_rx_sync_loss = 0;
static volatile uint32_t g_rx_bad_len = 0;
static volatile uint32_t g_rx_crc_errors = 0;
static volatile uint32_t g_rx_irq_events = 0;
static volatile uint64_t g_rx_event_us = 0;
/* Recent RX events: received byte total and instant, so a frame is stamped
 * at its own last byte (the station writes several frames at once and the
 * idle event comes after all of them). */
#define RADIO_RX_EVENTS 8U
static struct { uint32_t bytes; uint64_t us; } g_rx_events[RADIO_RX_EVENTS];
static uint8_t g_rx_event_head;
/* Bytes taken out of the RX ring: framed, read by the modem check or cleared.
 * It must count every byte g_rx_isr_bytes counts, or frame ends fall before
 * the events that cover them and frames are stamped early. */
static uint32_t g_rx_appended_bytes;
static uint32_t g_rx_frame_end_bytes;
static void radio_rx_note_event(uint32_t bytes_total, uint64_t us)
{
  g_rx_events[g_rx_event_head].bytes = bytes_total;
  g_rx_events[g_rx_event_head].us = us;
  g_rx_event_head = (uint8_t)((g_rx_event_head + 1U) % RADIO_RX_EVENTS);
}
/* The frame ending at byte total `frame_end` arrived at the first recorded
 * event covering it, less the bytes received after it (10 bit times each). */
static uint64_t radio_rx_frame_us(uint32_t frame_end, uint32_t baud)
{
  uint8_t best = RADIO_RX_EVENTS;
  uint32_t best_after = 0U;
  for (uint8_t i = 0U; i < RADIO_RX_EVENTS; ++i) {
    if (g_rx_events[i].us == 0ULL) continue;
    const uint32_t after = g_rx_events[i].bytes - frame_end;
    if ((int32_t)after < 0) continue;
    if (best == RADIO_RX_EVENTS || after < best_after) { best = i; best_after = after; }
  }
  if (best == RADIO_RX_EVENTS) return 0ULL;
  const uint64_t back = baud ? ((uint64_t)best_after * 10ULL * 1000000ULL) / baud : 0ULL;
  return g_rx_events[best].us > back ? g_rx_events[best].us - back : 0ULL;
}
/* One watched time sync frame: 1 queued, 2 in the active DMA, 3 sent.
 * `tail`: bytes that follow it in that DMA (a turn writes one burst). */
#define RADIO_TS_WATCH_MAX 72U
static struct {
  volatile uint8_t state;
  uint8_t len;
  uint16_t tail;
  volatile uint64_t us;
  uint8_t bytes[RADIO_TS_WATCH_MAX];
} g_ts_watch;
/* Bytes after the queued watched frame in `data`, or -1 when it is not in it. */
static int32_t radio_ts_watch_find(const uint8_t *data, uint16_t len)
{
  if (g_ts_watch.state != 1U || len < g_ts_watch.len) return -1;
  for (uint16_t i = 0U; i + g_ts_watch.len <= len; ++i) {
    if (memcmp(&data[i], g_ts_watch.bytes, g_ts_watch.len) == 0)
      return (int32_t)(len - (i + g_ts_watch.len));
  }
  return -1;
}
/* The watched frame is in this DMA: note how many bytes follow it. */
static void radio_ts_watch_note_dma(const uint8_t *data, uint16_t len)
{
  const int32_t tail = radio_ts_watch_find(data, len);
  if (tail < 0) return;
  g_ts_watch.tail = (uint16_t)tail;
  g_ts_watch.state = 2U;
}
/* The radio UART's configured baud rate (8N1 byte = 10 bit times). */
static uint32_t radio_ts_watch_baud(void)
{
  const uint32_t baud = (g_huart != NULL) ? g_huart->Init.BaudRate : 0U;
  return baud ? baud : RADIO_BAUD_RATE;
}
/* DMA complete at `now_us`: the frame's own last byte left the UART `tail`
 * byte times (10 bits each) earlier. That is the edge the station stamps on
 * receipt, so the modem's air delay is the same both ways. */
static void radio_ts_watch_note_complete(uint64_t now_us, uint32_t baud)
{
  if (g_ts_watch.state != 2U) return;
  const uint64_t after = baud ? ((uint64_t)g_ts_watch.tail * 10ULL * 1000000ULL) / baud : 0ULL;
  g_ts_watch.us = now_us > after ? now_us - after : 0ULL;
  g_ts_watch.state = 3U;
}
static volatile uint32_t g_rx_errors = 0;
static volatile uint32_t g_rx_restart_errors = 0;
static volatile uint8_t g_rx_restart_pending = 0U;
static uint8_t g_rx_recovery_waiting = 0U;
static uint32_t g_rx_recovery_due_ms = 0U;
volatile uint32_t g_radio_rx_recoveries = 0U;
volatile uint32_t g_radio_rx_service_passes __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_radio_rx_service_budget_hits __attribute__((used, externally_visible)) = 0U;
static volatile uint16_t g_last_rx_len = 0U;
static volatile uint8_t g_last_rx_preview_len = 0U;
static volatile uint8_t g_last_rx_preview[16];
static volatile uint16_t g_last_frame_payload_len = 0U;
static volatile uint8_t g_last_frame_kind = 0U;
static volatile uint8_t g_last_frame_preview_len = 0U;
static volatile uint8_t g_last_frame_preview[16];
static volatile uint32_t g_rx_pin_samples_high = 0U;
static volatile uint32_t g_rx_pin_samples_low = 0U;
static volatile uint32_t g_rx_pin_edges = 0U;
static volatile uint8_t g_rx_pin_last = 0xFFU;
static TX_MUTEX g_radio_tx_queue_mutex;
static uint8_t g_radio_tx_queue_mutex_ready = 0U;
/* Keep the fixed transport queue outside the ThreadX byte pool. The recovered
 * pool space is assigned to the isolated SEDSNet allocator so routed bursts
 * cannot fragment networking memory needed by the next large packet. */
static radio_tx_queue_item_t g_tx_queue[RADIO_UART_TX_QUEUE_SLOTS];
static uint8_t g_tx_queue_bytes[RADIO_UART_TX_QUEUE_BYTE_CAPACITY];
/* Narrow only private bounded indices. Larger configured capacities retain
 * 32-bit metadata; queue slots, payload bytes and allocator pools are unchanged. */
#if RADIO_UART_TX_QUEUE_BYTE_CAPACITY <= UINT16_MAX
static uint16_t g_tx_queue_bytes_used = 0U;
#else
static uint32_t g_tx_queue_bytes_used = 0U;
#endif
#if RADIO_UART_TX_QUEUE_SLOTS <= UINT8_MAX
static uint8_t g_tx_count = 0U;
#else
static uint32_t g_tx_count = 0U;
#endif
volatile uint32_t g_tx_drops = 0U;
volatile uint32_t g_tx_drop_oldest = 0U;
volatile uint32_t g_tx_drop_same_flow = 0U;
volatile uint32_t g_tx_drop_stale = 0U;
volatile uint32_t g_tx_drop_control = 0U;
volatile uint32_t g_tx_drop_discovery = 0U;
volatile uint32_t g_tx_drop_network_control = 0U;
volatile uint32_t g_tx_drop_application = 0U;
volatile uint32_t g_tx_drop_heartbeat = 0U;
static volatile uint32_t g_tx_enqueued = 0U;
static volatile uint32_t g_tx_budget_misses = 0U;
volatile uint32_t g_radio_tx_ok = 0U;
static volatile uint32_t g_tx_errors = 0U;
static volatile uint32_t g_tx_timeouts = 0U;
static volatile uint32_t g_tx_busy = 0U;
static volatile uint32_t g_tx_startup_delays = 0U;
static volatile uint32_t g_tx_startup_drops = 0U;
static uint32_t g_tx_last_flow_id = RADIO_UART_SCHED_FALLBACK_FLOW;
static radio_tx_item_t g_tx_dma_item;
static volatile uint8_t g_tx_dma_busy = 0U;
static volatile uint8_t g_tx_dma_preserves_rx = 0U;
static volatile uint32_t g_tx_dma_started = 0U;
static volatile uint32_t g_tx_dma_complete = 0U;
volatile uint32_t g_tx_dma_recoveries = 0U;
/* BOARD_HEALTH window: canonical ACK frames from enqueue to UART DMA
 * complete, and owned queue depth in descriptors. */
static volatile uint32_t g_tx_ack_wait_frames;
static volatile uint32_t g_tx_ack_wait_sum_ms;
static volatile uint32_t g_tx_ack_wait_max_ms;
static volatile uint32_t g_tx_queue_high_water;
/* ACK frames in the item dequeued for the next DMA, and the summed enqueue
 * offsets of batched frames after the oldest. DMA item storage is fixed. */
static uint32_t g_tx_dma_ack_offset_ms;
static uint8_t g_tx_dma_ack_frames;
static volatile uint32_t g_tx_dma_started_at_ms = 0U;
static volatile uint32_t g_tx_quiet_until_ms = 0U;
/* Startup modem check owns the UART: no frame TX, and RX bytes go to it. */
static volatile uint8_t g_radio_modem_hold;
static volatile uint8_t g_tx_air_budget_active;
#if !RFBOARD_LORA_SCHEDULER
static volatile uint8_t g_tx_independent_streak;
static volatile uint32_t g_tx_packet_started_ms;
#ifndef RADIO_TURN_PERIOD_MS
#define RADIO_TURN_PERIOD_MS 0U
#endif
#if RADIO_TURN_PERIOD_MS > 0 && !RFBOARD_LORA_SCHEDULER
/* Air turns (profile transport.turn_period_ms; GroundStation26
 * docs/backend/rfd-modem-check.md "Turn-taking"). Two ASYNC modems that
 * transmit at once both lose their packets (bench: 97-99% lost when both
 * ends sent 20 packets/s). RF writes one burst per turn, frames queued
 * meanwhile coalesce into it, and the station answers in the gap after it. */
/* 30% of the period: the AV bay's telemetry (about 1.4-1.5 KB/s) must fit in
 * five bursts a second. At 15% (about 345 B per burst at 115200 baud) RF's
 * queue grew without bound in the faithful fullnet and AV-bay data reached
 * the station 7.5 s late. A 60 ms burst is about 90 ms on air, which leaves
 * the station its 20 ms quiet gap and write well inside the 200 ms turn. */
#define RADIO_TURN_BURST_MS ((RADIO_TURN_PERIOD_MS * 30U) / 100U)
/* The burst closes once RF's UART has been idle this long inside it (half of
 * S6): a frame that arrives later (FC/PB telemetry keeps arriving over CAN)
 * would reach the modem as a separate air packet after the station began its
 * gap write, and both were lost (fullnet: RF GPS and board health). Such a
 * frame waits for the next turn; ABORT acks and other control frames may
 * still start while the turn's burst lasts. */
#define RADIO_TURN_IDLE_CLOSE_MS 5U
static volatile uint32_t g_tx_turn_started_ms;
static volatile uint8_t g_tx_turn_open;
static volatile uint8_t g_tx_turn_writing, g_tx_turn_has_end;
static volatile uint32_t g_tx_turn_last_end_ms;
/* Turn grid on SEDSnet network time (GroundStation26 docs/backend/
 * radio-slot-grid.md): turn k starts where network
 * time % period == 0, so ground stations place their gap slots through
 * missed bursts. One word, written by the telemetry thread every loop pass
 * and read here: bit 31 locked, bits 0..15 (network - local ms) % period.
 * Network time already carries SEDSnet's learned rate, so the per-pass
 * refresh corrects the HSI's ~1% drift every turn; local ms only measure
 * within a turn. 0 (unlocked): traffic-triggered turns as before. */
#define RADIO_TURN_GRID_LOCKED 0x80000000UL
static volatile uint32_t g_tx_turn_grid;
static void __attribute__((unused)) radio_uart_turn_grid_note(uint32_t now, uint8_t locked,
                                                         uint32_t net_phase)
{
  g_tx_turn_grid = locked ? (RADIO_TURN_GRID_LOCKED |
      ((net_phase % RADIO_TURN_PERIOD_MS) + RADIO_TURN_PERIOD_MS - now % RADIO_TURN_PERIOD_MS) %
          RADIO_TURN_PERIOD_MS) : 0U;
}
/* ms since the current grid turn began; 0 while unlocked. */
static uint32_t radio_uart_turn_grid_phase(uint32_t now)
{
  const uint32_t grid = g_tx_turn_grid;
  if (!(grid & RADIO_TURN_GRID_LOCKED)) return 0U;
  return (now % RADIO_TURN_PERIOD_MS + (grid & 0xFFFFU)) % RADIO_TURN_PERIOD_MS;
}
/* A frame starts on the UART: it opens a turn unless one is open (on the
 * grid, the turn began at its boundary). */
static void radio_uart_turn_note_start(uint32_t now)
{
  if (!g_tx_turn_open) {
    g_tx_turn_started_ms = now - radio_uart_turn_grid_phase(now);
    g_tx_turn_open = 1U;
    g_tx_turn_has_end = 0U;
  }
  g_tx_turn_writing = 1U;
}
/* A write finished on the UART. */
static void __attribute__((unused)) radio_uart_turn_note_end(uint32_t now)
{
  if (!g_tx_turn_open) return;
  g_tx_turn_writing = 0U;
  g_tx_turn_last_end_ms = now;
  g_tx_turn_has_end = 1U;
}
/* Milliseconds before another frame may start: none inside the turn's
 * burst (for an ordinary frame, only until the UART goes idle), then quiet
 * until the turn's period has passed. */
static uint32_t radio_uart_turn_remaining_for(uint32_t now, uint8_t critical)
{
  if (g_tx_turn_open) {
    const uint32_t elapsed = now - g_tx_turn_started_ms;
    if (elapsed < RADIO_TURN_BURST_MS) {
      if (!critical && g_tx_turn_has_end && !g_tx_turn_writing &&
          (uint32_t)(now - g_tx_turn_last_end_ms) >= RADIO_TURN_IDLE_CLOSE_MS)
        return RADIO_TURN_PERIOD_MS - elapsed;
      return 0U;
    }
    if (elapsed < RADIO_TURN_PERIOD_MS) return RADIO_TURN_PERIOD_MS - elapsed;
    g_tx_turn_open = 0U;
  }
  /* On the grid a turn opens only inside RF's share of a grid turn. */
  const uint32_t phase = radio_uart_turn_grid_phase(now);
  return phase < RADIO_TURN_BURST_MS ? 0U : RADIO_TURN_PERIOD_MS - phase;
}
static uint32_t radio_uart_turn_remaining_ms(uint32_t now)
{
  return radio_uart_turn_remaining_for(now, 1U);
}
/* UART bytes that still fit in the open turn's burst (a whole burst when no
 * turn is open: the next frame opens one; on the grid, what is left of the
 * grid turn's share). One DMA write must not run past RF's turn share into
 * the station's gap. */
static uint32_t radio_uart_turn_bytes_left(uint32_t now)
{
  const uint32_t elapsed = g_tx_turn_open ? now - g_tx_turn_started_ms
                                          : radio_uart_turn_grid_phase(now);
  if (elapsed >= RADIO_TURN_BURST_MS) return 0U;
  return (uint32_t)(RADIO_TURN_BURST_MS - elapsed) * RADIO_BAUD_RATE / 10000U;
}
#endif
static uint32_t radio_uart_bundle_limit(void);
static volatile uint32_t g_tx_packet_until_ms;
static volatile uint8_t g_tx_packet_active;
static volatile uint32_t g_tx_last_forced_boundary_ms;
static volatile uint8_t g_tx_completed_service_credit_ms;
static volatile uint8_t g_tx_pending_service_ms;
static uint8_t g_tx_ack_only_admission;
static uint64_t g_tx_closed_ack_ids[4];
static uint8_t g_tx_closed_ack_count;
static uint8_t g_tx_closed_ack_cursor;

#endif
static volatile uint32_t g_aux_busy_count = 0U;
static volatile uint32_t g_e22_mode0_set_at_ms = 0U;

static uint32_t radio_hash_update(uint32_t hash, const uint8_t *data, size_t len) {
  for (size_t i = 0U; i < len; i++) {
    hash ^= (uint32_t)data[i];
    hash *= 16777619UL;
  }
  return hash;
}

static uint32_t radio_hash_finish(uint32_t hash) {
  return (hash == RADIO_UART_SCHED_FALLBACK_FLOW) ? 1UL : hash;
}

static uint32_t radio_hash_type_and_sender(uint64_t data_type,
                                           const uint8_t *sender,
                                           size_t sender_len) {
  uint32_t hash = 2166136261UL;

  for (uint32_t i = 0U; i < 8U; i++) {
    const uint8_t byte = (uint8_t)((data_type >> (8U * i)) & 0xFFU);
    hash = radio_hash_update(hash, &byte, 1U);
  }

  hash = radio_hash_update(hash, sender, sender_len);
  return radio_hash_finish(hash);
}

static uint8_t radio_read_uleb128(const uint8_t *data, size_t len,
                                  size_t *offset, uint64_t *out) {
  uint64_t value = 0ULL;
  uint32_t shift = 0U;

  if (!data || !offset || !out || *offset >= len) {
    return 0U;
  }

  for (uint32_t i = 0U; i < 10U && *offset < len; i++) {
    uint8_t byte = data[(*offset)++];
    value |= ((uint64_t)(byte & 0x7FU)) << shift;
    if ((byte & 0x80U) == 0U) {
      *out = value;
      return 1U;
    }
    shift += 7U;
  }

  return 0U;
}

static uint32_t radio_uart_flow_id_from_payload(const uint8_t *payload, size_t len,
                                                uint64_t *data_type_out) {
  size_t offset = 0U;
  uint64_t data_type = 0ULL;
  uint64_t source_address = 0ULL;
  uint8_t source_bytes[4];

  if (!payload || len < 3U) {
    return RADIO_UART_SCHED_FALLBACK_FLOW;
  }

  /* SEDSnet 7 canonical prelude: flags, type, source address (side-transport
   * frames, first byte with both 0x60 bits set, carry no visible header). */
  if ((payload[offset++] & 0x60U) == 0x60U ||
      !radio_read_uleb128(payload, len, &offset, &data_type)) {
    return RADIO_UART_SCHED_FALLBACK_FLOW;
  }
  if (data_type_out != NULL) {
    *data_type_out = data_type;
  }
  if (!radio_read_uleb128(payload, len, &offset, &source_address) ||
      source_address == 0ULL || source_address > UINT32_MAX) {
    return RADIO_UART_SCHED_FALLBACK_FLOW;
  }

  source_bytes[0] = (uint8_t)(source_address & 0xFFU);
  source_bytes[1] = (uint8_t)((source_address >> 8U) & 0xFFU);
  source_bytes[2] = (uint8_t)((source_address >> 16U) & 0xFFU);
  source_bytes[3] = (uint8_t)((source_address >> 24U) & 0xFFU);
  return radio_hash_type_and_sender(data_type, source_bytes, sizeof(source_bytes));
}

static uint8_t radio_uart_user_priority(uint64_t data_type) {
#ifdef TELEMETRY_ENABLED
  SedsDataTypeInfo info = {0};

  if (data_type > UINT32_MAX ||
      seds_dtype_get_info((uint32_t)data_type, NULL, 0U, &info) != SEDS_OK ||
      !info.exists) {
    return 0U;
  }

  return (info.priority > RADIO_UART_PRIORITY_USER_MAX)
             ? RADIO_UART_PRIORITY_USER_MAX
             : info.priority;
#else
  (void)data_type;
  return 0U; /* No runtime network schema in a telemetry-disabled build. */
#endif
}

static uint8_t radio_uart_packet_priority(uint64_t data_type) {
  /* Discovery establishes the routes required by every other packet. */
  if ((data_type >= 7ULL && data_type <= 12ULL) ||
      (data_type >= 15ULL && data_type <= 17ULL)) {
    return RADIO_UART_PRIORITY_DISCOVERY;
  }

  /* Managed-variable control/value traffic and the network's persisted
   * variables share the same transport priority as time synchronization. */
  if ((data_type >= 4ULL && data_type <= 6ULL) ||
      data_type == 13ULL || data_type == 14ULL ||
      data_type == (uint64_t)SEDS_DT_FLIGHT_STATE ||
      data_type == (uint64_t)SEDS_DT_AV_BAY_UNDERGLOW ||
      data_type == 134ULL) {
    return RADIO_UART_PRIORITY_NETWORK_CONTROL;
  }

  /* Preserve the schema's custom ordering below the reserved network bands. */
  return radio_uart_user_priority(data_type);
}

static uint8_t radio_uart_packet_class(uint64_t data_type) {
  if ((data_type >= 7ULL && data_type <= 12ULL) ||
      (data_type >= 15ULL && data_type <= 17ULL)) {
    return RADIO_UART_CLASS_DISCOVERY;
  }
  if ((data_type >= 4ULL && data_type <= 6ULL) ||
      data_type == 13ULL || data_type == 14ULL ||
      data_type == (uint64_t)SEDS_DT_FLIGHT_STATE ||
      data_type == (uint64_t)SEDS_DT_AV_BAY_UNDERGLOW ||
      data_type == 134ULL) {
    return RADIO_UART_CLASS_NETWORK_CONTROL;
  }
  return RADIO_UART_CLASS_APPLICATION;
}

static uint32_t radio_uart_flow_id_from_frame(const uint8_t *data, uint16_t len,
                                              uint8_t *priority_out,
                                              uint8_t *is_heartbeat_out,
                                              uint8_t *control_class_out) {
  uint16_t payload_len;
  uint64_t data_type = 0ULL;

  if (priority_out != NULL) {
    *priority_out = 0U;
  }
  if (is_heartbeat_out != NULL) {
    *is_heartbeat_out = 0U;
  }
  if (control_class_out != NULL) {
    *control_class_out = RADIO_UART_CLASS_APPLICATION;
  }

  if (!data || len < RADIO_UART_FRAME_HEADER_SIZE) {
    return RADIO_UART_SCHED_FALLBACK_FLOW;
  }

  if (data[0] != RADIO_UART_FRAME_SYNC_0 || data[1] != RADIO_UART_FRAME_SYNC_1) {
    return RADIO_UART_SCHED_CONTROL_FLOW;
  }

  payload_len = (uint16_t)data[2] | ((uint16_t)data[3] << 8U);
  if (payload_len == 0U ||
      payload_len > RADIO_UART_MAX_PAYLOAD_SIZE ||
      (uint16_t)(payload_len + RADIO_UART_FRAME_HEADER_SIZE) > len) {
    return RADIO_UART_SCHED_FALLBACK_FLOW;
  }

  const uint32_t flow_id = radio_uart_flow_id_from_payload(
      &data[RADIO_UART_FRAME_HEADER_SIZE], payload_len, &data_type);
  if (priority_out != NULL && flow_id != RADIO_UART_SCHED_FALLBACK_FLOW) {
    *priority_out = radio_uart_packet_priority(data_type);
  }
  if (is_heartbeat_out != NULL) {
    *is_heartbeat_out =
        (data_type == (uint64_t)SEDS_DT_HEARTBEAT) ? 1U : 0U;
  }
  if (control_class_out != NULL && flow_id != RADIO_UART_SCHED_FALLBACK_FLOW) {
    *control_class_out = radio_uart_packet_class(data_type);
  }
  return flow_id;
}

static void radio_uart_classify_packet_drop(uint8_t priority,
                                            uint8_t is_heartbeat,
                                            uint8_t control_class) {
  if (priority >= RADIO_UART_PRIORITY_NETWORK_CONTROL) {
    g_tx_drop_control++;
    if (control_class == RADIO_UART_CLASS_DISCOVERY) {
      g_tx_drop_discovery++;
    } else {
      g_tx_drop_network_control++;
    }
  } else if (is_heartbeat) {
    g_tx_drop_heartbeat++;
  } else {
    g_tx_drop_application++;
  }
}

static void radio_uart_store_preview(volatile uint8_t *dst,
                                     volatile uint8_t *dst_len,
                                     const uint8_t *src,
                                     size_t len) {
  size_t preview_len = len;
  if (preview_len > 16U) {
    preview_len = 16U;
  }
  if (src && preview_len > 0U) {
    for (size_t i = 0U; i < preview_len; i++) {
      dst[i] = src[i];
    }
  }
  *dst_len = (uint8_t)preview_len;
}

static HAL_StatusTypeDef radio_uart_lock_tx_queue(void) {
  if (!g_radio_tx_queue_mutex_ready) {
    return HAL_ERROR;
  }
  return (tx_mutex_get(&g_radio_tx_queue_mutex, TX_WAIT_FOREVER) == TX_SUCCESS) ? HAL_OK : HAL_ERROR;
}

static void radio_uart_unlock_tx_queue(void) {
  if (g_radio_tx_queue_mutex_ready) {
    (void)tx_mutex_put(&g_radio_tx_queue_mutex);
  }
}

static void radio_uart_sample_rx_pin(void)
{
  const uint8_t rx_high =
      (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_SET) ? 1U : 0U;

  if (rx_high) {
    g_rx_pin_samples_high++;
  } else {
    g_rx_pin_samples_low++;
  }

  if (g_rx_pin_last != 0xFFU && g_rx_pin_last != rx_high) {
    g_rx_pin_edges++;
  }
  g_rx_pin_last = rx_high;
}

static uint32_t radio_uart_queue_index_at_offset(uint32_t offset) {
  return offset;
}

static uint32_t radio_uart_air_ms(uint16_t len);
static uint32_t radio_now_ms(void);
#if !RFBOARD_LORA_SCHEDULER
static void radio_uart_note_heard_air(uint32_t bytes);
#endif
static uint8_t radio_uart_independent_control(const uint8_t *data, uint16_t len,
                                             uint8_t priority);

static void radio_e22_force_mode0(void)
{
#if RADIO_E22_HAS_MODE_PINS
  HAL_GPIO_WritePin(RADIO_E22_M0_GPIO_Port, RADIO_E22_M0_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(RADIO_E22_M1_GPIO_Port, RADIO_E22_M1_Pin, GPIO_PIN_RESET);
#endif
  g_e22_mode0_set_at_ms = HAL_GetTick();
}

static uint8_t radio_e22_aux_high(void)
{
#if RADIO_E22_HAS_AUX_PIN
  return (HAL_GPIO_ReadPin(RADIO_E22_AUX_GPIO_Port, RADIO_E22_AUX_Pin) == GPIO_PIN_SET) ? 1U : 0U;
#else
  return 1U;
#endif
}

static uint8_t radio_e22_ready_for_uart(void)
{
#if !RFBOARD_LORA_SCHEDULER
  return 1U;
#else
  const uint32_t now_ms = HAL_GetTick();

  if ((uint32_t)(now_ms - g_e22_mode0_set_at_ms) < RADIO_E22_MODE_SETTLE_MS) {
    g_aux_busy_count++;
    return 0U;
  }

  if (!radio_e22_aux_high()) {
    g_aux_busy_count++;
    return 0U;
  }

  return 1U;
#endif
}

static void radio_uart_remove_queue_index(uint32_t index) {
  if (index >= g_tx_count) {
    return;
  }

  const uint32_t removed_offset = g_tx_queue[index].offset;
  const uint32_t removed_len = g_tx_queue[index].len;
  const uint32_t bytes_after =
      g_tx_queue_bytes_used - removed_offset - removed_len;
  if (bytes_after > 0U) {
    memmove(&g_tx_queue_bytes[removed_offset],
            &g_tx_queue_bytes[removed_offset + removed_len], bytes_after);
  }
  g_tx_queue_bytes_used -= removed_len;

  for (uint32_t i = 0U; i < g_tx_count; i++) {
    if (i != index && g_tx_queue[i].offset > removed_offset) {
      g_tx_queue[i].offset = (uint16_t)(g_tx_queue[i].offset - removed_len);
    }
  }
  if (index + 1U < g_tx_count) {
    memmove(&g_tx_queue[index], &g_tx_queue[index + 1U],
            (g_tx_count - index - 1U) * sizeof(g_tx_queue[0]));
  }
  g_tx_count--;
}

/* Called under the TX mutex. A retried DMA batch still owns every original
 * UART-frame slot even though its bytes now share one queue descriptor. */
static uint32_t radio_uart_owned_frame_count(void)
{
  uint32_t count = 0U;
  for (uint32_t i = 0U; i < g_tx_count; ++i)
    count += g_tx_queue[i].uart_frames ? g_tx_queue[i].uart_frames : 1U;
  return count;
}

static void radio_uart_note_queue_depth_locked(void) {
  if (g_tx_count > g_tx_queue_high_water) g_tx_queue_high_water = g_tx_count;
}

static void radio_uart_drop_stale_locked(uint32_t now_ms) {
  uint32_t i = 0U;

  while (i < g_tx_count) {
    uint32_t idx = radio_uart_queue_index_at_offset(i);
    if (g_tx_queue[idx].priority < RADIO_UART_PRIORITY_NETWORK_CONTROL &&
        (uint32_t)(now_ms - g_tx_queue[idx].enqueued_ms) >= RADIO_UART_TX_MAX_AGE_MS) {
      radio_uart_remove_queue_index(idx);
      g_tx_drops++;
      g_tx_drop_stale++;
      continue;
    }
    i++;
  }
}

/* GPS_NAV reaches the FC over CAN at the fix rate (RF_GPS_DATA_RATE_HZ, the
 * FC's estimator wants it) but the radio keeps the station's budget: per
 * sender and type, at most one GPS_NAV or GPS_DATA frame per
 * RF_RADIO_GPS_PERIOD_MS goes on air
 * (the RF board's own fixes and the FC's relayed Recovery reports are thinned
 * separately, so neither starves the other). Both are unreliable and
 * latest-value streams: a thinned frame is simply not sent. Frames whose type
 * is not visible (side-transport, compact) are never thinned. */
#ifndef RF_RADIO_GPS_PERIOD_MS
#define RF_RADIO_GPS_PERIOD_MS 1000U
#endif
#define RADIO_GPS_PERIOD_SLACK_MS 50U
#define RADIO_GPS_FLOWS 4U
static struct { uint32_t flow_id; uint32_t sent_ms; uint8_t used; } g_radio_gps_flows[RADIO_GPS_FLOWS];
volatile uint32_t g_radio_gps_thinned __attribute__((used)) = 0U;

static __attribute__((unused)) uint8_t radio_gps_thin(const uint8_t *data, uint16_t len, uint32_t now_ms) {
  uint64_t data_type = 0ULL;
  uint32_t flow_id = RADIO_UART_SCHED_FALLBACK_FLOW;
  if (!data || len < RADIO_UART_FRAME_HEADER_SIZE ||
      data[0] != RADIO_UART_FRAME_SYNC_0 || data[1] != RADIO_UART_FRAME_SYNC_1) {
    return 0U;
  }
  const uint16_t payload_len = (uint16_t)data[2] | ((uint16_t)data[3] << 8U);
  if (payload_len == 0U || (uint16_t)(payload_len + RADIO_UART_FRAME_HEADER_SIZE) > len ||
      (flow_id = radio_uart_flow_id_from_payload(&data[RADIO_UART_FRAME_HEADER_SIZE], payload_len,
                                                 &data_type)) == RADIO_UART_SCHED_FALLBACK_FLOW ||
      (data_type != (uint64_t)SEDS_DT_GPS_DATA && data_type != (uint64_t)SEDS_DT_GPS_NAV)) {
    return 0U;
  }
  uint32_t slot = RADIO_GPS_FLOWS, oldest = 0U;
  for (uint32_t i = 0U; i < RADIO_GPS_FLOWS; ++i) {
    if (g_radio_gps_flows[i].used && g_radio_gps_flows[i].flow_id == flow_id) { slot = i; break; }
    if (!g_radio_gps_flows[i].used) { if (slot == RADIO_GPS_FLOWS) slot = i; continue; }
    if ((uint32_t)(now_ms - g_radio_gps_flows[i].sent_ms) >
        (uint32_t)(now_ms - g_radio_gps_flows[oldest].sent_ms)) oldest = i;
  }
  if (slot == RADIO_GPS_FLOWS) slot = oldest;
  if (g_radio_gps_flows[slot].used && g_radio_gps_flows[slot].flow_id == flow_id &&
      (uint32_t)(now_ms - g_radio_gps_flows[slot].sent_ms) + RADIO_GPS_PERIOD_SLACK_MS <
          RF_RADIO_GPS_PERIOD_MS) {
    g_radio_gps_thinned++;
    return 1U;
  }
  g_radio_gps_flows[slot].flow_id = flow_id;
  g_radio_gps_flows[slot].sent_ms = now_ms;
  g_radio_gps_flows[slot].used = 1U;
  return 0U;
}

static HAL_StatusTypeDef radio_uart_enqueue_frame(const uint8_t *data, uint16_t len,
                                                  int16_t priority_override) {
  uint32_t flow_id;
  uint8_t incoming_priority = 0U;
  uint8_t incoming_is_heartbeat = 0U;
  uint8_t incoming_control_class = RADIO_UART_CLASS_APPLICATION;

  if (!data || len == 0U || len > RADIO_UART_FRAME_BUF_SIZE) return HAL_ERROR;
  flow_id = radio_uart_flow_id_from_frame(data, len, &incoming_priority,
                                           &incoming_is_heartbeat,
                                           &incoming_control_class);
  if (priority_override >= 0) {
    incoming_priority = (uint8_t)priority_override;
    incoming_control_class =
        (incoming_priority == RADIO_UART_PRIORITY_DISCOVERY)
            ? RADIO_UART_CLASS_DISCOVERY
            : ((incoming_priority == RADIO_UART_PRIORITY_NETWORK_CONTROL)
                   ? RADIO_UART_CLASS_NETWORK_CONTROL
                   : RADIO_UART_CLASS_APPLICATION);
    /* Side-transport frames (first byte with both 0x60 bits set) carry no
     * canonical packet envelope.
     * Keep distinct compact/chunk frames distinct if the legacy flow parser
     * cannot identify them; coalescing all fallback frames corrupts discovery. */
    if (flow_id == RADIO_UART_SCHED_FALLBACK_FLOW) {
      flow_id = radio_hash_finish(radio_hash_update(2166136261UL, data, len));
    }
  }
  if (radio_uart_lock_tx_queue() != HAL_OK) return HAL_ERROR;

  if (priority_override < 0 && radio_gps_thin(data, len, radio_now_ms())) {
    radio_uart_unlock_tx_queue();
    return HAL_OK;
  }

  radio_uart_drop_stale_locked(radio_now_ms());

  /* Latest-value traffic, heartbeats, and repeated discovery snapshots are
   * replaceable while still pending.  Coalesce them before considering any
   * capacity eviction so a burst cannot consume one slot per stale value. */
  for (uint32_t i = 0U; i < g_tx_count; i++) {
    if ((incoming_control_class != RADIO_UART_CLASS_APPLICATION ||
         incoming_is_heartbeat) &&
        g_tx_queue[i].flow_id == flow_id) {
      radio_uart_remove_queue_index(i);
      g_tx_drop_same_flow++;
      break;
    }
  }

  while (radio_uart_owned_frame_count() >= RADIO_UART_TX_QUEUE_SLOTS ||
         g_tx_queue_bytes_used + len > RADIO_UART_TX_QUEUE_BYTE_CAPACITY) {
    uint32_t drop = 0U;
    uint8_t lowest_priority = g_tx_queue[0].priority;
    for (uint32_t i = 1U; i < g_tx_count; ++i) {
      if (g_tx_queue[i].priority < lowest_priority) {
        lowest_priority = g_tx_queue[i].priority;
        drop = i;
      }
    }
    /* Never claim that discovery or network-control traffic was delivered by
     * deleting an equally important pending frame. Backpressure leaves the
     * packet in SEDSNet's bounded queue so the next service pass retries it
     * after the UART drains. Higher-priority discovery may still replace a
     * lower-priority network-variable/timesync frame. */
    if (incoming_priority >= RADIO_UART_PRIORITY_NETWORK_CONTROL &&
        lowest_priority >= RADIO_UART_PRIORITY_NETWORK_CONTROL) {
      radio_uart_unlock_tx_queue();
      return HAL_BUSY;
    }
    if (incoming_priority < lowest_priority) {
      g_tx_drops++;
      radio_uart_classify_packet_drop(incoming_priority,
                                      incoming_is_heartbeat,
                                      incoming_control_class);
      radio_uart_unlock_tx_queue();
      return HAL_OK;
    }

    g_tx_drops++;
    g_tx_drop_oldest++;
    radio_uart_classify_packet_drop(g_tx_queue[drop].priority,
                                    g_tx_queue[drop].is_heartbeat,
                                    g_tx_queue[drop].control_class);
    radio_uart_remove_queue_index(drop);
  }

  radio_tx_queue_item_t *queued = &g_tx_queue[g_tx_count];
  queued->len = len;
  queued->uart_frames = 1U;
  queued->offset = (uint16_t)g_tx_queue_bytes_used;
  queued->flow_id = flow_id;
  queued->enqueued_ms = radio_now_ms();
  queued->priority = incoming_priority;
  queued->is_heartbeat = incoming_is_heartbeat;
  queued->control_class = incoming_control_class;
  memcpy(&g_tx_queue_bytes[g_tx_queue_bytes_used], data, len);
  g_tx_queue_bytes_used += len;
  g_tx_count++;
  radio_uart_note_queue_depth_locked();
  g_tx_enqueued++;
  radio_uart_unlock_tx_queue();
  return HAL_OK;
}

/* Accepted frames retain owned storage until DMA. Dependent side-transport
 * frames keep FIFO order; independent controls get reserved bounded space.
 * No successful callback admission is later coalesced or evicted.
 *
 * The frame is assembled from `head` and `body` directly in the free tail of
 * the owned queue storage and checked there, so the router's TX callback, at
 * the bottom of its deepest call chain, needs no 1 KiB stack frame copy. A
 * frame that cannot fit the tail would fail the byte limit below anyway. */
static HAL_StatusTypeDef radio_uart_enqueue_sedsnet_parts(
    const uint8_t *head, uint16_t head_len, const uint8_t *body,
    uint16_t body_len, uint8_t priority) {
  const uint16_t len = (uint16_t)(head_len + body_len);
  if (!head || len == 0U || len > RADIO_UART_FRAME_BUF_SIZE ||
      (body_len != 0U && !body)) return HAL_ERROR;
  if (radio_uart_lock_tx_queue() != HAL_OK) return HAL_ERROR;
  if (g_tx_queue_bytes_used + len > RADIO_UART_TX_QUEUE_BYTE_CAPACITY) {
    radio_uart_unlock_tx_queue();
    g_tx_busy++;
    return HAL_BUSY;
  }
  uint8_t *const data = &g_tx_queue_bytes[g_tx_queue_bytes_used];
  memcpy(data, head, head_len);
  if (body_len != 0U) memcpy(data + head_len, body, body_len);
  /* SEDSnet telemetry enters here (radio_uart_send_bytes_priority), not
   * through radio_uart_enqueue_frame: thin GPS on air here too. The bytes
   * are not yet owned by the queue, so a thinned frame is simply dropped. */
  if (radio_gps_thin(data, len, radio_now_ms())) {
    radio_uart_unlock_tx_queue();
    return HAL_OK;
  }
#if !RFBOARD_LORA_SCHEDULER
  /* Refuse an exact independent retry while its original bytes remain owned
   * by this queue or DMA. SEDSnet retains refused work; HAL_OK here would
   * falsely accept a second owner. Never merge dependent SDT history. */
  if (priority >= 16U && len >= RADIO_UART_FRAME_HEADER_SIZE + 6U &&
      (data[RADIO_UART_FRAME_HEADER_SIZE] & 0x11U) == 0U &&
      radio_uart_independent_control(data, len, priority < 200U ? 200U : priority)) {
    const uint32_t crc = (uint32_t)data[len - 4U] |
        ((uint32_t)data[len - 3U] << 8U) |
        ((uint32_t)data[len - 2U] << 16U) |
        ((uint32_t)data[len - 1U] << 24U);
    if (launchcore_crc32(data + RADIO_UART_FRAME_HEADER_SIZE,
                        len - RADIO_UART_FRAME_HEADER_SIZE - 4U) == crc) {
      uint8_t pending = g_tx_dma_busy && g_tx_dma_item.len == len &&
          g_tx_dma_item.priority == priority &&
          memcmp(g_tx_dma_item.data, data, len) == 0;
      for (uint32_t i = 0U; !pending && i < g_tx_count; ++i) {
        pending = g_tx_queue[i].len == len && g_tx_queue[i].priority == priority &&
            memcmp(&g_tx_queue_bytes[g_tx_queue[i].offset], data, len) == 0;
      }
      if (pending) {
        radio_uart_unlock_tx_queue();
        ++g_tx_busy;
        return HAL_BUSY;
      }
    }
  }
#endif
  /* Routine canonical heartbeats may bypass dependent history at dequeue,
   * but must leave admission space for commands and final receipts. */
  const uint8_t control = priority >= RADIO_UART_PRIORITY_NETWORK_CONTROL &&
      radio_uart_independent_control(data, len, priority);
#if !RFBOARD_LORA_SCHEDULER
  if (!control) {
    uint32_t ordinary = 0U;
#if RADIO_TURN_PERIOD_MS > 0
    /* On air turns the write in flight (its own buffer, not queue storage)
     * does not count: the next bundle is encoded while it drains, so the
     * turn's burst reaches the modem without a refill pause over S6. Counted,
     * every bundle was followed by a refill gap (fullnet: 176 mid-burst gaps
     * of 30 ms or more, longer than the station's quiet time). */
    if (0) {
#else
    if (g_tx_dma_busy && !(g_tx_dma_item.priority >= RADIO_UART_PRIORITY_NETWORK_CONTROL &&
        radio_uart_independent_control(g_tx_dma_item.data, g_tx_dma_item.len,
                                       g_tx_dma_item.priority))) {
#endif
      ordinary = g_tx_dma_item.len;
    }
    for (uint32_t i = 0U; i < g_tx_count; ++i) {
      if (!(g_tx_queue[i].priority >= RADIO_UART_PRIORITY_NETWORK_CONTROL &&
          radio_uart_independent_control(&g_tx_queue_bytes[g_tx_queue[i].offset],
              g_tx_queue[i].len, g_tx_queue[i].priority))) ordinary += g_tx_queue[i].len;
    }
    /* A larger owned frame can progress alone without enlarging storage. */
    uint32_t lookahead = RADIO_UART_TX_NORMAL_LOOKAHEAD_BYTES;
    if (radio_uart_bundle_limit() > lookahead) lookahead = radio_uart_bundle_limit();
    if (len > lookahead) lookahead = len;
    if (ordinary + len > lookahead) {
      radio_uart_unlock_tx_queue();
      ++g_tx_busy;
      return HAL_BUSY;
    }
  }
#endif
  const uint32_t slot_limit = RADIO_UART_TX_QUEUE_SLOTS -
      (control ? 0U : RADIO_UART_TX_CONTROL_RESERVE_SLOTS);
  const uint32_t byte_limit = RADIO_UART_TX_QUEUE_BYTE_CAPACITY -
      (control ? 0U : RADIO_UART_TX_CONTROL_RESERVE_BYTES);
  if (radio_uart_owned_frame_count() >= slot_limit || g_tx_queue_bytes_used + len > byte_limit) {
    radio_uart_unlock_tx_queue();
    g_tx_busy++;
    return HAL_BUSY;
  }

  radio_tx_queue_item_t *queued = &g_tx_queue[g_tx_count];
  queued->len = len;
  queued->uart_frames = 1U;
  queued->offset = (uint16_t)g_tx_queue_bytes_used;
  queued->flow_id = RADIO_UART_SCHED_FALLBACK_FLOW;
  queued->enqueued_ms = radio_now_ms();
  queued->priority = priority;
  queued->is_heartbeat = 0U;
  queued->control_class = priority >= RADIO_UART_PRIORITY_NETWORK_CONTROL
                              ? RADIO_UART_CLASS_NETWORK_CONTROL
                              : RADIO_UART_CLASS_APPLICATION;
  g_tx_queue_bytes_used += len;
  g_tx_count++;
  radio_uart_note_queue_depth_locked();
  g_tx_enqueued++;
  radio_uart_unlock_tx_queue();
  return HAL_OK;
}

/* Only canonical packets are independent of the side-transport dictionary.
 * Input is an owned frame generated by our SEDSNet callback, not RX data.
 * Discovery keeps FIFO order; ACKs/commands/managed values may bypass it. */
static uint8_t radio_uart_independent_control(const uint8_t *data, uint16_t len,
                                             uint8_t priority) {
  if (!data || priority < 200U || len < RADIO_UART_FRAME_HEADER_SIZE + 3U ||
      data[0] != RADIO_UART_FRAME_SYNC_0 || data[1] != RADIO_UART_FRAME_SYNC_1 ||
      ((uint32_t)data[2] | ((uint32_t)data[3] << 8U)) !=
          len - RADIO_UART_FRAME_HEADER_SIZE) return 0U;
  const uint8_t *payload = data + RADIO_UART_FRAME_HEADER_SIZE;
  /* SEDSnet 7 side-transport kinds have both 0x60 bits set in byte 0. */
  if ((payload[0] & 0x60U) == 0x60U) return 0U;
  size_t offset = RADIO_UART_FRAME_HEADER_SIZE + 1U;
  uint64_t type = 0U;
  if (!radio_read_uleb128(data, len, &offset, &type)) return 0U;
  return !((type >= 7U && type <= 12U) || (type >= 15U && type <= 17U));
}

#if !RFBOARD_LORA_SCHEDULER
static uint8_t radio_uart_ack_contracts (const uint8_t *data, uint16_t len,
                                        uint8_t priority, uint64_t ids[4]);
#endif

/* Ordinary frames the SDK may keep encoded ahead of the UART, and the most
 * adjacent same-flow bytes one DMA write may carry. On the air turn cadence
 * RF's burst must reach the modem as one contiguous UART run: refilled frame
 * by frame from a 196 B lookahead, pauses over S6 (10 ms) split it into
 * several air packets, and the station's gap write met the late ones (RF
 * GPS and board health were lost that way). With about 512 B owned ahead the
 * next frame is already encoded when a write ends. */
#ifndef RADIO_TURN_BUNDLE_BYTES
#define RADIO_TURN_BUNDLE_BYTES (512U + RADIO_UART_FRAME_HEADER_SIZE)
#endif
static uint32_t __attribute__((unused)) radio_uart_bundle_limit(void)
{
#if RADIO_TURN_PERIOD_MS > 0 && !RFBOARD_LORA_SCHEDULER
  return RADIO_TURN_BUNDLE_BYTES;
#else
  return 192U + RADIO_UART_FRAME_HEADER_SIZE;
#endif
}
#if defined(SEDS_ENABLE_COMPACT_BUNDLE) && SEDS_ENABLE_COMPACT_BUNDLE && !RFBOARD_LORA_SCHEDULER
#define RADIO_COMPACT_BUNDLE 1
/* Set once the telemetry router put the radio side on SEDSnet compact bundles. */
static volatile uint8_t g_radio_compact_bundle;
volatile uint32_t g_radio_compact_bundles;
void radio_uart_set_compact_bundle(uint8_t active) { g_radio_compact_bundle = active ? 1U : 0U; }
/* Largest SDK source a single bundle takes. The modem streams a packet as it
 * arrives and a collision truncates it: frames before the cut survive, but a
 * bundle has one CRC and is lost whole. Bundles about the size of the largest
 * old frames keep that loss where it was (one 390 B bundle lost about 40% more
 * packets in the shipped-profile fullnet). */
#ifndef RADIO_COMPACT_BUNDLE_SOURCE_MAX
#define RADIO_COMPACT_BUNDLE_SOURCE_MAX 160U
#endif
/* An ordinary batch (adjacent queued UART frames, already selected in queue
 * order) leaves as one UART run of compact bundles, each up to
 * RADIO_COMPACT_BUNDLE_SOURCE_MAX of SDK frames: one 4 B UART header and one
 * CRC32 per bundle instead of per frame, and per-record header fields relative
 * to the previous record. If any frame cannot join (side-wrapped, sealed,
 * damaged) the batch leaves exactly as it was. */
static void radio_uart_pack_compact_bundle(radio_tx_item_t *out)
{
  uint16_t offsets[RADIO_UART_TX_QUEUE_SLOTS];
  uint16_t lengths[RADIO_UART_TX_QUEUE_SLOTS];
  size_t n = 0U;
  uint32_t at = 0U;
  if (!g_radio_compact_bundle || out->uart_frames < 2U) return;
  while (at < out->len) {
    if (n == RADIO_UART_TX_QUEUE_SLOTS || at + RADIO_UART_FRAME_HEADER_SIZE > out->len ||
        out->data[at] != RADIO_UART_FRAME_SYNC_0 || out->data[at + 1U] != RADIO_UART_FRAME_SYNC_1) return;
    const uint32_t len = (uint32_t)out->data[at + 2U] | ((uint32_t)out->data[at + 3U] << 8U);
    if (len == 0U || at + RADIO_UART_FRAME_HEADER_SIZE + len > out->len) return;
    offsets[n] = (uint16_t)(at + RADIO_UART_FRAME_HEADER_SIZE);
    lengths[n] = (uint16_t)len;
    if (seds_compact_bundle_frame_ok(&out->data[offsets[n]], len) != 1) return;
    n++;
    at += RADIO_UART_FRAME_HEADER_SIZE + len;
  }
  /* Chunks of consecutive frames; each output lands at or before its own
   * source (a bundle is only kept when smaller), so later sources stay intact. */
  uint32_t w = 0U;
  size_t i = 0U;
  uint8_t bundles = 0U;
  while (i < n) {
    size_t j = i + 1U;
    uint32_t source = lengths[i];
    while (j < n && source + lengths[j] <= RADIO_COMPACT_BUNDLE_SOURCE_MAX) source += lengths[j++];
    const uint32_t from = (uint32_t)offsets[i] - RADIO_UART_FRAME_HEADER_SIZE;
    const uint32_t span = (uint32_t)offsets[j - 1U] + lengths[j - 1U] - from;
    int32_t packed = 0;
    if (j - i >= 2U) {
      /* The SDK writes only a bundle that fits this cap (strictly smaller than
       * the frames it replaces), and reads every source frame before writing. */
      packed = seds_compact_bundle_pack(out->data, &offsets[i], &lengths[i], j - i,
          &out->data[w + RADIO_UART_FRAME_HEADER_SIZE], span - RADIO_UART_FRAME_HEADER_SIZE - 1U);
    }
    if (packed > 0) {
      out->data[w] = RADIO_UART_FRAME_SYNC_0;
      out->data[w + 1U] = RADIO_UART_FRAME_SYNC_1;
      out->data[w + 2U] = (uint8_t)((uint32_t)packed & 0xFFU);
      out->data[w + 3U] = (uint8_t)((uint32_t)packed >> 8U);
      w += (uint32_t)packed + RADIO_UART_FRAME_HEADER_SIZE;
      bundles++;
    } else {
      memmove(&out->data[w], &out->data[from], span);
      w += span;
    }
    i = j;
  }
  out->len = (uint16_t)w;
  g_radio_compact_bundles += bundles;
}
#else
#define RADIO_COMPACT_BUNDLE 0
static const uint8_t g_radio_compact_bundle __attribute__((unused)) = 0U;
void radio_uart_set_compact_bundle(uint8_t active) { (void)active; }
#endif
#if defined(TELEMETRY_ENABLED) && defined(SEDS_ENABLE_FEC) && SEDS_ENABLE_FEC && \
    !RFBOARD_LORA_SCHEDULER
/* Packet FEC on the radio side (radio_fec.h; docs/rfd900-air-budget.md,
 * "Packet FEC in the turn"). The router protects frames it writes itself, but
 * not the compact bundles packed here, so the writer protects each ordinary
 * DMA item's frames and appends the repairs that fit to the same item: they
 * leave in the same UART run (one modem packet) and the item's existing air
 * accounting (radio_uart_mark_tx_quiet, the packet service credit) charges
 * them. Repairs that do not fit are dropped, never queued: they never delay
 * a later frame or an ACK, and never take another turn's head. */
#define RADIO_FEC 1
static radio_uart_fec_fn g_radio_fec;
/* The item being written: repairs may grow it to this many bytes (0: this
 * item carries none) within this air budget. */
static uint32_t g_tx_fec_limit;
static uint32_t g_tx_fec_budget_ms;
/* Repair bytes and frames appended to the DMA item (removed on a requeue). */
static uint16_t g_tx_dma_repair_bytes;
static uint8_t g_tx_dma_repair_frames;
static uint32_t g_tx_fec_flushed_turn = UINT32_MAX;
volatile uint32_t g_radio_fec_repairs_written, g_radio_fec_repair_bytes_written;
volatile uint32_t g_radio_fec_repairs_skipped, g_radio_fec_repair_bytes_skipped;
void radio_uart_set_fec(radio_uart_fec_fn fec) { g_radio_fec = fec; }
static uint32_t radio_uart_air_ms(uint16_t len);
static SedsResult radio_uart_fec_emit(const uint8_t *bytes, size_t len, void *user)
{
  radio_tx_item_t *it = (radio_tx_item_t *)user;
  const uint32_t total = (uint32_t)it->len + RADIO_UART_FRAME_HEADER_SIZE + len;
  if (!radio_fec_repair_fits(it->len, (uint32_t)len, g_tx_fec_limit) ||
      total > sizeof(it->data) || radio_uart_air_ms((uint16_t)total) > g_tx_fec_budget_ms) {
    /* Stop here: later pieces of a split repair are useless without this one. */
    ++g_radio_fec_repairs_skipped;
    g_radio_fec_repair_bytes_skipped += (uint32_t)len;
    g_tx_fec_limit = 0U;
    return SEDS_ERR;
  }
  uint8_t *at = &it->data[it->len];
  at[0] = RADIO_UART_FRAME_SYNC_0;
  at[1] = RADIO_UART_FRAME_SYNC_1;
  at[2] = (uint8_t)(len & 0xFFU);
  at[3] = (uint8_t)(len >> 8U);
  memcpy(&at[RADIO_UART_FRAME_HEADER_SIZE], bytes, len);
  it->len = (uint16_t)total;
  it->uart_frames++;
  g_tx_dma_repair_bytes = (uint16_t)(g_tx_dma_repair_bytes + RADIO_UART_FRAME_HEADER_SIZE + len);
  g_tx_dma_repair_frames++;
  ++g_radio_fec_repairs_written;
  g_radio_fec_repair_bytes_written += (uint32_t)len;
  return SEDS_OK;
}
/* Protect every UART data frame of a dequeued item (its bytes before any
 * repair); repairs of a full or overdue block are appended while they fit.
 * Frames of an item that may carry no repairs are not protected either, so
 * no block closes on a frame whose repair has nowhere to go. */
static void radio_uart_fec_protect_item(radio_tx_item_t *it)
{
  if (!g_radio_fec || g_tx_fec_limit == 0U) return;
  const uint32_t end = it->len;
  /* A dropped repair closes the item (g_tx_fec_limit 0): later frames go
   * unprotected rather than into blocks whose repairs could not leave. */
  for (uint32_t at = 0U; at + RADIO_UART_FRAME_HEADER_SIZE <= end && g_tx_fec_limit != 0U;) {
    const uint32_t n = (uint32_t)it->data[at + 2U] | ((uint32_t)it->data[at + 3U] << 8U);
    if (at + RADIO_UART_FRAME_HEADER_SIZE + n > end) break;
    if (it->data[at] == RADIO_UART_FRAME_SYNC_0 && it->data[at + 1U] == RADIO_UART_FRAME_SYNC_1)
      (void)g_radio_fec(&it->data[at + RADIO_UART_FRAME_HEADER_SIZE], n,
                        radio_uart_fec_emit, it);
    at += RADIO_UART_FRAME_HEADER_SIZE + n;
  }
}
/* A write that failed or timed out goes back to the queue without its
 * repairs: its frames are protected again when it is written. */
static void radio_uart_fec_strip(radio_tx_item_t *it)
{
  it->len = (uint16_t)(it->len - g_tx_dma_repair_bytes);
  it->uart_frames = (uint8_t)(it->uart_frames - g_tx_dma_repair_frames);
  g_tx_dma_repair_bytes = 0U;
  g_tx_dma_repair_frames = 0U;
}
/* End of RF's turn: with the queue empty and the grid locked, still inside
 * RF's burst share, once per turn: close a block past its flush deadline
 * (SEDS_FEC_PARAMS_RADIO_INIT: 400 ms) and write the repairs that fit what
 * is left of the burst as an item of their own. Returns 1 with `it` filled. */
static uint8_t radio_uart_fec_flush_item(radio_tx_item_t *it, uint32_t budget_ms)
{
#if RADIO_TURN_PERIOD_MS > 0
  const uint32_t now = radio_now_ms();
  const uint32_t turn = now / RADIO_TURN_PERIOD_MS;
  if (!g_radio_fec || g_tx_count != 0U || !(g_tx_turn_grid & RADIO_TURN_GRID_LOCKED) ||
      radio_uart_turn_grid_phase(now) >= RADIO_TURN_BURST_MS ||
      turn == g_tx_fec_flushed_turn) return 0U;
  g_tx_fec_flushed_turn = turn;
  it->len = 0U;
  it->uart_frames = 0U;
  it->flow_id = RADIO_UART_SCHED_FALLBACK_FLOW;
  it->enqueued_ms = now;
  it->priority = 0U;
  it->is_heartbeat = 0U;
  it->control_class = RADIO_UART_CLASS_APPLICATION;
  g_tx_fec_limit = radio_uart_turn_bytes_left(now);
  g_tx_fec_budget_ms = budget_ms;
  g_tx_dma_repair_bytes = 0U;
  g_tx_dma_repair_frames = 0U;
  (void)g_radio_fec(NULL, 0U, radio_uart_fec_emit, it);
  g_tx_fec_limit = 0U;
  return it->len != 0U;
#else
  (void)it;
  (void)budget_ms;
  return 0U;
#endif
}
#else
#define RADIO_FEC 0
#endif
static uint8_t radio_uart_dequeue_frame_with_budget(radio_tx_item_t *out, uint32_t budget_ms) {
  uint8_t have = 0U;
  if (!out) return 0U;
  if (radio_uart_lock_tx_queue() != HAL_OK) return 0U;

  if (g_tx_count > 0U) {
    uint32_t selected = 0U;
    /* Seven control turns, then a FIFO turn. Within independent controls,
     * honor SDK priority so older heartbeats cannot hold ACKs behind them.
     * Equal priorities retain FIFO order; SDT history and active DMA do not
     * move. Count completed independent priority turns, resetting after
     * ordinary service or the owed FIFO turn. Cumulative ordinary traffic
     * must not spend this seven-control fairness quota. */
#if RFBOARD_LORA_SCHEDULER
    if ((g_radio_tx_ok & 7U) != 7U) {
#else
    if (g_tx_independent_streak < 7U) {
#endif
      uint8_t found_control = 0U;
      for (uint32_t i = 0U; i < g_tx_count; ++i) {
#if !RFBOARD_LORA_SCHEDULER
        if (g_tx_ack_only_admission == 2U) {
          uint64_t ids[4];
          if (!radio_uart_ack_contracts(&g_tx_queue_bytes[g_tx_queue[i].offset],
              g_tx_queue[i].len, g_tx_queue[i].priority, ids)) continue;
        }
#endif
        if (radio_uart_independent_control(&g_tx_queue_bytes[g_tx_queue[i].offset],
                                          g_tx_queue[i].len, g_tx_queue[i].priority) &&
            (!found_control || g_tx_queue[i].priority > g_tx_queue[selected].priority)) {
          selected = i;
          found_control = 1U;
        }
      }
    }
#if !RFBOARD_LORA_SCHEDULER
    if (g_tx_ack_only_admission) {
      uint64_t ids[4];
      if (g_tx_independent_streak >= 7U ||
          g_tx_queue[selected].len > 192U + RADIO_UART_FRAME_HEADER_SIZE ||
          !radio_uart_ack_contracts(&g_tx_queue_bytes[g_tx_queue[selected].offset],
              g_tx_queue[selected].len, g_tx_queue[selected].priority, ids)) {
        radio_uart_unlock_tx_queue();
        return 0U;
      }
    }
#endif
    if (radio_uart_air_ms(g_tx_queue[selected].len) <= budget_ms) {
      out->len = g_tx_queue[selected].len;
      out->uart_frames = g_tx_queue[selected].uart_frames ? g_tx_queue[selected].uart_frames : 1U;
      out->flow_id = g_tx_queue[selected].flow_id;
      out->enqueued_ms = g_tx_queue[selected].enqueued_ms;
      out->priority = g_tx_queue[selected].priority;
      out->is_heartbeat = g_tx_queue[selected].is_heartbeat;
      out->control_class = g_tx_queue[selected].control_class;
      memcpy(out->data, &g_tx_queue_bytes[g_tx_queue[selected].offset], out->len);
      radio_uart_remove_queue_index(selected);
      g_tx_dma_ack_offset_ms = 0U;
      g_tx_dma_ack_frames = 0U;
#if !RFBOARD_LORA_SCHEDULER
      /* Batch only already-owned adjacent bytes. Receipts may share a
       * physical burst, while each original UART frame still spends its
       * existing fairness turn. No waiting window, extra slots, or bytes. */
      uint32_t batch_limit = radio_uart_bundle_limit();
#if RADIO_TURN_PERIOD_MS > 0
      /* A bundle never runs past RF's turn share; the selected frame itself
       * always goes (it is within the turn's burst, or opens a turn). */
      const uint32_t turn_left = radio_uart_turn_bytes_left(radio_now_ms());
      if (turn_left < batch_limit) batch_limit = turn_left;
#endif
      uint64_t ack_ids[4];
      const uint8_t ack_batch = out->priority >= RADIO_UART_PRIORITY_NETWORK_CONTROL &&
          radio_uart_ack_contracts(out->data, out->len, out->priority, ack_ids);
      const uint8_t ordinary_batch = selected == 0U && !out->is_heartbeat &&
          out->priority < RADIO_UART_PRIORITY_NETWORK_CONTROL &&
          !radio_uart_independent_control(out->data, out->len, out->priority);
      if (ordinary_batch || ack_batch) {
        while (selected < g_tx_count) {
          const radio_tx_queue_item_t *next = &g_tx_queue[selected];
          const uint8_t next_frames = next->uart_frames ? next->uart_frames : 1U;
          const uint32_t combined = (uint32_t)out->len + next->len;
          /* Bundled records are self-contained, so one bundle may carry
           * adjacent frames of several flows of the same priority. */
          if (next->priority != out->priority ||
              (next->flow_id != out->flow_id && !(RADIO_COMPACT_BUNDLE && ordinary_batch &&
                                                  g_radio_compact_bundle)) ||
              next->control_class != out->control_class ||
              next->is_heartbeat != out->is_heartbeat ||
              combined > batch_limit || combined > sizeof(out->data) ||
              radio_uart_air_ms((uint16_t)combined) > budget_ms) break;
          if (ack_batch) {
            const uint32_t frames = (uint32_t)out->uart_frames + next_frames;
            if (frames > 4U || frames > 7U - g_tx_independent_streak ||
                radio_uart_ack_contracts(&g_tx_queue_bytes[next->offset],
                    next->len, next->priority, ack_ids) != next_frames) break;
          } else if (radio_uart_independent_control(&g_tx_queue_bytes[next->offset],
                                                   next->len, next->priority)) break;
          if (ack_batch && g_tx_ack_only_admission == 2U) {
            memcpy(&out->data[out->len], &g_tx_queue_bytes[next->offset], next->len);
            if (!radio_uart_ack_contracts(out->data, (uint16_t)combined,
                                          out->priority, ack_ids)) break;
          }
          memcpy(&out->data[out->len], &g_tx_queue_bytes[next->offset], next->len);
          if (ack_batch && (int32_t)(next->enqueued_ms - out->enqueued_ms) > 0)
            g_tx_dma_ack_offset_ms += next_frames * (next->enqueued_ms - out->enqueued_ms);
          out->len = (uint16_t)combined;
          out->uart_frames = (uint8_t)(out->uart_frames + next_frames);
          radio_uart_remove_queue_index(selected);
        }
      }
      /* A requeued batch loses its offsets and reports as its oldest frame. */
      if (ack_batch) g_tx_dma_ack_frames = out->uart_frames;
#if RADIO_FEC
      /* Ordinary batches only (no ACK, command or other control item), and
       * none with a time sync frame in it: checked while the frames are
       * still plain, before packing. */
      g_tx_fec_limit = ordinary_batch && !ack_batch &&
          radio_fec_item_eligible(out->data, out->len) &&
          radio_ts_watch_find(out->data, out->len) < 0 ? batch_limit : 0U;
      g_tx_fec_budget_ms = budget_ms;
      g_tx_dma_repair_bytes = 0U;
      g_tx_dma_repair_frames = 0U;
#endif
#if RADIO_COMPACT_BUNDLE
      /* Receipt batches keep their per-frame DMA receipt accounting. */
      if (ordinary_batch && !ack_batch) radio_uart_pack_compact_bundle(out);
#endif
#endif
      g_tx_last_flow_id = out->flow_id;
      have = 1U;
    } else {
      g_tx_budget_misses++;
    }
  }
  radio_uart_unlock_tx_queue();
  return have;
}

/* Put an item removed for transmission back at the head of the owned FIFO.
 * Compact SEDSNet frames are stateful: losing one frame because the HAL was
 * transiently busy can make every following compact frame undecodable. */
static HAL_StatusTypeDef __attribute__((unused))
radio_uart_requeue_frame_front(const radio_tx_item_t *item) {
  if (!item || item->len == 0U || item->len > RADIO_UART_FRAME_BUF_SIZE) {
    return HAL_ERROR;
  }
  if (radio_uart_lock_tx_queue() != HAL_OK) return HAL_ERROR;
  if (radio_uart_owned_frame_count() + (item->uart_frames ? item->uart_frames : 1U) > RADIO_UART_TX_QUEUE_SLOTS ||
      g_tx_queue_bytes_used + item->len > RADIO_UART_TX_QUEUE_BYTE_CAPACITY) {
    radio_uart_unlock_tx_queue();
    return HAL_BUSY;
  }

  memmove(&g_tx_queue_bytes[item->len], g_tx_queue_bytes,
          g_tx_queue_bytes_used);
  for (uint32_t i = 0U; i < g_tx_count; i++) {
    g_tx_queue[i].offset = (uint16_t)(g_tx_queue[i].offset + item->len);
  }
  if (g_tx_count > 0U) {
    memmove(&g_tx_queue[1], &g_tx_queue[0],
            g_tx_count * sizeof(g_tx_queue[0]));
  }
  g_tx_queue[0].len = item->len;
  g_tx_queue[0].uart_frames = item->uart_frames ? item->uart_frames : 1U;
  g_tx_queue[0].offset = 0U;
  g_tx_queue[0].flow_id = item->flow_id;
  g_tx_queue[0].enqueued_ms = item->enqueued_ms;
  g_tx_queue[0].priority = item->priority;
  g_tx_queue[0].is_heartbeat = item->is_heartbeat;
  g_tx_queue[0].control_class = item->control_class;
  memcpy(g_tx_queue_bytes, item->data, item->len);
  g_tx_queue_bytes_used += item->len;
  g_tx_count++;
  radio_uart_note_queue_depth_locked();
  radio_uart_unlock_tx_queue();
  return HAL_OK;
}

static uint32_t radio_uart_tx_timeout_ms(uint16_t len)
{
  uint32_t baud = (g_huart != NULL) ? g_huart->Init.BaudRate : 0U;
  if (baud == 0U) {
    baud = RADIO_BAUD_RATE;
  }

  /*
   * 8N1 UART sends 10 bits per byte. Round up the wire time, then add margin
   * so telemetry frames do not time out before leaving the UART.
   */
  uint64_t wire_ms = (((uint64_t)len * 10ULL * 1000ULL) + (uint64_t)baud - 1ULL) /
                     (uint64_t)baud;
  uint64_t timeout_ms = wire_ms + (uint64_t)RADIO_UART_TX_TIMEOUT_MARGIN_MS;

  if (timeout_ms < (uint64_t)RADIO_UART_TX_TIMEOUT_FLOOR_MS) {
    timeout_ms = (uint64_t)RADIO_UART_TX_TIMEOUT_FLOOR_MS;
  }

  if (timeout_ms > 0xFFFFFFFFULL) {
    timeout_ms = 0xFFFFFFFFULL;
  }

  return (uint32_t)timeout_ms;
}

static uint32_t radio_now_ms(void)
{
  return (uint32_t)(((uint64_t)tx_time_get() * 1000ULL) /
                    (uint64_t)TX_TIMER_TICKS_PER_SECOND);
}

#if !RFBOARD_LORA_SCHEDULER
/* All modems share one half-duplex channel and each host paces only its own
 * UART, just under one modem's drain rate. Air this board hears from other
 * modems is charged to its own pacing, so busy hosts together stay under the
 * drain and the 4 KiB modem buffer (no RTS/CTS) cannot overflow. Heard air
 * takes at most RADIO_HEARD_AIR_MAX_PERCENT of the pacing, so a busy
 * neighbour never starves this board. Same rule as the GroundStation. */
#define RADIO_HEARD_AIR_MAX_PERCENT 60U
#define RADIO_HEARD_CREDIT_MAX_US 150000U
static uint32_t g_heard_credit_us = RADIO_HEARD_CREDIT_MAX_US;
static uint32_t g_heard_pending_us;
static uint32_t g_heard_at_ms;

static void radio_uart_note_heard_air(uint32_t bytes)
{
  const uint32_t now = radio_now_ms();
  uint64_t credit = (uint64_t)g_heard_credit_us +
      (uint64_t)(now - g_heard_at_ms) * (10U * RADIO_HEARD_AIR_MAX_PERCENT);
  g_heard_at_ms = now;
  if (credit > RADIO_HEARD_CREDIT_MAX_US) credit = RADIO_HEARD_CREDIT_MAX_US;
  /* Air time those bytes held at this board's pacing rate, with one frame
   * overhead per received burst. */
  uint64_t cost_us = (uint64_t)radio_uart_air_ms((uint16_t)(bytes > 0xFFFFU ? 0xFFFFU : bytes)) * 1000ULL;
  if (cost_us > credit) cost_us = credit;
  g_heard_credit_us = (uint32_t)(credit - cost_us);
  g_heard_pending_us += (uint32_t)cost_us;
  const uint32_t ms = g_heard_pending_us / 1000U;
  if (ms == 0U) return;
  g_heard_pending_us %= 1000U;
  __disable_irq();
  const uint32_t sampled = radio_now_ms();
  const uint32_t base = g_tx_air_budget_active &&
      (int32_t)(g_tx_quiet_until_ms - sampled) > 0 ?
      g_tx_quiet_until_ms : sampled;
  g_tx_quiet_until_ms = base + ms;
  g_tx_air_budget_active = 1U;
  __enable_irq();
}
#endif

static uint32_t radio_uart_air_ms(uint16_t len)
{
  uint32_t air_bps = (uint32_t)(((uint64_t)RADIO_AIR_BIT_RATE_BPS *
                               RADIO_AIR_SHARE_PERCENT) / 100U);
#if defined(RFD_PROFILE_AIR_BPS) && !RFBOARD_LORA_SCHEDULER
  /* Every broadcast packet holds the air for 1 + S5 (GLOBAL_RETRIES)
   * copies. While the modem still reads more copies than the profile assumes
   * (bench: S5=10 against the profile's 1), pace for what the air carries,
   * from this board's own modem check readback (BOARD_HEALTH word 13). */
  extern volatile uint32_t g_rfd_modem_status[3];
  const uint32_t status = g_rfd_modem_status[0];
  const uint32_t s5 = status >> 24;
  if ((status & 1U) && s5 != 0xFFU) {
    const uint32_t carried = (uint32_t)(((uint64_t)RFD_PROFILE_AIR_BPS * 94U) / 100U / (1U + s5));
    if (carried < air_bps) air_bps = carried;
  }
#endif
  if (air_bps == 0U) air_bps = 2400U;
  const uint64_t bytes = (uint64_t)len + (uint64_t)RADIO_AIR_FRAME_OVERHEAD_BYTES;
  return (uint32_t)(((bytes * 8ULL * 1000ULL) + (uint64_t)air_bps - 1ULL) /
                    (uint64_t)air_bps);
}

#if !RFBOARD_LORA_SCHEDULER
/* DMA owns homogeneous batches. Classify the first complete UART span;
 * a batched ACK buffer is longer than its first frame's length header. */
static void radio_uart_account_completed_item(const radio_tx_item_t *item)
{
  if (!item || item->len < RADIO_UART_FRAME_HEADER_SIZE) return;
  /* At quota exhaustion dequeue served the oldest FIFO owner, even when
   * that owner itself was control traffic. One completed FIFO turn pays
   * the obligation; do not keep later ACKs behind additional FIFO items. */
  if (g_tx_independent_streak >= 7U) {
    g_tx_independent_streak = 0U;
    return;
  }
  const uint32_t first_span = RADIO_UART_FRAME_HEADER_SIZE + item->data[2] +
                              ((uint32_t)item->data[3] << 8U);
  if (first_span <= item->len && radio_uart_independent_control(
          item->data, (uint16_t)first_span, item->priority)) {
    const uint32_t frames = item->uart_frames ? item->uart_frames : 1U;
    const uint32_t streak = (uint32_t)g_tx_independent_streak + frames;
    g_tx_independent_streak = (uint8_t)(streak > 7U ? 7U : streak);
  } else {
    g_tx_independent_streak = 0U;
  }
}
#endif

#if !RFBOARD_LORA_SCHEDULER
/* One receipt group, anchored to its first successful UART stop bit. */
typedef struct {
  uint32_t first_stop_ms;
  uint16_t bytes;
  uint8_t frames;
  uint8_t ready; /* 1: first DMA pending, 2: first DMA completed. */
} radio_receipt_tail_t;
static volatile radio_receipt_tail_t g_tx_receipt_tail;
_Static_assert(sizeof(radio_receipt_tail_t) == 8U, "bounded receipt-tail state");

enum {
  RADIO_PACKET_ACTIVE = 1U,
  RADIO_PACKET_CLOSING = 2U,
  RADIO_PACKET_FORCED_SEEN = 4U,
  RADIO_PACKET_ACK_LOAN = 8U
};
#endif

/* Budget starts at actual UART admission. Idle time cannot earn burst credit.
 * This is byte-capacity backpressure, independent of modem turn scheduling. */
static void radio_uart_mark_tx_quiet(uint16_t len)
{
  uint32_t quiet_ms = radio_uart_air_ms(len);
#if RFBOARD_LORA_SCHEDULER
  quiet_ms += RADIO_TX_COOLDOWN_MS;
#else
  const uint32_t now = radio_now_ms();
#if RADIO_TURN_PERIOD_MS > 0
  radio_uart_turn_note_start(now);
#endif
  if (!(g_tx_packet_active & RADIO_PACKET_ACTIVE) ||
      (int32_t)(now - g_tx_packet_until_ms) >= 0) {
    g_tx_packet_started_ms = now;
    g_tx_packet_active &= (uint8_t)~RADIO_PACKET_CLOSING;
  }
  g_tx_packet_active |= RADIO_PACKET_ACTIVE;
  const uint32_t wire_ms = (uint32_t)(((uint64_t)len * 10000ULL +
      RADIO_BAUD_RATE - 1U) / RADIO_BAUD_RATE);
  g_tx_packet_until_ms = now + wire_ms + RADIO_PACKET_GAP_MS;
#endif
#if !RFBOARD_LORA_SCHEDULER
  /* An early ACK borrows one turn; every byte still extends the original
   * reservation. Never replace an outstanding deadline with now+cost. */
  const uint32_t sampled = radio_now_ms();
  const uint32_t base = g_tx_air_budget_active &&
      (int32_t)(g_tx_quiet_until_ms - sampled) > 0 ?
      g_tx_quiet_until_ms : sampled;
  g_tx_quiet_until_ms = base + quiet_ms;
#else
  g_tx_quiet_until_ms = radio_now_ms() + quiet_ms;
#endif
  g_tx_air_budget_active = 1U;
}


#if !RFBOARD_LORA_SCHEDULER
/* Inspect only an owned SDK canonical plaintext ACK. Its last eight payload
 * bytes are the stable acknowledged logical ID, independent of ACK retries
 * and owner address. This never rebuilds template frames or allocates in the
 * ISR. */
static uint8_t radio_uart_ack_contract(const uint8_t *data, uint16_t len, uint8_t priority, uint64_t *id)
{
  if (!data || !id || len > RADIO_UART_FRAME_BUF_SIZE || priority < RADIO_UART_PRIORITY_NETWORK_CONTROL ||
      len < RADIO_UART_FRAME_HEADER_SIZE + 2U + 4U + 8U + 4U ||
      !radio_uart_independent_control(data, len, priority)) return 0U;
  const uint8_t *body = data + RADIO_UART_FRAME_HEADER_SIZE;
  const size_t size = len - RADIO_UART_FRAME_HEADER_SIZE;
  /* SEDSnet 7 canonical frame: flags (not compressed or sealed, not a
   * side-transport kind), type, source address; the 8-byte ACK payload ends
   * the frame before its CRC32 (an uncompressed payload has no size field). */
  if ((body[0] & 0x11U) != 0U || (body[0] & 0x60U) == 0x60U) return 0U;
  const size_t payload_end = size - 4U;
  const size_t payload_start = payload_end - 8U;
  size_t offset = 1U;
  uint64_t type, source;
  if (!radio_read_uleb128(body, payload_start, &offset, &type) || type != 1U) return 0U;
  if (!radio_read_uleb128(body, payload_start, &offset, &source) ||
      source == 0U || source > UINT32_MAX) return 0U;
  const uint32_t crc = (uint32_t)body[payload_end] |
      ((uint32_t)body[payload_end + 1U] << 8U) |
      ((uint32_t)body[payload_end + 2U] << 16U) |
      ((uint32_t)body[payload_end + 3U] << 24U);
  if (launchcore_crc32(body, payload_end) != crc) return 0U;
  uint64_t value = 0U;
  for (uint32_t i = 0U; i < 8U; ++i) value |= (uint64_t)body[payload_start + i] << (8U * i);
  *id = value;
  return 1U;
}

/* Complete canonical ACK spans only: no allocation or template rebuild.
 * A malformed/non-ACK suffix cannot borrow a receipt's close permit. */
static uint8_t radio_uart_ack_ids_are_new(const uint64_t ids[4], uint8_t count)
{
  for (uint8_t i = 0U; i < count; ++i) {
    for (uint8_t n = 0U; n < i; ++n) if (ids[n] == ids[i]) return 0U;
    for (uint8_t n = 0U; n < g_tx_closed_ack_count; ++n)
      if (g_tx_closed_ack_ids[n] == ids[i]) return 0U;
  }
  return count != 0U;
}

static uint8_t radio_uart_ack_contracts(const uint8_t *data, uint16_t len,
                                       uint8_t priority, uint64_t ids[4])
{
  uint32_t offset = 0U;
  uint8_t count = 0U;
  if (!data || !ids || len > RADIO_UART_FRAME_BUF_SIZE) return 0U;
  while (offset < len && count < 4U) {
    if ((uint32_t)len - offset < RADIO_UART_FRAME_HEADER_SIZE) return 0U;
    const uint32_t span = RADIO_UART_FRAME_HEADER_SIZE + data[offset + 2U] +
                          ((uint32_t)data[offset + 3U] << 8U);
    if (span > (uint32_t)len - offset ||
        !radio_uart_ack_contract(data + offset, (uint16_t)span, priority,
                                 &ids[count])) return 0U;
    offset += span;
    ++count;
  }
  if (offset != len) return 0U;
  if (g_tx_ack_only_admission == 2U &&
      ((uint32_t)g_tx_receipt_tail.bytes + len > 192U + RADIO_UART_FRAME_HEADER_SIZE ||
       (uint32_t)g_tx_receipt_tail.frames + count > 4U ||
       !radio_uart_ack_ids_are_new(ids, count))) return 0U;
  return count;
}

static void radio_uart_remember_ack_contracts(const uint64_t ids[4], uint8_t ack_count)
{
  if (ack_count) {
    /* Keep every contract served by this close, even if a fresh suffix would
     * evict an older hit. Fill remaining slots with the newest prior IDs. */
    uint64_t recent[4];
    uint8_t count = 0U;
    for (uint8_t n = ack_count; n > 0U; --n) {
      uint8_t i = 0U;
      while (i < count && recent[i] != ids[n - 1U]) ++i;
      if (i == count) recent[count++] = ids[n - 1U];
    }
    for (uint8_t n = 0U; n < g_tx_closed_ack_count && count < 4U; ++n) {
      const uint8_t slot = (uint8_t)((g_tx_closed_ack_cursor + 3U - n) % 4U);
      const uint64_t id = g_tx_closed_ack_ids[slot];
      uint8_t i = 0U;
      while (i < count && recent[i] != id) ++i;
      if (i == count) recent[count++] = id;
    }
    for (uint8_t i = 0U; i < count; ++i)
      g_tx_closed_ack_ids[i] = recent[count - 1U - i];
    g_tx_closed_ack_count = count;
    g_tx_closed_ack_cursor = (uint8_t)(count % 4U);
  }
}

/* The normal155ms permit remains unchanged. Only a new logical ACK can spend
 * a whole extra idle gap funded by completed noninteractive DMA airtime. */
static uint8_t radio_uart_close_packet_batch(const radio_tx_item_t *item)
{
  const uint32_t now = radio_now_ms();
  uint64_t ids[4];
  const uint8_t ack_count = radio_uart_ack_contracts(item->data, item->len,
                                                    item->priority, ids);
  if (!ack_count && !radio_uart_independent_control(item->data, item->len,
                                                   item->priority)) return 0U;
  uint8_t fresh_ack = 0U;
  for (uint8_t n = 0U; n < ack_count; ++n) {
    uint8_t slot = 0U;
    while (slot < g_tx_closed_ack_count && g_tx_closed_ack_ids[slot] != ids[n]) ++slot;
    if (slot == g_tx_closed_ack_count) fresh_ack = 1U;
  }
  /* Retried bytes still transmit, but remembered contracts earn no new close. */
  if (ack_count && !fresh_ack) return 0U;
  if ((g_tx_packet_active & RADIO_PACKET_FORCED_SEEN) &&
      (uint32_t)(now - g_tx_last_forced_boundary_ms) <
          RADIO_PACKET_BURST_MS + RADIO_PACKET_GAP_MS) {
    if (!fresh_ack || RADIO_PACKET_GAP_MS == 0U || RADIO_PACKET_GAP_MS > 55U ||
        g_tx_completed_service_credit_ms < RADIO_PACKET_GAP_MS) return 0U;
    /* One actual physical close consumes one already-funded idle gap. */
    g_tx_completed_service_credit_ms -= RADIO_PACKET_GAP_MS;
  }
  radio_uart_remember_ack_contracts(ids, ack_count);
  g_tx_last_forced_boundary_ms = now;
  g_tx_packet_active |= RADIO_PACKET_CLOSING | RADIO_PACKET_FORCED_SEEN;
  return 1U;
}

static void radio_uart_mark_tx_drained(void)
{
  const uint32_t now = radio_now_ms();
  /* Anchor the packet idle boundary to the actual last UART stop bit. */
  if (!(g_tx_packet_active & RADIO_PACKET_ACTIVE)) g_tx_packet_started_ms = now;
  g_tx_packet_active |= RADIO_PACKET_ACTIVE;
  g_tx_packet_until_ms = now + RADIO_PACKET_GAP_MS;
}
#endif

static uint32_t radio_uart_quiet_remaining_ms(void)
{
  const uint32_t now = radio_now_ms();
  uint32_t remaining = 0U;
#if RADIO_TURN_PERIOD_MS > 0 && !RFBOARD_LORA_SCHEDULER
  /* The turn replaces burst/gap and per-frame airtime pacing: a turn's frames
   * must leave back to back (closer than S6) to share one air packet, and
   * one burst of 30% of the period per period already bounds the rate. A
   * queued control frame (ACK, status) may still start in an idle-closed
   * burst; ordinary frames wait for the next turn. */
  uint8_t critical = 0U;
  for (uint32_t i = 0U; i < g_tx_count && !critical; ++i) {
    critical = radio_uart_independent_control(&g_tx_queue_bytes[g_tx_queue[i].offset],
                                              g_tx_queue[i].len, g_tx_queue[i].priority);
  }
  return radio_uart_turn_remaining_for(now, critical);
#endif
  if (g_tx_air_budget_active && (int32_t)(g_tx_quiet_until_ms - now) > 0) {
    remaining = g_tx_quiet_until_ms - now;
  }
#if !RFBOARD_LORA_SCHEDULER
  if ((g_tx_packet_active & RADIO_PACKET_ACTIVE) &&
      ((g_tx_packet_active & RADIO_PACKET_CLOSING) ||
       (uint32_t)(now - g_tx_packet_started_ms) >= RADIO_PACKET_BURST_MS)) {
    if ((int32_t)(g_tx_packet_until_ms - now) > 0) {
      const uint32_t packet_remaining = g_tx_packet_until_ms - now;
      if (remaining < packet_remaining) remaining = packet_remaining;
    } else {
      g_tx_packet_active &= (uint8_t)~(RADIO_PACKET_ACTIVE | RADIO_PACKET_CLOSING);
    }
  }
#endif
  return remaining;
}

uint8_t radio_uart_air_busy(void)
{
  if (radio_uart_quiet_remaining_ms() != 0U) return 1U;
  g_tx_air_budget_active = 0U;
#if !RFBOARD_LORA_SCHEDULER
  g_tx_packet_active &= (uint8_t)~RADIO_PACKET_ACK_LOAN;
  g_tx_receipt_tail.ready = 0U;
#endif
  return 0U;
}

uint8_t radio_uart_tx_ready(void)
{
  uint32_t now_ms = radio_now_ms();
  return (now_ms >= (uint64_t)RADIO_UART_TX_STARTUP_DELAY_MS) ? 1U : 0U;
}

uint8_t radio_uart_tx_busy(void)
{
  return (g_tx_dma_busy || radio_uart_air_busy()) ? 1U : 0U;
}

uint32_t radio_uart_tx_queue_count(void)
{
  uint32_t count;

  if (radio_uart_lock_tx_queue() != HAL_OK) {
    return g_tx_count;
  }

  /* Reading queue depth must not invalidate already accepted SDT history. */
  count = radio_uart_owned_frame_count();
  radio_uart_unlock_tx_queue();
  return count;
}

radio_uart_stats_t radio_uart_stats_snapshot(void)
{
  radio_uart_stats_t stats = {0};
  stats.rx_irq_events = g_rx_irq_events;
  stats.rx_isr_chunks = g_rx_isr_chunks;
  stats.rx_isr_bytes = g_rx_isr_bytes;
  stats.rx_isr_drops = g_rx_isr_drops;
  stats.rx_frames_ok = g_radio_rx_frames_ok;
  stats.rx_sync_loss = g_rx_sync_loss;
  stats.rx_bad_len = g_rx_bad_len;
  stats.rx_errors = g_rx_errors;
  stats.rx_restart_errors = g_rx_restart_errors;
  stats.tx_ok = g_radio_tx_ok;
  stats.tx_errors = g_tx_errors;
  stats.tx_busy = g_tx_busy;
  stats.tx_enqueued = g_tx_enqueued;
  stats.tx_queue_count = radio_uart_tx_queue_count();
  stats.tx_drops = g_tx_drops;
  stats.tx_drop_oldest = g_tx_drop_oldest;
  stats.tx_drop_same_flow = g_tx_drop_same_flow;
  stats.tx_drop_stale = g_tx_drop_stale;
  stats.tx_budget_misses = g_tx_budget_misses;
  stats.aux_busy_count = g_aux_busy_count;
  stats.tx_dma_started = g_tx_dma_started;
  stats.tx_dma_complete = g_tx_dma_complete;
  stats.tx_dma_recoveries = g_tx_dma_recoveries;
  stats.tx_startup_drops = g_tx_startup_drops;
  if (g_huart != NULL) {
    stats.usart_isr = g_huart->Instance->ISR;
    stats.usart_cr1 = g_huart->Instance->CR1;
    stats.usart_cr3 = g_huart->Instance->CR3;
    stats.dma_rx_remaining = (g_huart->hdmarx != NULL) ? __HAL_DMA_GET_COUNTER(g_huart->hdmarx) : 0U;
  } else {
    stats.usart_isr = 0U;
    stats.usart_cr1 = 0U;
    stats.usart_cr3 = 0U;
    stats.dma_rx_remaining = 0U;
  }
  stats.tx_quiet_remaining_ms = radio_uart_quiet_remaining_ms();
  stats.aux_high = radio_e22_aux_high();
  stats.e22_mode0_pins_configured = RADIO_E22_HAS_MODE_PINS ? 1U : 0U;
  stats.rx_pin_samples_high = g_rx_pin_samples_high;
  stats.rx_pin_samples_low = g_rx_pin_samples_low;
  stats.rx_pin_edges = g_rx_pin_edges;
  stats.tx_pin_high = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_SET) ? 1U : 0U;
  stats.rx_pin_high = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_SET) ? 1U : 0U;
  stats.last_rx_len = g_last_rx_len;
  stats.last_rx_preview_len = g_last_rx_preview_len;
  for (size_t i = 0U; i < sizeof(stats.last_rx_preview); i++) {
    stats.last_rx_preview[i] = g_last_rx_preview[i];
  }
  stats.last_frame_payload_len = g_last_frame_payload_len;
  stats.last_frame_kind = g_last_frame_kind;
  stats.last_frame_preview_len = g_last_frame_preview_len;
  for (size_t i = 0U; i < sizeof(stats.last_frame_preview); i++) {
    stats.last_frame_preview[i] = g_last_frame_preview[i];
  }
  return stats;
}

void radio_uart_init(UART_HandleTypeDef *huart) {
  g_huart = huart;
  radio_e22_force_mode0();
}

UINT radio_uart_init_tx_queue(TX_BYTE_POOL *byte_pool) {
  (void)byte_pool;
  if (g_radio_tx_queue_mutex_ready) {
    return TX_SUCCESS;
  }
  memset(g_tx_queue, 0, sizeof(g_tx_queue));

  if (tx_mutex_create(&g_radio_tx_queue_mutex, "radio_txq_mutex", TX_INHERIT) != TX_SUCCESS) {
    return TX_MUTEX_ERROR;
  }
  g_radio_tx_queue_mutex_ready = 1U;
  return TX_SUCCESS;
}

/* Arm RX-to-idle interrupt reception. */
HAL_StatusTypeDef radio_uart_start_rx(void) {
  if (!g_huart) return HAL_ERROR;

  HAL_StatusTypeDef status =
      HAL_UARTEx_ReceiveToIdle_DMA(g_huart, g_rx_buf, sizeof(g_rx_buf));
  if (status == HAL_OK) g_rx_dma_position = 0U;
  return status;

}

/* A failed ISR/startup rearm must not leave a running board deaf forever.
 * Retry in thread context, without aborting the independent TX DMA channel.
 * A quiet but correctly armed receiver is healthy and is never restarted. */
static void radio_uart_recover_rx_if_needed(void)
{
  if (!g_huart) return;
  if (g_tx_dma_busy && !g_tx_dma_preserves_rx) return;
  if (!g_rx_restart_pending && g_huart->RxState == HAL_UART_STATE_BUSY_RX &&
      (g_huart->Instance->CR3 & USART_CR3_DMAR) != 0U) return;
  const uint32_t now = radio_now_ms();
  if (g_rx_recovery_waiting && (int32_t)(now - g_rx_recovery_due_ms) < 0) return;
  g_rx_recovery_due_ms = now + 10U;
  g_rx_recovery_waiting = 1U;
  /* Clear before attempting recovery: a new error during rearm must retain
   * its own pending flag, even if this attempt reports HAL_OK. */
  g_rx_restart_pending = 0U;
  HAL_StatusTypeDef aborted = HAL_UART_AbortReceive(g_huart);
  /* HAL skips DMA abort when DMAR is already clear. A prior error can leave
   * that request bit off while the RX DMA handle/channel is still busy.
   * Explicitly release that RX handle; TX uses a different DMA channel. */
  if (g_huart->hdmarx &&
      HAL_DMA_GetState(g_huart->hdmarx) == HAL_DMA_STATE_BUSY) {
    const HAL_StatusTypeDef dma_status = HAL_DMA_Abort(g_huart->hdmarx);
    if (dma_status != HAL_OK) aborted = dma_status;
  }
  if (aborted != HAL_OK || radio_uart_start_rx() != HAL_OK) {
    g_rx_restart_pending = 1U;
    ++g_rx_restart_errors;
    return;
  }
  g_rx_recovery_waiting = 0U;
  ++g_radio_rx_recoveries;
}

/* Profile control never reaches SEDSnet or refreshes routing liveness. Replies
 * are bounded, queue-owned command frames, not settings or actuator commands. */
volatile uint32_t g_radio_profile_queries;
volatile uint32_t g_radio_profile_replies;
volatile uint32_t g_radio_profile_refusals;
static uint32_t g_radio_profile_last_reply_ms;
static uint8_t g_radio_profile_replied;

uint8_t radio_uart_handle_profile_request(const uint8_t *data, size_t len,
                                          uint8_t command)
{
  if (!command || !data || len < 1U || data[0] != RECOVERY_PROFILE_MARKER)
    return 0U;
  if (!g_huart) return 1U;
  uint8_t flags = RFBOARD_LORA_SCHEDULER ? RECOVERY_PROFILE_LORA_SCHEDULER : 0U;
  if (g_huart->Init.HwFlowCtl != UART_HWCONTROL_NONE)
    flags |= RECOVERY_PROFILE_FLOW_CONTROL;
  if (g_huart->Init.WordLength != UART_WORDLENGTH_8B ||
      g_huart->Init.StopBits != UART_STOPBITS_1 ||
      g_huart->Init.Parity != UART_PARITY_NONE)
    flags |= RECOVERY_PROFILE_UART_FORMAT_MISMATCH;
  if (RADIO_TURN_PERIOD_MS > 0U && !RFBOARD_LORA_SCHEDULER)
    flags |= RECOVERY_PROFILE_TURN_CADENCE;
  const recovery_profile_config_t config = {
    .serial_baud = g_huart->Init.BaudRate,
    .usable_air_bps = RADIO_AIR_BIT_RATE_BPS,
    .rf_share_percent = RADIO_AIR_SHARE_PERCENT,
    .frame_overhead_bytes = RADIO_AIR_FRAME_OVERHEAD_BYTES,
    .packet_burst_ms = RADIO_PACKET_BURST_MS,
    .packet_gap_ms = RADIO_PACKET_GAP_MS,
    .flags = flags,
  };
  uint8_t reply[RECOVERY_PROFILE_REPLY_SIZE];
  if (!recovery_profile_build_reply(data, len, command, &config, reply))
    return 1U;
  ++g_radio_profile_queries;
  const uint32_t now = HAL_GetTick();
  if (g_radio_profile_replied &&
      (uint32_t)(now - g_radio_profile_last_reply_ms) < 500U) {
    ++g_radio_profile_refusals;
    return 1U;
  }
  uint8_t framed[RADIO_UART_FRAME_HEADER_SIZE + RECOVERY_PROFILE_REPLY_SIZE];
  framed[0] = RADIO_UART_COMMAND_SYNC_0; framed[1] = RADIO_UART_COMMAND_SYNC_1;
  framed[2] = RECOVERY_PROFILE_REPLY_SIZE; framed[3] = 0U;
  memcpy(framed + RADIO_UART_FRAME_HEADER_SIZE, reply, sizeof(reply));
  /* Queue one complete physical frame through the ordinary async writer.
   * No RX abort, blocking transmit, earned-control loan or special air credit. */
  if (RFBOARD_RADIO_LISTEN_ONLY || !radio_uart_tx_ready() ||
      radio_uart_enqueue_frame(framed, (uint16_t)sizeof(framed), 253) != HAL_OK) {
    ++g_radio_profile_refusals;
    return 1U;
  }
  {
    g_radio_profile_last_reply_ms = now;
    g_radio_profile_replied = 1U;
    ++g_radio_profile_replies;
  }
  return 1U;
}


HAL_StatusTypeDef radio_uart_send_bytes(const uint8_t *bytes, size_t len) {
  if (!g_huart) return HAL_ERROR;
  if (!bytes || len == 0U || len > RADIO_UART_MAX_PAYLOAD_SIZE) return HAL_ERROR;
  if (RFBOARD_RADIO_LISTEN_ONLY) {
    return HAL_BUSY;
  }
  if (!radio_uart_tx_ready()) {
    g_tx_startup_drops++;
    return HAL_BUSY;
  }

  uint8_t framed[RADIO_UART_FRAME_BUF_SIZE];
  framed[0] = RADIO_UART_FRAME_SYNC_0;
  framed[1] = RADIO_UART_FRAME_SYNC_1;
  framed[2] = (uint8_t)(len & 0xFFU);
  framed[3] = (uint8_t)((len >> 8U) & 0xFFU);
  memcpy(&framed[RADIO_UART_FRAME_HEADER_SIZE], bytes, len);
  return radio_uart_enqueue_frame(
      framed, (uint16_t)(RADIO_UART_FRAME_HEADER_SIZE + len), -1);
}

HAL_StatusTypeDef radio_uart_send_bytes_priority(const uint8_t *bytes, size_t len,
                                                 uint8_t priority) {
  if (!g_huart) return HAL_ERROR;
  if (!bytes || len == 0U || len > RADIO_UART_MAX_PAYLOAD_SIZE) return HAL_ERROR;
  if (RFBOARD_RADIO_LISTEN_ONLY) return HAL_BUSY;
  if (!radio_uart_tx_ready()) {
    g_tx_startup_drops++;
    return HAL_BUSY;
  }
  if (!radio_e22_ready_for_uart()) {
    g_tx_busy++;
    return HAL_BUSY;
  }

  const uint8_t header[RADIO_UART_FRAME_HEADER_SIZE] = {
      RADIO_UART_FRAME_SYNC_0, RADIO_UART_FRAME_SYNC_1,
      (uint8_t)(len & 0xFFU), (uint8_t)((len >> 8U) & 0xFFU)};
  return radio_uart_enqueue_sedsnet_parts(header, sizeof(header), bytes,
                                          (uint16_t)len, priority);
}

HAL_StatusTypeDef radio_uart_send_plaintext(const uint8_t *bytes, size_t len) {
  if (!g_huart) return HAL_ERROR;
  if (!bytes || len == 0U || len > RADIO_UART_FRAME_BUF_SIZE) return HAL_ERROR;
  if (RFBOARD_RADIO_LISTEN_ONLY) {
    return HAL_BUSY;
  }
  if (!radio_uart_tx_ready()) {
    g_tx_startup_drops++;
    return HAL_BUSY;
  }
  return radio_uart_enqueue_frame(bytes, (uint16_t)len, -1);
}

#if RADIO_TURN_PERIOD_MS > 0 && !RFBOARD_LORA_SCHEDULER
void radio_uart_set_turn_grid(uint8_t locked, uint32_t net_phase_ms)
{
  radio_uart_turn_grid_note(radio_now_ms(), locked, net_phase_ms);
}

/* Queues one small UART command frame through the ordinary writer, only
 * while the queue keeps its control reserve: it never evicts queued work. */
HAL_StatusTypeDef radio_uart_queue_command_frame(const uint8_t *bytes, uint8_t len)
{
  uint8_t framed[RADIO_UART_FRAME_HEADER_SIZE + 8U];
  if (!g_huart || !bytes || len == 0U || len > 8U) return HAL_ERROR;
  if (RFBOARD_RADIO_LISTEN_ONLY || g_radio_modem_hold || !radio_uart_tx_ready()) return HAL_BUSY;
  if (radio_uart_lock_tx_queue() != HAL_OK) return HAL_ERROR;
  const uint8_t room = radio_uart_owned_frame_count() + RADIO_UART_TX_CONTROL_RESERVE_SLOTS <
      RADIO_UART_TX_QUEUE_SLOTS && g_tx_queue_bytes_used + sizeof(framed) +
      RADIO_UART_TX_CONTROL_RESERVE_BYTES <= RADIO_UART_TX_QUEUE_BYTE_CAPACITY;
  radio_uart_unlock_tx_queue();
  if (!room) return HAL_BUSY;
  framed[0] = RADIO_UART_COMMAND_SYNC_0; framed[1] = RADIO_UART_COMMAND_SYNC_1;
  framed[2] = len; framed[3] = 0U;
  memcpy(framed + RADIO_UART_FRAME_HEADER_SIZE, bytes, len);
  return radio_uart_enqueue_frame(framed, (uint16_t)(RADIO_UART_FRAME_HEADER_SIZE + len),
                                  RADIO_UART_PRIORITY_USER_MAX);
}
#endif

HAL_StatusTypeDef radio_uart_send_command_frame(const uint8_t *bytes, size_t len) {
  uint8_t framed[RADIO_UART_FRAME_BUF_SIZE];
  HAL_StatusTypeDef status;

  if (!g_huart) return HAL_ERROR;
  if (!bytes || len == 0U || len > RADIO_UART_MAX_PAYLOAD_SIZE) return HAL_ERROR;
  if (RFBOARD_RADIO_LISTEN_ONLY) {
    return HAL_BUSY;
  }
  if (!radio_uart_tx_ready()) {
    g_tx_startup_drops++;
    return HAL_BUSY;
  }
  if (g_radio_modem_hold || !radio_e22_ready_for_uart()) {
    return HAL_BUSY;
  }
  if (radio_uart_air_busy()) {
    g_tx_busy++;
    return HAL_BUSY;
  }

  framed[0] = RADIO_UART_COMMAND_SYNC_0;
  framed[1] = RADIO_UART_COMMAND_SYNC_1;
  framed[2] = (uint8_t)(len & 0xFFU);
  framed[3] = (uint8_t)((len >> 8U) & 0xFFU);
  memcpy(&framed[RADIO_UART_FRAME_HEADER_SIZE], bytes, len);

  if (g_tx_dma_busy) {
    return HAL_BUSY;
  }
  g_tx_dma_busy = 1U;
  (void)HAL_UART_AbortReceive(g_huart);
  status = HAL_UART_Transmit(
      g_huart,
      framed,
      (uint16_t)(RADIO_UART_FRAME_HEADER_SIZE + len),
      radio_uart_tx_timeout_ms((uint16_t)(RADIO_UART_FRAME_HEADER_SIZE + len)));
  g_tx_dma_busy = 0U;
  if (status == HAL_OK) {
    g_radio_tx_ok++;
    HAL_GPIO_TogglePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin);
    radio_uart_mark_tx_quiet((uint16_t)(RADIO_UART_FRAME_HEADER_SIZE + len));
  } else {
    g_tx_errors++;
  }
  if (radio_uart_start_rx() != HAL_OK) {
    g_rx_restart_errors++;
  }

  return status;
}

uint32_t radio_uart_process_tx(void)
{
  if (g_radio_modem_hold) return 0U; /* the modem check owns the UART */
  return radio_uart_process_tx_with_budget(0xFFFFFFFFUL);
}

uint32_t radio_uart_process_tx_with_budget(uint32_t budget_ms)
{
  radio_tx_item_t item;
  HAL_StatusTypeDef status;
  uint32_t sent = 0U;
#if !RFBOARD_LORA_SCHEDULER
  uint8_t borrowed_ack = 0U;
  uint8_t late_ack_tail = 0U;
  g_tx_ack_only_admission = 0U;
#endif

  if (!g_huart) {
    return 0U;
  }

  if (RFBOARD_RADIO_LISTEN_ONLY) {
    return 0U;
  }

  /* A lost UART/DMA completion must not disable the return path forever.
   * Recover in thread context, where it is safe to use the queue mutex, and
   * retry the complete owned frame from its sync header. */
  if (g_tx_dma_busy) {
    const uint32_t elapsed = radio_now_ms() - g_tx_dma_started_at_ms;
    const uint32_t deadline =
        radio_uart_tx_timeout_ms(g_tx_dma_item.len) + 50U;
    if (elapsed >= deadline) {
      (void)HAL_UART_AbortTransmit(g_huart);
#if !RFBOARD_LORA_SCHEDULER
      g_tx_pending_service_ms = 0U;
      g_tx_receipt_tail.ready = 0U;
#endif
      g_tx_dma_busy = 0U;
      g_tx_dma_preserves_rx = 0U;
      g_tx_dma_recoveries++;
#if RADIO_FEC
      radio_uart_fec_strip(&g_tx_dma_item);
#endif
      if (radio_uart_requeue_frame_front(&g_tx_dma_item) != HAL_OK) {
        g_tx_drops++;
        radio_uart_classify_packet_drop(g_tx_dma_item.priority,
                                        g_tx_dma_item.is_heartbeat,
                                        g_tx_dma_item.control_class);
      }
    }
  }

  if (!radio_uart_tx_ready() || g_tx_dma_busy || !radio_e22_ready_for_uart()) {
    g_tx_startup_delays++;
    return 0U;
  }

  /* Retain queued frames until bounded shared capacity has drained so a new
   * command can still overtake bulk before DMA offloads it into the modem.
   * RFD owns all MAC/turn arbitration; no receive window or AUX is added. */
  if (radio_uart_air_busy()) {
#if RFBOARD_LORA_SCHEDULER
    return 0U;
#else
#if RADIO_TURN_PERIOD_MS > 0
    /* Out of turn nothing borrows the air, ACKs included: they wait for the
     * next turn instead of colliding with the station's answer. */
    if (radio_uart_turn_remaining_ms(radio_now_ms()) != 0U) return 0U;
#endif
    const uint32_t now = radio_now_ms();
    const uint32_t remaining = g_tx_quiet_until_ms - now;
    /* One canonical ACK group may use an idle UART during an ordinary
     * packet's existing burst. Quiet boundaries and the seven-control FIFO
     * obligation remain authoritative; no MAC or receive window is added. */
    late_ack_tail = g_tx_receipt_tail.ready == 2U &&
        (g_tx_packet_active & (RADIO_PACKET_CLOSING | RADIO_PACKET_ACK_LOAN)) &&
        RADIO_PACKET_GAP_MS > 0U && RADIO_PACKET_GAP_MS <= 55U &&
        (uint32_t)(now - g_tx_receipt_tail.first_stop_ms) <
            (RADIO_PACKET_GAP_MS + 1U) / 2U;
    if (!(g_tx_packet_active & RADIO_PACKET_ACTIVE) ||
        ((!late_ack_tail) &&
         (g_tx_packet_active & (RADIO_PACKET_CLOSING | RADIO_PACKET_ACK_LOAN))) ||
        g_tx_independent_streak >= 7U ||
        ((!late_ack_tail) && (int32_t)remaining <= 0) ||
        ((int32_t)remaining > 0 &&
         remaining > RADIO_PACKET_BURST_MS + RADIO_PACKET_GAP_MS) ||
        ((!late_ack_tail) &&
         (uint32_t)(now - g_tx_packet_started_ms) >= RADIO_PACKET_BURST_MS)) return 0U;
    borrowed_ack = 1U;
    g_tx_ack_only_admission = late_ack_tail ? 2U : 1U;
#endif
  }
  while (sent < RADIO_UART_TX_FRAMES_PER_SERVICE && !g_tx_dma_busy &&
         (radio_uart_dequeue_frame_with_budget(&item, budget_ms)
#if RADIO_FEC
          || (!borrowed_ack && radio_uart_fec_flush_item(&item, budget_ms))
#endif
          )) {
#if !RFBOARD_LORA_SCHEDULER
    g_tx_ack_only_admission = 0U;
#endif
#if RADIO_FEC
    radio_uart_fec_protect_item(&item);
#endif
    g_tx_dma_item = item;
    g_tx_dma_busy = 1U;
    g_tx_dma_preserves_rx = 1U;
    g_tx_dma_started_at_ms = radio_now_ms();
#if !RFBOARD_LORA_SCHEDULER
    g_tx_pending_service_ms = 0U;
    /* Ordered discovery is noninteractive service too. Its actual completed
     * UART airtime funds the same capped idle allowance as telemetry; ACKs,
     * commands and other independent controls cannot mint this credit. */
    /* Queue coalescing admits homogeneous spans. Inspect the first logical
     * frame, as the completed-control quota does: an ACK batch's aggregate
     * length does not match its first UART header. */
    const uint32_t first_span = RADIO_UART_FRAME_HEADER_SIZE +
        g_tx_dma_item.data[2] + ((uint32_t)g_tx_dma_item.data[3] << 8U);
    if (g_tx_dma_item.len >= RADIO_UART_FRAME_HEADER_SIZE &&
        first_span <= g_tx_dma_item.len &&
        !radio_uart_independent_control(g_tx_dma_item.data, (uint16_t)first_span,
                                        g_tx_dma_item.priority)) {
      const uint32_t cost = radio_uart_air_ms(g_tx_dma_item.len);
      g_tx_pending_service_ms = (uint8_t)(cost > RADIO_PACKET_SERVICE_CREDIT_CAP_MS ? RADIO_PACKET_SERVICE_CREDIT_CAP_MS : cost);
    }
#endif
#if !RFBOARD_LORA_SCHEDULER
    if (!late_ack_tail) {
      uint64_t ids[4];
      const uint8_t count = radio_uart_ack_contracts(g_tx_dma_item.data,
          g_tx_dma_item.len, g_tx_dma_item.priority, ids);
      g_tx_receipt_tail.ready = 0U;
      if (count && g_tx_dma_item.len <= 192U + RADIO_UART_FRAME_HEADER_SIZE &&
          radio_uart_ack_ids_are_new(ids, count)) {
        g_tx_receipt_tail.bytes = g_tx_dma_item.len;
        g_tx_receipt_tail.frames = count;
        g_tx_receipt_tail.ready = 1U;
      }
    }
#endif
    radio_ts_watch_note_dma(g_tx_dma_item.data, g_tx_dma_item.len);
    status = HAL_UART_Transmit_DMA(g_huart, g_tx_dma_item.data, g_tx_dma_item.len);
    if (status != HAL_OK) {
#if !RFBOARD_LORA_SCHEDULER
      g_tx_pending_service_ms = 0U;
      g_tx_receipt_tail.ready = 0U;
#endif
      g_tx_dma_busy = 0U;
      g_tx_dma_preserves_rx = 0U;
      g_tx_errors++;
      if (status == HAL_BUSY) {
        g_tx_busy++;
      }
      (void)HAL_UART_AbortTransmit(g_huart);
#if !RFBOARD_LORA_SCHEDULER
      if (!borrowed_ack) g_tx_quiet_until_ms = radio_now_ms();
#else
      g_tx_quiet_until_ms = radio_now_ms();
#endif
#if RADIO_FEC
      radio_uart_fec_strip(&g_tx_dma_item);
#endif
      if (radio_uart_requeue_frame_front(&g_tx_dma_item) != HAL_OK) {
        g_tx_drops++;
        radio_uart_classify_packet_drop(g_tx_dma_item.priority,
                                        g_tx_dma_item.is_heartbeat,
                                        g_tx_dma_item.control_class);
      }
      break;
    }

    HAL_GPIO_TogglePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin);
#if !RFBOARD_LORA_SCHEDULER
    if (borrowed_ack) g_tx_packet_active |= RADIO_PACKET_ACK_LOAN;
#endif
    radio_uart_mark_tx_quiet(g_tx_dma_item.len);
#if !RFBOARD_LORA_SCHEDULER
    if (late_ack_tail) {
      uint64_t ids[4];
      const uint8_t count = radio_uart_ack_contracts(g_tx_dma_item.data,
          g_tx_dma_item.len, g_tx_dma_item.priority, ids);
      g_tx_receipt_tail.bytes += g_tx_dma_item.len;
      g_tx_receipt_tail.frames += count;
      radio_uart_remember_ack_contracts(ids, count);
      /* Same packet only: no new close, credit, or sliding first-stop window. */
    } else if (g_tx_dma_item.priority < RADIO_UART_PRIORITY_NETWORK_CONTROL ||
               !radio_uart_close_packet_batch(&g_tx_dma_item)) {
      g_tx_receipt_tail.ready = 0U;
    }
#endif
    g_tx_dma_started++;
    sent++;
#if !RFBOARD_LORA_SCHEDULER
    if (borrowed_ack) break;
#endif

  }
#if !RFBOARD_LORA_SCHEDULER
  g_tx_ack_only_admission = 0U;
#endif

  return sent;
}

HAL_StatusTypeDef radio_uart_subscribe_rx(radio_rx_cb_t cb, void *user) {
  if (!cb) return HAL_ERROR;

  for (unsigned i = 0; i < RADIO_UART_MAX_SUBSCRIBERS; i++) {
    if (g_subs[i].cb == cb && g_subs[i].user == user) {
      return HAL_ERROR; /* duplicate */
    }
  }

  for (unsigned i = 0; i < RADIO_UART_MAX_SUBSCRIBERS; i++) {
    if (g_subs[i].cb == NULL) {
      g_subs[i].cb = cb;
      g_subs[i].user = user;
      return HAL_OK;
    }
  }

  return HAL_ERROR; /* full */
}

HAL_StatusTypeDef radio_uart_unsubscribe_rx(radio_rx_cb_t cb, void *user) {
  if (!cb) return HAL_ERROR;
  for (unsigned i = 0; i < RADIO_UART_MAX_SUBSCRIBERS; i++) {
    if (g_subs[i].cb == cb && g_subs[i].user == user) {
      g_subs[i].cb = NULL;
      g_subs[i].user = NULL;
      return HAL_OK;
    }
  }
  return HAL_ERROR;
}

static inline void radio_notify_rx(const uint8_t *data, size_t len) {
  for (unsigned i = 0; i < RADIO_UART_MAX_SUBSCRIBERS; i++) {
    radio_rx_cb_t cb = g_subs[i].cb;
    if (cb) {
      cb(data, len, g_subs[i].user);
    }
  }
}

uint8_t radio_uart_current_rx_is_command_frame(void) {
  return g_current_rx_is_command_frame;
}

/* Bounded resync state: only a proven rejected CRC parent grants scanning. */
static struct {
  uint16_t remaining, cursor, epoch_length, retry_from;
} g_rejected_frame;
_Static_assert(sizeof(g_rejected_frame) == 8U, "Rejected span state is bounded");

static void radio_frame_buf_consume(size_t count)
{
  g_partial_frame_waiting = 0U;
  g_rejected_frame.remaining = count >= g_rejected_frame.remaining ? 0U :
      (uint16_t)(g_rejected_frame.remaining - count);
  g_rejected_frame.cursor = 1U;
  g_rejected_frame.retry_from = UINT16_MAX;
  if (count >= g_frame_len) {
    g_rejected_frame.remaining = 0U;
    g_frame_len = 0U;
    return;
  }

  memmove(g_frame_buf, &g_frame_buf[count], g_frame_len - count);
  g_frame_len -= count;
  g_rejected_frame.epoch_length = g_frame_len;
}

/* Additional scan work is bounded for each parser invocation. No scan inside
 * an unknown/CRC-valid parent. New bytes never rewind an unfinished pass. */
static size_t radio_rejected_anchor(unsigned *steps, size_t *crc_bytes)
{
  if (g_rejected_frame.remaining == 0U) return 0U;
  for (;;) {
    while (g_rejected_frame.cursor <= g_rejected_frame.remaining &&
           (size_t)g_rejected_frame.cursor + 1U < g_frame_len) {
      if (*steps == 0U) return 0U;
      --*steps;
      const size_t at = g_rejected_frame.cursor;
      const uint8_t *frame = g_frame_buf + at;
      const uint8_t command = frame[0] == RADIO_UART_COMMAND_SYNC_0 &&
          frame[1] == RADIO_UART_COMMAND_SYNC_1;
      const uint8_t data = frame[0] == RADIO_UART_FRAME_SYNC_0 &&
          frame[1] == RADIO_UART_FRAME_SYNC_1;
      if (!command && !data) { ++g_rejected_frame.cursor; continue; }
      if (at + RADIO_UART_FRAME_HEADER_SIZE > g_frame_len) {
        if (at < g_rejected_frame.retry_from) g_rejected_frame.retry_from = (uint16_t)at;
        ++g_rejected_frame.cursor; continue;
      }
      const size_t length = (size_t)frame[2] | ((size_t)frame[3] << 8U);
      if (length < 4U || length > RADIO_UART_MAX_PAYLOAD_SIZE) {
        ++g_rejected_frame.cursor; continue;
      }
      if (at + RADIO_UART_FRAME_HEADER_SIZE + length > g_frame_len) {
        if (at < g_rejected_frame.retry_from) g_rejected_frame.retry_from = (uint16_t)at;
        ++g_rejected_frame.cursor; continue;
      }
      const uint8_t *body = frame + RADIO_UART_FRAME_HEADER_SIZE;
      const uint8_t scheduler = command && (length == 7U || length == 9U) &&
          body[0] == 'R' && body[1] == 'S' && body[2] == 1U && body[3] <= 1U;
      if (scheduler) { ++g_rejected_frame.cursor; continue; }
      if (length - 4U > *crc_bytes) return 0U;
      *crc_bytes -= length - 4U;
      const uint8_t *crc = body + length - 4U;
      const uint32_t expected = (uint32_t)crc[0] | ((uint32_t)crc[1] << 8U) |
          ((uint32_t)crc[2] << 16U) | ((uint32_t)crc[3] << 24U);
      ++g_rejected_frame.cursor;
      const size_t skip = command && length >= 5U &&
          recovery_mesh_self_checked(body[0]); /* RR v2 self-checked */
      if (launchcore_crc32(body + skip, length - 4U - skip) == expected) return at;
    }
    /* A single trailing byte may become a sync after append. */
    if (g_rejected_frame.cursor <= g_rejected_frame.remaining &&
        g_rejected_frame.cursor < g_rejected_frame.retry_from)
      g_rejected_frame.retry_from = g_rejected_frame.cursor;
    if (g_rejected_frame.epoch_length == g_frame_len ||
        g_rejected_frame.retry_from == UINT16_MAX) return 0U;
    g_rejected_frame.cursor = g_rejected_frame.retry_from;
    g_rejected_frame.retry_from = UINT16_MAX;
    g_rejected_frame.epoch_length = g_frame_len;
  }
}

static void radio_frame_buf_append(const uint8_t *data, size_t len)
{
  if (!data || len == 0U) {
    return;
  }

  if (len >= RADIO_UART_FRAME_BUF_SIZE) {
    data += len - RADIO_UART_FRAME_BUF_SIZE;
    len = RADIO_UART_FRAME_BUF_SIZE;
    g_frame_len = 0U;
    g_rejected_frame.remaining = 0U;
  } else if (g_frame_len + len > RADIO_UART_FRAME_BUF_SIZE) {
    radio_frame_buf_consume(g_frame_len + len - RADIO_UART_FRAME_BUF_SIZE);
  }

  memcpy(&g_frame_buf[g_frame_len], data, len);
  g_frame_len += len;
}

static void radio_process_buffered_frames(void)
{
  unsigned scan_steps = 64U;
  size_t scan_crc_bytes = RADIO_UART_MAX_PAYLOAD_SIZE;
  while (g_frame_len > 0U) {
    size_t sync_pos = 0U;
    uint8_t found_sync = 0U;

    while ((sync_pos + 1U) < g_frame_len) {
      if ((g_frame_buf[sync_pos] == RADIO_UART_FRAME_SYNC_0 &&
           g_frame_buf[sync_pos + 1U] == RADIO_UART_FRAME_SYNC_1) ||
          (g_frame_buf[sync_pos] == RADIO_UART_COMMAND_SYNC_0 &&
           g_frame_buf[sync_pos + 1U] == RADIO_UART_COMMAND_SYNC_1) ||
          (g_frame_buf[sync_pos] == RADIO_UART_ASCII_SYNC_0 &&
           g_frame_buf[sync_pos + 1U] == RADIO_UART_ASCII_SYNC_1)) {
        found_sync = 1U;
        break;
      }
      sync_pos++;
    }

    if (!found_sync) {
      g_rejected_frame.remaining = 0U;
      const uint8_t keep_sync_prefix =
          (g_frame_buf[g_frame_len - 1U] == RADIO_UART_FRAME_SYNC_0 ||
           g_frame_buf[g_frame_len - 1U] == RADIO_UART_COMMAND_SYNC_0 ||
           g_frame_buf[g_frame_len - 1U] == RADIO_UART_ASCII_SYNC_0) ? 1U : 0U;
      /* A retained single prefix is normal UART fragmentation, not lost sync. */
      if (g_frame_len > (size_t)keep_sync_prefix) {
        g_rx_sync_loss++;
      }
      if (keep_sync_prefix) {
        g_frame_buf[0] = g_frame_buf[g_frame_len - 1U];
        g_frame_len = 1U;
      } else {
        g_frame_len = 0U;
      }
      return;
    }

    if (sync_pos > 0U) {
      radio_frame_buf_consume(sync_pos);
    }

    if (g_frame_len < RADIO_UART_FRAME_HEADER_SIZE) {
      return;
    }

    const uint8_t is_command_frame =
        (g_frame_buf[0] == RADIO_UART_COMMAND_SYNC_0 &&
         g_frame_buf[1] == RADIO_UART_COMMAND_SYNC_1) ? 1U : 0U;
    const uint8_t is_ascii_frame =
        (g_frame_buf[0] == RADIO_UART_ASCII_SYNC_0 &&
         g_frame_buf[1] == RADIO_UART_ASCII_SYNC_1) ? 1U : 0U;

    const size_t payload_len =
        (size_t)g_frame_buf[2] | ((size_t)g_frame_buf[3] << 8U);
    if (payload_len == 0U || payload_len > RADIO_UART_MAX_PAYLOAD_SIZE) {
      g_rx_bad_len++;
      radio_frame_buf_consume(1U);
      continue;
    }

    if (g_frame_len < (RADIO_UART_FRAME_HEADER_SIZE + payload_len)) {
      const size_t anchor = radio_rejected_anchor(&scan_steps, &scan_crc_bytes);
      if (anchor != 0U) {
        radio_frame_buf_consume(anchor);
        continue;
      }
      const uint32_t now = radio_now_ms();
      if (!g_partial_frame_waiting) {
        g_partial_frame_started_ms = now;
        g_partial_frame_waiting = 1U;
      } else if ((uint32_t)(now - g_partial_frame_started_ms) >=
                 RADIO_PARTIAL_FRAME_TIMEOUT_MS) {
        /* Discard only one byte so an intact following frame can recover. */
        g_rx_bad_len++;
        radio_frame_buf_consume(1U);
        continue;
      }
      return;
    }

    const uint8_t *body = &g_frame_buf[RADIO_UART_FRAME_HEADER_SIZE];
    /* Every SDK data representation and every RR envelope has a trailing
     * CRC32. Validate it before consuming the claimed UART length: an
     * interrupted write can otherwise absorb an intact following retry.
     * A self-checked RR marker is outside its SDK frame's CRC; any other
     * body's CRC covers all of it. Native scheduler commands and ASCII
     * retain their separate framing. */
    const uint8_t is_recovery_envelope = is_command_frame && payload_len >= 1U &&
        body[0] >= RECOVERY_MESH_MARKER_MIN;
    const size_t crc_skip = is_recovery_envelope &&
        recovery_mesh_self_checked(body[0]);
    const uint8_t is_scheduler_command = is_command_frame &&
        (payload_len == 7U || payload_len == 9U) &&
        body[0] == 'R' && body[1] == 'S' && body[2] == 1U && body[3] <= 1U;
    if (!is_ascii_frame && !is_scheduler_command) {
      uint32_t expected = 0U;
      if (payload_len >= 4U) {
        const uint8_t *crc = &body[payload_len - 4U];
        expected = (uint32_t)crc[0] | ((uint32_t)crc[1] << 8U) |
                   ((uint32_t)crc[2] << 16U) | ((uint32_t)crc[3] << 24U);
      }
      if (payload_len < (is_recovery_envelope ? 5U : 4U) ||
          launchcore_crc32(body + crc_skip, payload_len - 4U - crc_skip) !=
              expected) {
        /* A truncated frame can absorb the next frame's sync. Check integrity
         * before consuming the claimed length, then retain bytes for resync. */
        ++g_rx_crc_errors;
        const uint16_t rejected = (uint16_t)(RADIO_UART_FRAME_HEADER_SIZE + payload_len);
        if (rejected > g_rejected_frame.remaining) g_rejected_frame.remaining = rejected;
        radio_frame_buf_consume(1U);
        continue;
      }
    }

    g_rejected_frame.remaining = 0U;
    g_current_rx_is_command_frame = is_command_frame;
    g_last_frame_payload_len = (uint16_t)payload_len;
    g_last_frame_kind = is_command_frame ? 2U : (is_ascii_frame ? 3U : 1U);
    radio_uart_store_preview(g_last_frame_preview,
                             &g_last_frame_preview_len,
                             &g_frame_buf[RADIO_UART_FRAME_HEADER_SIZE],
                             payload_len);
    g_rx_frame_end_bytes = g_rx_appended_bytes -
        (uint32_t)(g_frame_len - (RADIO_UART_FRAME_HEADER_SIZE + payload_len));
    const uint8_t *notify_data = &g_frame_buf[RADIO_UART_FRAME_HEADER_SIZE];
    size_t notify_len = payload_len;
    uint8_t notify_command = is_command_frame;
    if (recovery_mesh_uplink(&notify_data, &notify_len, &notify_command)) {
      g_current_rx_is_command_frame = notify_command;
      radio_notify_rx(notify_data, notify_len);
    }
    g_current_rx_is_command_frame = 0U;
    g_radio_rx_frames_ok++;
    radio_frame_buf_consume(RADIO_UART_FRAME_HEADER_SIZE + payload_len);
  }
}

/* Drain complete frames before appending bytes from the following frame.
 * A UART chunk can straddle the end of a maximum-size frame; appending the
 * whole chunk first would evict the still-incomplete frame's sync/header. */
static void radio_process_framed_bytes(const uint8_t *data, size_t len)
{
  if (data == NULL) return;
  while (len != 0U) {
    const size_t room = RADIO_UART_FRAME_BUF_SIZE - g_frame_len;
    const size_t take = len < room ? len : room;
    radio_frame_buf_append(data, take);
    g_rx_appended_bytes += (uint32_t)take;
    data += take;
    len -= take;
    radio_process_buffered_frames();
  }
}

/* Push one RX chunk into ring (ISR context) */
static inline void radio_rx_ring_push_isr(const uint8_t *data, uint16_t len)
{
  if (len == 0) return;
  if (len > RADIO_UART_RX_BUF_SIZE) len = RADIO_UART_RX_BUF_SIZE;

  /* Reject a whole chunk if full; never overwrite already accepted bytes. */
  if (len > RADIO_UART_RX_RING_BYTES - g_rx_count) {
    g_rx_isr_drops++;
    return;
  }

  const uint32_t tail = g_rx_tail;
  const uint32_t first = len < RADIO_UART_RX_RING_BYTES - tail
                             ? len : RADIO_UART_RX_RING_BYTES - tail;
  memcpy(&g_rx_ring[tail], data, first);
  memcpy(g_rx_ring, data + first, len - first);
  g_rx_tail = (tail + len) % RADIO_UART_RX_RING_BYTES;
  g_rx_count += len;
  g_rx_isr_chunks++;
  g_rx_isr_bytes += len;
}

/* Pop bounded byte batches in thread context. ISR fragments need not be frames. */
static inline uint8_t radio_rx_ring_pop_thread(radio_rx_item_t *out)
{
  uint8_t have = 0;
  __disable_irq();
  const uint32_t count = g_rx_count;
  if (count > 0U) {
    const uint32_t len = count < RADIO_UART_RX_BUF_SIZE ? count : RADIO_UART_RX_BUF_SIZE;
    const uint32_t head = g_rx_head;
    const uint32_t first = len < RADIO_UART_RX_RING_BYTES - head
                               ? len : RADIO_UART_RX_RING_BYTES - head;
    out->len = (uint16_t)len;
    memcpy(out->data, &g_rx_ring[head], first);
    memcpy(out->data + first, g_rx_ring, len - first);
    g_rx_head = (head + len) % RADIO_UART_RX_RING_BYTES;
    g_rx_count -= len;
    have = 1;
  }
  __enable_irq();
  return have;
}


/**
 * Call this periodically from a THREAD (NOT ISR).
 * This is the ONLY place subscriber callbacks run.
 */
void radio_uart_process_rx(void)
{
  uint32_t processed = 0U;
  if (g_radio_modem_hold) return;
  radio_uart_sample_rx_pin();
  radio_uart_recover_rx_if_needed();



  radio_rx_item_t item;
  while (processed < RADIO_UART_RX_SERVICE_BUDGET &&
         radio_rx_ring_pop_thread(&item)) {
#if !RFBOARD_LORA_SCHEDULER
    radio_uart_note_heard_air(item.len);
#endif
    radio_process_framed_bytes(item.data, (size_t)item.len);
    processed++;
  }
  if (processed == RADIO_UART_RX_SERVICE_BUDGET && g_rx_count > 0U) {
    g_radio_rx_service_budget_hits++;
  }
  /* Expiry must run even when the damaged frame is followed by silence. */
  radio_process_buffered_frames();
  g_radio_rx_service_passes++;
}

/*
  Own the HAL callback here.
  IMPORTANT: ISR does NOT call subscribers anymore.
*/
/* Receive instant of the frame being delivered: its own last byte. */
uint64_t radio_uart_last_rx_us(void)
{
  const uint64_t us = radio_rx_frame_us(g_rx_frame_end_bytes, radio_ts_watch_baud());
  return us ? us : g_rx_event_us;
}

static radio_frame_obsolete_cb_t g_obsolete_check;
volatile uint32_t g_radio_tx_obsolete_drops __attribute__((used)) = 0U;

void radio_uart_set_obsolete_check(radio_frame_obsolete_cb_t cb) { g_obsolete_check = cb; }

/* Small single-frame ordinary entries only (battery, status): the copy that
 * went on air after every owner's ACK had reached RF. The check runs with
 * the queue unlocked; the entry is removed only if it is still unchanged. */
uint32_t radio_uart_drop_obsolete(void) {
  enum { MAX_CHECK = 96U };
  uint8_t frame[MAX_CHECK];
  uint32_t dropped = 0U;
  if (!g_obsolete_check) return 0U;
  for (uint32_t i = 0U;; ++i) {
    if (radio_uart_lock_tx_queue() != HAL_OK) break;
    if (i >= g_tx_count) {
      radio_uart_unlock_tx_queue();
      break;
    }
    const radio_tx_queue_item_t item = g_tx_queue[i];
    const uint8_t candidate = item.priority < RADIO_UART_PRIORITY_NETWORK_CONTROL &&
        item.uart_frames <= 1U && item.len > RADIO_UART_FRAME_HEADER_SIZE && item.len <= MAX_CHECK;
    if (candidate) memcpy(frame, &g_tx_queue_bytes[item.offset], item.len);
    radio_uart_unlock_tx_queue();
    if (!candidate || !g_obsolete_check(&frame[RADIO_UART_FRAME_HEADER_SIZE],
                                        item.len - RADIO_UART_FRAME_HEADER_SIZE)) continue;
    if (radio_uart_lock_tx_queue() != HAL_OK) break;
    if (i < g_tx_count && g_tx_queue[i].len == item.len &&
        g_tx_queue[i].enqueued_ms == item.enqueued_ms &&
        memcmp(&g_tx_queue_bytes[g_tx_queue[i].offset], frame, item.len) == 0) {
      radio_uart_remove_queue_index(i);
      ++dropped;
      --i;
    }
    radio_uart_unlock_tx_queue();
  }
  g_radio_tx_obsolete_drops += dropped;
  return dropped;
}

void radio_uart_watch_frame(const uint8_t *bytes, size_t len) {
  if (!bytes || len == 0U || len > RADIO_TS_WATCH_MAX || g_ts_watch.state == 2U) return;
  memcpy(g_ts_watch.bytes, bytes, len);
  g_ts_watch.len = (uint8_t)len;
  g_ts_watch.state = 1U;
}

uint8_t radio_uart_take_watched_sent(const uint8_t **bytes, size_t *len, uint64_t *sent_us) {
  if (g_ts_watch.state != 3U) return 0U;
  *bytes = g_ts_watch.bytes;
  *len = g_ts_watch.len;
  *sent_us = g_ts_watch.us;
  g_ts_watch.state = 0U;
  return 1U;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  if (!g_huart) return;
  if (huart->Instance != g_huart->Instance) return;
  g_rx_irq_events++;
  g_rx_event_us = board_now_us();

  if (Size > 0) {
    g_last_rx_len = Size;
    radio_uart_store_preview(g_last_rx_preview,
                             &g_last_rx_preview_len,
                             g_rx_buf,
                             Size);
    uart_dma_rx_consume(g_rx_buf, sizeof(g_rx_buf), Size,
                        &g_rx_dma_position, radio_rx_ring_push_isr);
  }
  radio_rx_note_event((uint32_t)g_rx_isr_bytes, g_rx_event_us);

  /* Circular DMA remains armed across HT, TC and IDLE. Error recovery owns
   * restarts; rearming here creates a receive gap on every UART fragment. */
}



/* ISR: the completed DMA item is the one dequeued last (one owner at a time). */
static void radio_uart_note_ack_completion(void)
{
  const uint32_t frames = g_tx_dma_ack_frames;
  if (!frames) return;
  g_tx_dma_ack_frames = 0U;
  const uint32_t oldest_ms = radio_now_ms() - g_tx_dma_item.enqueued_ms;
  const uint32_t total_ms = oldest_ms * frames;
  g_tx_ack_wait_sum_ms += total_ms > g_tx_dma_ack_offset_ms ?
      total_ms - g_tx_dma_ack_offset_ms : 0U;
  g_tx_ack_wait_frames += frames;
  if (oldest_ms > g_tx_ack_wait_max_ms) g_tx_ack_wait_max_ms = oldest_ms;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (!g_huart) return;
  if (huart->Instance != g_huart->Instance) return;

  const uint8_t preserves_rx = g_tx_dma_preserves_rx;
  const uint8_t uart_frames = g_tx_dma_busy && preserves_rx && g_tx_dma_item.uart_frames
                                  ? g_tx_dma_item.uart_frames : 1U;
#if !RFBOARD_LORA_SCHEDULER
  if (g_tx_dma_busy && preserves_rx) {
    if (g_tx_receipt_tail.ready == 1U) {
      g_tx_receipt_tail.first_stop_ms = radio_now_ms();
      g_tx_receipt_tail.ready = 2U;
    }
    radio_uart_account_completed_item(&g_tx_dma_item);
    const uint32_t credit = (uint32_t)g_tx_completed_service_credit_ms + g_tx_pending_service_ms;
    g_tx_completed_service_credit_ms = (uint8_t)(credit > RADIO_PACKET_SERVICE_CREDIT_CAP_MS ? RADIO_PACKET_SERVICE_CREDIT_CAP_MS : credit);
  }
  g_tx_pending_service_ms = 0U;
  radio_uart_mark_tx_drained();
#endif
  if (g_tx_dma_busy && preserves_rx) radio_uart_note_ack_completion();
#if RADIO_TURN_PERIOD_MS > 0 && !RFBOARD_LORA_SCHEDULER
  radio_uart_turn_note_end(radio_now_ms());
#endif
  radio_ts_watch_note_complete(board_now_us(), radio_ts_watch_baud());
  g_tx_dma_busy = 0U;
  g_tx_dma_preserves_rx = 0U;
  g_radio_tx_ok += uart_frames;
  g_tx_dma_complete++;
  if (!preserves_rx && radio_uart_start_rx() != HAL_OK) {
    g_rx_restart_errors++;
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (!g_huart || huart->Instance != g_huart->Instance) return;
#if !RFBOARD_LORA_SCHEDULER
  /* An RX error may conservatively discard pending service credit too.
   * Never fund an errored TX from a later or spurious completion callback. */
  g_tx_pending_service_ms = 0U;
  g_tx_receipt_tail.ready = 0U;
#endif
  ++g_rx_errors;
  /* HAL has completed its error callback before the service loop rearms RX.
   * A one-shot rearm here can fail while the UART/DMA lock is still busy. */
  g_rx_restart_pending = 1U;
}

/* Startup modem check (rfd_modem_port.c). While held, queued frames wait
 * (and age out as on a busy link) and the modem check owns RX and TX. */
static void radio_rx_ring_clear(void)
{
  __disable_irq();
  g_rx_appended_bytes += (uint32_t)g_rx_count;
  g_rx_head = g_rx_tail;
  g_rx_count = 0U;
  __enable_irq();
}

uint8_t radio_uart_set_modem_hold(uint8_t on)
{
  if (!g_huart) return 0U;
  /* Never go deaf with an owned frame (a receipt, a relayed command) in
   * the queue or on the wire: it would wait out the whole modem check. */
  if (on && (g_tx_dma_busy || g_tx_count != 0U)) return 0U;
  g_radio_modem_hold = on ? 1U : 0U;
  radio_rx_ring_clear();
  g_frame_len = 0U;
  g_partial_frame_waiting = 0U;
  return 1U;
}

int radio_uart_modem_write(const uint8_t *bytes, size_t len)
{
  if (!g_huart || !g_radio_modem_hold || g_tx_dma_busy) return -1;
  /* Polled TX of a short AT command; circular RX DMA stays armed. */
  return HAL_UART_Transmit(g_huart, (uint8_t *)bytes, (uint16_t)len, 50U) == HAL_OK
             ? (int)len : -1;
}

int radio_uart_modem_read(uint8_t *buf, size_t cap)
{
  if (!g_radio_modem_hold) return -1;
  radio_uart_recover_rx_if_needed();
  size_t n = 0U;
  __disable_irq();
  while (n < cap && g_rx_count > 0U) {
    buf[n++] = g_rx_ring[g_rx_head];
    g_rx_head = (radio_rx_index_t)((g_rx_head + 1U) % RADIO_UART_RX_RING_BYTES);
    g_rx_count--;
  }
  g_rx_appended_bytes += (uint32_t)n;
  __enable_irq();
  return (int)n;
}

uint32_t board_health_uart_rx_drops(void) { return g_rx_isr_drops; }

/* BOARD_HEALTH words 16..21, read with interrupts masked. Timing and
 * high-water restart at each report; stale drops are cumulative. */
#define RADIO_TX_TIMING_HEALTH_TAG 0x31544652UL /* "RFT1" little-endian */
void board_health_radio_tx_timing(uint32_t words[6])
{
  const uint32_t frames = g_tx_ack_wait_frames;
  words[0] = RADIO_TX_TIMING_HEALTH_TAG;
  words[1] = frames;
  words[2] = frames ? g_tx_ack_wait_sum_ms / frames : 0U;
  words[3] = g_tx_ack_wait_max_ms;
  words[4] = g_tx_queue_high_water;
  words[5] = g_tx_drop_stale;
  g_tx_ack_wait_frames = 0U;
  g_tx_ack_wait_sum_ms = 0U;
  g_tx_ack_wait_max_ms = 0U;
  g_tx_queue_high_water = g_tx_count;
}
