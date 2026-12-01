"""Radio packet FEC in RF's turn (Core/Inc/radio_fec.h, radio.c's writer).

The writer protects each ordinary DMA item's UART data frames and appends the
repairs that fit the item's limit (RF's turn burst left, the batch limit, the
buffer) and air budget; a repair that does not fit is dropped and counted,
and nothing after it in the same call is written. Items with a time sync
frame, ACK batches and control items carry no repairs. A requeued write
loses its repairs."""
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _function(source, signature):
    start = source.index(signature)
    return source[start:source.index("\n}\n", start) + 3]


def _run_c(program):
    with tempfile.TemporaryDirectory() as directory:
        exe = str(Path(directory) / "test")
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-fsanitize=address,undefined", "-I", str(ROOT / "Core/Inc"),
                        "-x", "c", "-", "-o", exe], input=program, text=True, check=True)
        subprocess.run([exe], check=True)


class RadioFecHelpers(unittest.TestCase):
    def test_time_sync_items_and_command_frames_carry_no_repairs(self):
        _run_c(r"""
#include <assert.h>
#include <string.h>
#include "radio_fec.h"
static size_t frame(uint8_t *out, const uint8_t *body, size_t n) {
  out[0] = 0xA5; out[1] = 0x5A; out[2] = (uint8_t)n; out[3] = 0;
  memcpy(out + 4, body, n);
  return n + 4;
}
int main(void) {
  /* canonical: flags, type ULEB128 */
  const uint8_t gps[] = {0x00, 100, 1, 2, 3, 4, 5, 6};
  const uint8_t ts_req[] = {0x00, 5, 9, 9, 9, 9};
  const uint8_t big[] = {0x00, 0x8C, 0xFC, 0xDC, 0x79, 1, 2, 3, 4}; /* 255278604 */
  /* FULL template: 0x60, template id, base delta, then the canonical frame */
  const uint8_t full_ts[] = {0x60, 3, 0x81, 0x01, 0x00, 6, 1, 2, 3, 4};
  const uint8_t delta[] = {0x61, 3, 1, 2, 3, 4};
  assert(radio_fec_frame_type(gps, sizeof gps) == 100U);
  assert(radio_fec_frame_type(big, sizeof big) == 255278604U);
  assert(radio_fec_frame_type(full_ts, sizeof full_ts) == 6U);
  assert(radio_fec_frame_type(delta, sizeof delta) == UINT32_MAX);
  uint8_t item[256];
  size_t n = frame(item, gps, sizeof gps);
  n += frame(item + n, big, sizeof big);
  n += frame(item + n, delta, sizeof delta);
  assert(radio_fec_item_eligible(item, n));
  size_t m = n + frame(item + n, ts_req, sizeof ts_req);
  assert(!radio_fec_item_eligible(item, m));
  m = n + frame(item + n, full_ts, sizeof full_ts);
  assert(!radio_fec_item_eligible(item, m));
  /* A command frame (A6 5B, the turn beacon) or a torn item: none. */
  item[n] = 0xA6; item[n + 1] = 0x5B;
  assert(!radio_fec_item_eligible(item, m));
  assert(!radio_fec_item_eligible(item, n - 1));
  assert(!radio_fec_item_eligible(item, 0));
  /* Fit: header (4) plus the repair within the limit. */
  assert(radio_fec_repair_fits(100, 50, 154));
  assert(!radio_fec_repair_fits(100, 50, 153));
  assert(!radio_fec_repair_fits(100, 0, 1000));
  return 0;
}
""")

    def test_writer_appends_what_fits_and_drops_the_rest(self):
        source = (ROOT / "Core/Src/radio.c").read_text()
        emit = _function(source, "static SedsResult radio_uart_fec_emit(")
        protect = _function(source, "static void radio_uart_fec_protect_item(")
        strip = _function(source, "static void radio_uart_fec_strip(")
        _run_c(r"""
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "radio_fec.h"
typedef enum { SEDS_OK = 0, SEDS_ERR = -1 } SedsResult;
typedef SedsResult (*SedsTransmitFn)(const uint8_t *, size_t, void *);
typedef SedsResult (*radio_uart_fec_fn)(const uint8_t *, size_t, SedsTransmitFn, void *);
#define RADIO_UART_FRAME_SYNC_0 0xA5U
#define RADIO_UART_FRAME_SYNC_1 0x5AU
#define RADIO_UART_FRAME_HEADER_SIZE 4U
typedef struct {
  uint16_t len;
  uint8_t data[300];
  uint8_t uart_frames;
} radio_tx_item_t;
static radio_uart_fec_fn g_radio_fec;
static uint32_t g_tx_fec_limit, g_tx_fec_budget_ms;
static uint16_t g_tx_dma_repair_bytes;
static uint8_t g_tx_dma_repair_frames;
static uint32_t g_radio_fec_repairs_written, g_radio_fec_repair_bytes_written;
static uint32_t g_radio_fec_repairs_skipped, g_radio_fec_repair_bytes_skipped;
static uint32_t radio_uart_air_ms(uint16_t len) { return (len + 16U) * 8U / 25U; }
""" + emit + protect + strip + r"""
/* Fake router: each protected frame closes a block whose two repairs (a
 * split repair) are `piece` bytes each. */
static unsigned protected_frames;
static size_t piece = 30;
static SedsResult fake(const uint8_t *frame, size_t len, SedsTransmitFn emit, void *user) {
  uint8_t repair[200];
  assert(frame && len >= 2);
  ++protected_frames;
  memset(repair, 0x68, sizeof repair);
  if (emit(repair, piece, user) != SEDS_OK) return SEDS_ERR;
  return emit(repair, piece, user);
}
static void make(radio_tx_item_t *it, unsigned frames, unsigned body) {
  it->len = 0; it->uart_frames = (uint8_t)frames;
  for (unsigned f = 0; f < frames; ++f) {
    uint8_t *at = &it->data[it->len];
    at[0] = 0xA5; at[1] = 0x5A; at[2] = (uint8_t)body; at[3] = 0;
    memset(at + 4, 0x11, body);
    it->len = (uint16_t)(it->len + 4 + body);
  }
  g_tx_dma_repair_bytes = 0; g_tx_dma_repair_frames = 0;
}
int main(void) {
  radio_tx_item_t it;
  g_radio_fec = fake;
  g_tx_fec_budget_ms = 1000;
  /* Room for everything: both frames protected, four pieces appended after
   * the original frames, as UART data frames of their own. */
  make(&it, 2, 40);
  g_tx_fec_limit = 300;
  radio_uart_fec_protect_item(&it);
  assert(protected_frames == 2);
  assert(it.len == 88 + 4 * 34 && it.uart_frames == 6);
  assert(it.data[88] == 0xA5 && it.data[89] == 0x5A && it.data[90] == 30 && it.data[92] == 0x68);
  assert(g_radio_fec_repairs_written == 4 && g_radio_fec_repair_bytes_written == 120);
  /* A requeue takes the repairs back off. */
  radio_uart_fec_strip(&it);
  assert(it.len == 88 && it.uart_frames == 2);
  /* The limit fits one piece: the second is dropped, and so is everything
   * after it in this item (the limit closes), never written later. */
  make(&it, 2, 40);
  g_tx_fec_limit = 88 + 34 + 33;
  radio_uart_fec_protect_item(&it);
  assert(it.len == 88 + 34 && it.uart_frames == 3);
  assert(g_radio_fec_repairs_skipped == 1 && g_radio_fec_repair_bytes_skipped == 30);
  assert(g_tx_fec_limit == 0);
  /* The air budget binds too. */
  make(&it, 1, 40);
  g_tx_fec_limit = 300; g_tx_fec_budget_ms = radio_uart_air_ms(44 + 33);
  unsigned before = protected_frames;
  radio_uart_fec_protect_item(&it);
  assert(it.len == 44 && protected_frames == before + 1);
  /* An item that may carry no repairs is not protected at all. */
  make(&it, 2, 40);
  g_tx_fec_limit = 0; g_tx_fec_budget_ms = 1000;
  before = protected_frames;
  radio_uart_fec_protect_item(&it);
  assert(protected_frames == before && it.len == 88);
  return 0;
}
""")


class RadioFecWiring(unittest.TestCase):
    def setUp(self):
        self.radio = (ROOT / "Core/Src/radio.c").read_text()
        self.service = self.radio.split("uint32_t radio_uart_process_tx_with_budget", 1)[1] \
            .split("HAL_StatusTypeDef radio_uart_subscribe_rx", 1)[0]

    def test_only_ordinary_items_without_time_sync_carry_repairs(self):
        dequeue = _function(self.radio, "static uint8_t radio_uart_dequeue_frame_with_budget(")
        gate = dequeue[dequeue.index("g_tx_fec_limit = ordinary_batch"):]
        gate = gate[:gate.index(";") + 1]
        for needed in ("ordinary_batch", "!ack_batch", "radio_fec_item_eligible(",
                       "radio_ts_watch_find(", "batch_limit"):
            self.assertIn(needed, gate)
        # Checked before packing, while the frames are still plain.
        self.assertLess(dequeue.index("g_tx_fec_limit = ordinary_batch"),
                        dequeue.index("radio_uart_pack_compact_bundle(out)"))
        # batch_limit already holds what is left of RF's turn burst.
        self.assertLess(dequeue.index("if (turn_left < batch_limit) batch_limit = turn_left;"),
                        dequeue.index("g_tx_fec_limit = ordinary_batch"))

    def test_protect_before_the_write_and_its_air_is_charged(self):
        s = self.service
        self.assertLess(s.index("radio_uart_fec_protect_item(&item);"),
                        s.index("g_tx_dma_item = item;"))
        self.assertIn("radio_uart_mark_tx_quiet(g_tx_dma_item.len);", s)
        # The flush runs only after the queue gave nothing, never on a borrowed ACK turn.
        self.assertIn("(!borrowed_ack && radio_uart_fec_flush_item(&item, budget_ms))", s)
        self.assertLess(s.index("radio_uart_dequeue_frame_with_budget(&item, budget_ms)"),
                        s.index("radio_uart_fec_flush_item(&item, budget_ms)"))
        # Both requeue paths drop the repairs first.
        self.assertEqual(s.count("radio_uart_fec_strip(&g_tx_dma_item);"), 2)
        for part in s.split("radio_uart_requeue_frame_front(&g_tx_dma_item)")[:-1]:
            self.assertIn("radio_uart_fec_strip(&g_tx_dma_item);", part[-120:])

    def test_flush_once_per_locked_turn_inside_rf_burst(self):
        flush = _function(self.radio, "static uint8_t radio_uart_fec_flush_item(")
        for needed in ("g_tx_count != 0U", "RADIO_TURN_GRID_LOCKED",
                       "radio_uart_turn_grid_phase(now) >= RADIO_TURN_BURST_MS",
                       "turn == g_tx_fec_flushed_turn",
                       "g_tx_fec_limit = radio_uart_turn_bytes_left(now);",
                       "g_radio_fec(NULL, 0U, radio_uart_fec_emit, it);"):
            self.assertIn(needed, flush)

    def test_router_hook_and_rx_path(self):
        telemetry = (ROOT / "Core/Src/telemetry.c").read_text()
        hook = _function(telemetry, "static SedsResult telemetry_radio_fec(")
        self.assertIn("seds_router_fec_protect_frame(g_router.r, side, frame, len", hook)
        self.assertIn("seds_router_fec_flush_side(g_router.r, side, false, emit, user)", hook)
        self.assertLess(hook.index("telemetry_router_enter()"),
                        hook.index("seds_router_fec_protect_frame"))
        self.assertIn("radio_uart_set_fec(telemetry_radio_fec);", telemetry)
        # Received repairs (0x68/0x69) reach the radio side: the copy filter
        # keys only known command types, and a repair's first byte names none.
        rx = _function(telemetry, "static void telemetry_radio_rx_locked(")
        self.assertLess(rx.index("telemetry_radio_copy_dropped(data, len)"),
                        rx.index("seds_router_receive_packed_from_side_at("))
        probe = (ROOT / "Core/Inc/sim_network_probe.h").read_text()
        self.assertIn("if (data[0] != 0x60U) return UINT32_MAX;", probe)


if __name__ == "__main__":
    unittest.main()
