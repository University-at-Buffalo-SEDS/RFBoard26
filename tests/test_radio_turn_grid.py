"""RF air turns on the SEDSnet network-time grid, the per-turn beacon and the
CAN duplicate filter for radio copies of Abort/commands.

Compiles the production helpers (radio.c's turn block, radio_turn_grid.h)
and drives them in time. GroundStation26 places its gap slots on the same
grid (docs/backend/rfd-modem-check.md, "Turn grid and slots")."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


def block(source, start_marker, end_marker):
    start = source.index(start_marker)
    return source[start:source.index(end_marker, start)]


def run_c(program, *extra):
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory)
        (path / 't.c').write_text(program)
        subprocess.run(['cc', '-std=c11', '-O1', '-Wall', '-Wextra', '-Werror',
                        '-fsanitize=address,undefined', '-I', str(ROOT / 'Core/Inc'), *extra,
                        '-o', str(path / 't'), str(path / 't.c'), '-lm'], check=True)
        subprocess.run([str(path / 't')], check=True)


TURN_PRELUDE = '''
#include <stdint.h>
#include <stdio.h>
#include <assert.h>
#define RFBOARD_LORA_SCHEDULER 0
#define RADIO_TURN_PERIOD_MS 200U
#define RADIO_BAUD_RATE 115200U
'''


def turn_block():
    source = (ROOT / 'Core/Src/radio.c').read_text()
    return block(source, '#define RADIO_TURN_BURST_MS', '#endif')


class TurnGrid(unittest.TestCase):
    def test_turns_open_only_on_the_network_time_grid(self):
        run_c(TURN_PRELUDE + turn_block() + r'''
int main(void) {
  /* Network time reads ...150 (phase 150) at local 1000: the next grid
   * boundary is at local 1050. */
  radio_uart_turn_grid_note(1000U, 1U, 1150U);
  /* Off the grid nothing may open a turn, ACKs and Abort acks included. */
  assert(radio_uart_turn_remaining_for(1000U, 1U) == 50U);
  assert(radio_uart_turn_remaining_ms(1049U) == 1U);
  assert(radio_uart_turn_bytes_left(1000U) == 0U);
  /* RF's share: phase 0..59. */
  assert(radio_uart_turn_remaining_ms(1050U) == 0U);
  assert(radio_uart_turn_bytes_left(1050U) == 691U);
  assert(radio_uart_turn_remaining_ms(1109U) == 0U);
  assert(radio_uart_turn_remaining_ms(1110U) == 140U);
  /* A frame starting late in the share opens the turn at its boundary: the
   * write is bounded to what is left of the 60 ms share. */
  radio_uart_turn_note_start(1070U);
  assert(g_tx_turn_started_ms == 1050U);
  assert(radio_uart_turn_bytes_left(1080U) == 345U);
  assert(radio_uart_turn_remaining_ms(1109U) == 0U);
  assert(radio_uart_turn_remaining_ms(1110U) == 140U);
  assert(radio_uart_turn_remaining_ms(1249U) == 1U);
  /* The next grid turn. */
  assert(radio_uart_turn_remaining_ms(1250U) == 0U);
  radio_uart_turn_note_start(1251U);
  assert(g_tx_turn_started_ms == 1250U);
  /* No traffic for a few turns, then a frame mid-gap waits for the grid. */
  assert(radio_uart_turn_remaining_ms(1530U) == 120U);
  assert(radio_uart_turn_remaining_ms(1650U) == 0U);
  /* Unlocked (time sync lost): traffic-triggered turns as before. */
  radio_uart_turn_grid_note(2000U, 0U, 0U);
  assert(radio_uart_turn_remaining_ms(2003U) == 0U);
  radio_uart_turn_note_start(2003U);
  assert(g_tx_turn_started_ms == 2003U);
  assert(radio_uart_turn_bytes_left(2003U) == 691U);
  /* Millisecond clock wraparound while locked. */
  radio_uart_turn_grid_note(0xFFFFFF00U, 1U, 0U);
  assert(radio_uart_turn_remaining_ms(0xFFFFFF00U + 60U) == 140U);
  assert(radio_uart_turn_remaining_ms(0xFFFFFF00U + 200U) == 0U);
  return 0;
}
''')

    def test_per_pass_refresh_corrects_a_one_percent_clock(self):
        # The RF HSI runs about 1% off. Network time (SEDSnet, rate-corrected)
        # is the truth; RF refreshes the grid phase every loop pass (~1 ms).
        # Turn starts must stay within 1 ms of the network boundary; with a
        # single sample they would walk off by about 2 ms per turn.
        run_c(TURN_PRELUDE + turn_block() + r'''
#include <math.h>
/* Local ms when network time is net_us: local runs 1% fast. */
static double local_at(double net_us) { return net_us * 1.01 / 1000.0; }
static int run(int refresh) {
  g_tx_turn_open = 0U;
  double worst = 0.0;
  unsigned turns = 0U;
  const double net0 = 1700000000000.0 * 1000.0 + 37000.0; /* network us */
  for (uint32_t local = 0U; local < 20000U; ++local) {
    /* network time at this local ms */
    const double net_us = net0 + (double)local / 1.01 * 1000.0;
    const uint64_t net_ms = (uint64_t)(net_us / 1000.0);
    if (refresh || local == 0U) radio_uart_turn_grid_note(local, 1U, (uint32_t)(net_ms % 200U));
    if (!g_tx_turn_open && radio_uart_turn_remaining_ms(local) == 0U) {
      radio_uart_turn_note_start(local);
      radio_uart_turn_note_end(local);
      /* local ms of the network boundary this turn belongs to */
      const double boundary_net_us = floor(net_us / 200000.0) * 200000.0;
      const double boundary_local = local_at(boundary_net_us - net0);
      const double err = fabs((double)g_tx_turn_started_ms - boundary_local);
      if (turns > 0U && err > worst) worst = err;
      ++turns;
    }
    (void)radio_uart_turn_remaining_ms(local);
  }
  printf("refresh=%d turns=%u worst=%.2f ms\n", refresh, turns, worst);
  assert(turns >= 95U);
  return (int)(worst * 100.0);
}
int main(void) {
  (void)radio_uart_turn_bytes_left(0U);
  assert(run(1) <= 100);  /* within 1 ms of the network boundary */
  assert(run(0) > 1000);  /* one sample: more than 10 ms off after 20 s */
  return 0;
}
''')

    def test_turn_cadence_tests_still_see_the_unlocked_behaviour(self):
        source = (ROOT / 'Core/Src/radio.c').read_text()
        self.assertIn('static volatile uint32_t g_tx_turn_grid;', turn_block())
        setter = block(source, 'void radio_uart_set_turn_grid(', '\n}\n')
        self.assertIn('radio_uart_turn_grid_note(radio_now_ms(), locked, net_phase_ms);', setter)


class TurnBeaconAndGridService(unittest.TestCase):
    def test_beacon_format_once_per_turn_and_lock_rule(self):
        run_c(r'''
#include <assert.h>
#include "radio_turn_grid.h"
int main(void) {
  uint8_t b[RADIO_TURN_BEACON_LEN];
  const uint64_t net = 1700000000123ULL; /* turn 8500000000, phase 123 */
  radio_turn_beacon_build(b, net - 123U + 5U, 200U, 1U, 15U);
  assert(b[0] == 0x52 && b[1] == 0x42 && b[2] == 1);
  assert(b[3] == (uint8_t)(8500000000ULL & 0xFFU));
  assert(b[4] == (RADIO_TURN_BEACON_FLAG_LOCKED | RADIO_TURN_BEACON_FLAG_ABORTED));
  assert(b[5] == 15);
  radio_turn_beacon_build(b, net, 200U, 0U, 0U);
  assert(b[4] == RADIO_TURN_BEACON_FLAG_LOCKED && b[5] == 0xFF);
  radio_turn_beacon_build(b, net, 200U, 1U, 4U);
  assert(b[4] == RADIO_TURN_BEACON_FLAG_LOCKED && b[5] == 4);
  /* Due once per turn index, only in the first 40 ms of the turn. */
  const uint64_t start = net - 123U;
  assert(radio_turn_beacon_due(start, 200U, 0xFFFFFFFFU));
  assert(radio_turn_beacon_due(start + 39U, 200U, 0xFFFFFFFFU));
  assert(!radio_turn_beacon_due(start + 40U, 200U, 0xFFFFFFFFU));
  assert(!radio_turn_beacon_due(start + 5U, 200U, (uint32_t)(start / 200U)));
  assert(radio_turn_beacon_due(start + 200U, 200U, (uint32_t)(start / 200U)));
  /* Locked only with network time and an error bound of at most 4 ms. */
  assert(radio_turn_grid_locked(1U, 1U, 4000U));
  assert(!radio_turn_grid_locked(1U, 1U, 4001U));
  assert(!radio_turn_grid_locked(1U, 1U, 0xFFFFFFFFU));
  assert(!radio_turn_grid_locked(0U, 1U, 0U));
  assert(!radio_turn_grid_locked(1U, 0U, 0U));
  return 0;
}
''')

    def test_telemetry_refreshes_the_grid_every_pass_and_queues_beacons(self):
        source = (ROOT / 'Core/Src/telemetry.c').read_text()
        poll = block(source, 'static SedsResult telemetry_poll_timesync_locked(void) {', '\n}\n')
        self.assertIn('telemetry_service_turn_grid_locked(g_router.r);', poll)
        service = block(source, 'static void telemetry_service_turn_grid_locked(', '\n}\n')
        for needle in ('seds_router_get_network_time_ms(router, &net_ms)',
                       'seds_router_get_timesync_status(router, &ts)',
                       'radio_uart_set_turn_grid(locked,',
                       'radio_uart_queue_command_frame(beacon, RADIO_TURN_BEACON_LEN) == HAL_OK',
                       'flight_state_cache_value()'):
            self.assertIn(needle, service)
        # Refreshed before the early return, so an unlock also reaches the radio.
        self.assertLess(service.index('radio_uart_set_turn_grid'), service.index('if (!locked'))
        radio = (ROOT / 'Core/Src/radio.c').read_text()
        queue = block(radio, 'HAL_StatusTypeDef radio_uart_queue_command_frame(', '\n}\n')
        self.assertIn('RADIO_UART_COMMAND_SYNC_0', queue)
        self.assertIn('RADIO_UART_TX_CONTROL_RESERVE_SLOTS', queue, 'never takes the control reserve')
        self.assertIn('g_radio_modem_hold', queue, 'no beacons pile up during the modem check')


class CanDuplicateFilter(unittest.TestCase):
    def test_first_copy_always_goes_and_copies_are_dropped_within_the_window(self):
        run_c(r'''
#include <assert.h>
#include <string.h>
#include "radio_turn_grid.h"
static radio_can_dedupe_t c;
static void frame(uint8_t *f, uint8_t tag) {
  memset(f, tag, 40); f[37] = 0x11; f[38] = 0x22; f[39] = (uint8_t)(tag ^ 0x5A);
}
int main(void) {
  uint8_t a[40], b[40];
  frame(a, 1); frame(b, 2);
  const uint32_t ka = radio_can_dedupe_key(7U, a, 40U);
  /* First copy: not seen; it is recorded only once it was queued. */
  assert(!radio_can_dedupe_seen(&c, ka, 1000U));
  radio_can_dedupe_note(&c, ka, 1000U);
  /* Copies (GS slot 0 every turn, the RRLS's slot 1) within the window. */
  assert(radio_can_dedupe_seen(&c, ka, 1200U));
  assert(radio_can_dedupe_seen(&c, radio_can_dedupe_key(7U, a, 40U), 1999U));
  /* A different packet, type or length is never a copy. */
  assert(!radio_can_dedupe_seen(&c, radio_can_dedupe_key(7U, b, 40U), 1200U));
  assert(!radio_can_dedupe_seen(&c, radio_can_dedupe_key(8U, a, 40U), 1200U));
  assert(!radio_can_dedupe_seen(&c, radio_can_dedupe_key(7U, a, 39U), 1200U));
  /* After the window one copy goes again (a lost end-to-end ACK is answered). */
  assert(!radio_can_dedupe_seen(&c, ka, 2000U));
  radio_can_dedupe_note(&c, ka, 2000U);
  assert(radio_can_dedupe_seen(&c, ka, 2100U));
  /* Eviction: 8 newer packets push the oldest out (it then goes once). */
  for (uint8_t i = 0; i < RADIO_CAN_DEDUPE_ENTRIES; ++i) {
    uint8_t x[40]; frame(x, (uint8_t)(10 + i));
    radio_can_dedupe_note(&c, radio_can_dedupe_key(7U, x, 40U), 2100U);
  }
  assert(!radio_can_dedupe_seen(&c, ka, 2150U));
  /* Clock wraparound inside the window. */
  const uint32_t kb = radio_can_dedupe_key(9U, b, 40U);
  radio_can_dedupe_note(&c, kb, 0xFFFFFF00U);
  assert(radio_can_dedupe_seen(&c, kb, 0x00000100U));
  /* Not filtered (key 0): other types, or too short to carry a CRC. */
  assert(radio_can_dedupe_key(7U, a, 4U) == 0U);
  radio_can_dedupe_note(&c, 0U, 3000U);
  assert(!radio_can_dedupe_seen(&c, 0U, 3001U));
  return 0;
}
''')

    def test_radio_ingress_filters_only_abort_flight_state_and_commands(self):
        source = (ROOT / 'Core/Src/telemetry.c').read_text()
        rx = block(source, 'static void telemetry_radio_rx_locked(', '\n}\n')
        # Filtered before the router sees the copy.
        self.assertLess(rx.index('telemetry_radio_copy_dropped(data, len)'),
                        rx.index('seds_router_receive_packed_from_side_at'))
        helper = block(source, 'static uint8_t telemetry_radio_copy_dropped(', '\n}\n')
        self.assertIn('telemetry_radio_copy_type(ty)', helper)
        self.assertIn('radio_can_dedupe_note(&g_radio_copies, key, now);', helper)
        # Never on CAN egress: the router's own CAN retransmissions are byte-identical.
        send = block(source, 'static SedsResult tx_send_with_priority(const uint8_t *bytes, size_t len,\n'
                     '                                        uint8_t priority, void *user) {', '\n}\n')
        self.assertNotIn('dedupe', send)
        types = block(source, 'static uint8_t telemetry_radio_copy_type(', '\n}\n')
        for ty in ('SEDS_DT_ABORT', 'SEDS_DT_FLIGHT_STATE', 'SEDS_DT_VALVE_COMMAND',
                   'SEDS_DT_FLIGHT_COMMAND', 'SEDS_DT_ACTUATOR_COMMAND'):
            self.assertIn(ty, types)
        self.assertNotIn('BOARD_RECOVERY_REQUEST', types)


if __name__ == '__main__':
    unittest.main()
