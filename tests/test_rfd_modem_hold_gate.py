"""When the startup RFD modem check may take the radio: only at boot.

The check holds the radio (no TX, RX ignored) for 3 to 14 s. Run from the
first applied station FLIGHT_STATE it could still start right after an
operator Abort: in G-hitl (cohortG, RF 0090d41) the Abort left at 40.25 s,
RF entered command mode at 41.33 s, before it heard the Aborted
FLIGHT_STATE, and resumed data only at 48.51 s. It now runs once at boot,
before CAN and the router start, so no station traffic can be missed and no
receipt stranded. Earlier, from the station's first write:

The check holds the radio (no TX, RX ignored) for 3 to 14 s. In the faithful
sim (radio-tx-storm run fix5-rfprobe-a2) RF's last SEDSnet frame left at
27.738 s, the station's FLIGHT_STATE=1 write arrived at 27.752 s, and the
next telemetry pass took the hold: "+++" at 29.03 s, AT..ATZ to 30.75 s,
"+++" again at 36.06 s for the post-save verify. The write's ReliableAck
never left RF and every station retry met a deaf radio.

These tests compile the real port (rfd_modem_port.c with rfd_modem.c) and
the real radio hold admission against stubs. The port's call to
rfd_modem_run is redirected to the harness stub at compile time (a -D macro
on rfd_modem_port.c alone), not with GNU ld --wrap, so the harness links
with any linker (GNU ld, lld, Apple ld64).
"""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

STUBS = {
    "tx_api.h": "#pragma once\ntypedef unsigned long ULONG;\nULONG tx_time_get(void);\n"
                "#define TX_TIMER_TICKS_PER_SECOND 1000U\n",
    "radio.h": "#pragma once\n#include <stddef.h>\n#include <stdint.h>\n"
               "uint8_t radio_uart_set_modem_hold(uint8_t on);\n"
               "int radio_uart_modem_write(const uint8_t *bytes, size_t len);\n"
               "int radio_uart_modem_read(uint8_t *buf, size_t cap);\n",
    "persistent_store.h": "#pragma once\n#include <stddef.h>\n#include <stdint.h>\n"
                          "typedef int launchcore_persist_status_t;\n"
                          "#define LAUNCHCORE_PERSIST_OK 0\n#define LAUNCHCORE_PERSIST_NOT_FOUND 1\n"
                          "launchcore_persist_status_t persistent_store_get(uint32_t,void*,size_t*);\n"
                          "launchcore_persist_status_t persistent_store_set(uint32_t,const void*,size_t);\n",
    "board_config.h": "#pragma once\n#define BOARD_SLOT_A_BASE 0x08004000u\n",
    "launchcore/image.h": "#pragma once\n#include <stdint.h>\n"
                          "typedef struct { uint32_t magic, sizes, image_size, image_crc32; }"
                          " launchcore_image_header_t;\n",
}

PORT_HARNESS = r'''
#include "rfd_modem.h"
#include "rfd_modem_port.h"
#include "persistent_store.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
volatile uint32_t g_flight_state_cache_updates, g_radio_rx_frames_ok;
extern volatile uint32_t g_rfd_modem_status[3];
static uint32_t image_id = 1U;
uint32_t rfd_modem_port_image_id(void) { return image_id; }
/* Older ports had no boot entry: the reproduction case still links. */
__attribute__((weak)) void rfd_modem_port_boot(void (*service)(void));
static unsigned long tick;
static int has_value, holding, holds, runs, sets, have_marker;
static uint8_t value;
static uint32_t marker;
static uint8_t outcome = RFD_OUT_APPLIED, flags;
unsigned long tx_time_get(void) { return tick; }
bool flight_state_cache_has_value(void) { return has_value; }
uint8_t flight_state_cache_value(void) { return value; }
uint8_t radio_uart_set_modem_hold(uint8_t on) { holding = on; holds += on; return 1U; }
int radio_uart_modem_write(const uint8_t *b, size_t n) { (void)b; (void)n; return -1; }
int radio_uart_modem_read(uint8_t *b, size_t n) { (void)b; (void)n; return -1; }
int persistent_store_get(uint32_t key, void *v, size_t *n) {
  assert(key == 0x56444652u && *n == 4U);
  if (!have_marker) return LAUNCHCORE_PERSIST_NOT_FOUND;
  memcpy(v, &marker, 4U); return LAUNCHCORE_PERSIST_OK;
}
int persistent_store_set(uint32_t key, const void *v, size_t n) {
  assert(key == 0x56444652u && n == 4U && !holding);
  memcpy(&marker, v, 4U); have_marker = 1; ++sets; return LAUNCHCORE_PERSIST_OK;
}
/* rfd_modem_port.c is built with -Drfd_modem_run=rfd_modem_run_stub. */
void rfd_modem_run_stub(const rfd_io_t *io, const rfd_plan_t *plan, rfd_mode_t mode,
                          const rfd_timing_t *t, rfd_gate_fn gate, void *ctx, bool save,
                          rfd_report_t *out) {
  (void)io; (void)plan; (void)t; (void)save;
  assert(holding && gate(ctx));
  ++runs; tick += 3300U; rfd_report_skipped(out, mode, 0U); out->outcome = outcome; out->flags = flags;
}
static void service(void) { ++tick; }
static void boot(void) { if (rfd_modem_port_boot) rfd_modem_port_boot(service); }
static void poll_for(unsigned long ms) {
  for (unsigned long end = tick + ms; tick < end; tick += 5U) rfd_modem_port_poll(service);
}
static void station_write(uint8_t state) { has_value = 1; value = state; ++g_flight_state_cache_updates; }

int main(int argc, char **argv) {
  assert(argc == 2 || argc == 3);
  if (argc == 3) image_id = (uint32_t)strtoul(argv[2], NULL, 10);
  if (!strcmp(argv[1], "policy")) {
    /* RF application policy (moved out of the driver): the gate admits
     * Startup and Idle only (never PreFill, FillTest, Aborted), and the
     * BOARD_HEALTH words 13, 15 and 22 pack the report. */
    for (unsigned s = 0; s <= 255U; s++) assert(rfd_flight_state_safe((uint8_t)s) == (s <= 1U));
    rfd_report_t r;
    uint32_t w[3];
    rfd_report_skipped(&r, RFD_MODE_FIX, RFD_FLAG_SAVED | RFD_FLAG_REBOOTED | RFD_FLAG_RESUMED);
    r.outcome = RFD_OUT_APPLIED; r.map_source = RFD_MAP_ATI5;
    const int32_t seen[7] = {64, 3968, 10, 10, 50, 32768, 0};
    memcpy(r.observed, seen, sizeof(seen));
    rfd_status_words(&r, false, w);
    assert((w[0] & 0xFU) == 1U && ((w[0] >> 4) & 0xFU) == RFD_OUT_APPLIED);
    assert(((w[0] >> 8) & 3U) == RFD_MAP_ATI5 && ((w[0] >> 10) & 3U) == RFD_MODE_FIX);
    assert(((w[0] >> 12) & 1U) == 0U && ((w[0] >> 13) & 3U) == 0U);
    assert(((w[0] >> 16) & 0xFFU) == (RFD_FLAG_SAVED | RFD_FLAG_REBOOTED | RFD_FLAG_RESUMED));
    assert((w[0] >> 24) == 10U);
    assert(w[1] == (3968U | (50U << 16)) && w[2] == (32768U | (64U << 16) | (10U << 24)));
    const int32_t big[7] = {300, 70000, 255, 254, 65535, 65534, 5};
    memcpy(r.observed, big, sizeof(big));       /* "254 or more", RTSCTS 2+ */
    rfd_status_words(&r, false, w);
    assert((w[0] >> 24) == 0xFEU && ((w[0] >> 13) & 3U) == 2U);
    assert(w[1] == (0xFFFEU | (0xFFFEU << 16)) && w[2] == (0xFFFEU | (0xFEU << 16) | (0xFEU << 24)));
    rfd_report_skipped(&r, RFD_MODE_SKIP, RFD_FLAG_GATE_SKIPPED);
    rfd_status_words(&r, true, w);
    assert(w[0] == (1U | (2U << 8) | (3U << 13) | (1U << 12) |
                    ((uint32_t)RFD_FLAG_GATE_SKIPPED << 16) | (0xFFU << 24)));
    assert(w[1] == 0xFFFFFFFFU && w[2] == 0xFFFFFFFFU);
    puts("rfd port policy passed");
    return 0;
  }
  tick = 1000U;
  unsigned long boot_marker = 0;                 /* "<n>" or "p<n>": boot with this marker */
  const int marked = sscanf(argv[1] + (argv[1][0] == 'p'), "%lu", &boot_marker) == 1;
  if (marked) { have_marker = 1; marker = (uint32_t)boot_marker; }
  if (!strcmp(argv[1], "restored_idle")) { has_value = 1; value = 1; }
  if (!strcmp(argv[1], "restored_prefill")) { has_value = 1; value = 2; }
  if (!strcmp(argv[1], "restored_aborted")) { has_value = 1; value = 15; }
  if (!strcmp(argv[1], "mismatch")) { outcome = RFD_OUT_MISMATCH; flags = RFD_FLAG_ATTENTION; }
  if (!strcmp(argv[1], "attention")) { outcome = RFD_OUT_MATCHED; flags = RFD_FLAG_ATTENTION | RFD_FLAG_FORWARDING; }
  boot();
  const int at_boot = holds;
  if (!strcmp(argv[1], "abort_after_idle")) {
    /* G-hitl: the station wrote Idle, the operator's Abort followed 3.1 s
     * later; RF must never be deaf to it. No hold may follow the boot. */
    poll_for(2000U); station_write(1); poll_for(3100U); station_write(15);
    poll_for(60000U); station_write(0); poll_for(60000U);
    if (holds != at_boot) return 3;
    assert(at_boot == 1 && runs == 1);           /* the check ran at boot instead */
  } else if (!strcmp(argv[1], "fresh") || !strcmp(argv[1], "restored_idle")) {
    assert(at_boot == 1 && runs == 1 && !holding && sets == 1);
    poll_for(120000U); assert(holds == 1);
  } else if (!strcmp(argv[1], "restored_prefill") || !strcmp(argv[1], "restored_aborted")) {
    /* A restored phase past Idle (a reboot in a test or in flight) never
     * holds the radio; the check waits for a later boot. */
    assert(at_boot == 0 && runs == 0 && sets == 0);
    assert(((g_rfd_modem_status[0] >> 16) & 0xFFU) & RFD_FLAG_GATE_SKIPPED);
    station_write(1); poll_for(120000U); assert(holds == 0);
  } else if (!strcmp(argv[1], "marker_skip")) {
    assert(sets == 1); printf("%u\n", (unsigned)marker); return 0;
  } else if (argv[1][0] == 'p') {
    /* Verified earlier, but no radio frame within the probation: forget the
     * marker (the modem may be swapped or reset) so the NEXT boot checks;
     * never hold the radio at runtime. */
    assert(at_boot == 0);
    poll_for(59000U); assert(sets == 0);
    poll_for(1100U); assert(sets == 1 && marker == 0U && holds == 0);
    station_write(1); poll_for(60000U); assert(holds == 0);
  } else if (!strcmp(argv[1], "mismatch") || !strcmp(argv[1], "attention")) {
    assert(at_boot == 1 && runs == 1 && sets == 0);  /* unverified: not remembered */
  } else {
    assert(marked);
    /* A verified boot of the same image never holds the radio. */
    if (holds != 0 || runs != 0) return 3;
    poll_for(10000U); g_radio_rx_frames_ok = 1U; poll_for(120000U);
    if (holds != 0 || sets != 0) return 3;
    assert(((g_rfd_modem_status[0] >> 16) & 0xFFU) == RFD_FLAG_VERIFIED);
    return 0;
  }
  printf("rfd port %s passed\n", argv[1]);
  return 0;
}
'''

HOLD_HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
static int uart; static int *g_huart = &uart;
static volatile uint8_t g_tx_dma_busy, g_radio_modem_hold, g_partial_frame_waiting;
static volatile uint32_t g_tx_count, g_frame_len;
static int cleared;
static void radio_rx_ring_clear(void) { ++cleared; }
@HOLD@
int main(void) {
  g_tx_count = 1U;               /* a queued ReliableAck */
  assert(radio_uart_set_modem_hold(1U) == 0U && !g_radio_modem_hold && !cleared);
  g_tx_count = 0U; g_tx_dma_busy = 1U;
  assert(radio_uart_set_modem_hold(1U) == 0U && !g_radio_modem_hold);
  g_tx_dma_busy = 0U;
  assert(radio_uart_set_modem_hold(1U) == 1U && g_radio_modem_hold);
  g_tx_count = 3U;               /* releasing is always allowed */
  assert(radio_uart_set_modem_hold(0U) == 1U && !g_radio_modem_hold);
  puts("hold admission passed");
  return 0;
}
'''


class RfdModemHoldGateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="rfd-hold-gate-")
        root = Path(cls.temp.name)
        for name, text in STUBS.items():
            (root / name).parent.mkdir(exist_ok=True)
            (root / name).write_text(text)
        (root / "harness.c").write_text(PORT_HARNESS)
        cls.port = root / "port"
        # -Wno-attributes: clang (Apple's too) does not know GCC's
        # externally_visible on the ELF-exported status words.
        flags = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                 "-Wno-attributes", "-fsanitize=address,undefined", "-DRFD_MODEM_CHECK_MODE=2",
                 "-I", str(root), "-I", str(ROOT / "Core/Inc")]
        # Only the port's translation unit sees the redirect; rfd_modem.c keeps
        # the real rfd_modem_run (linked, never called by the port).
        port_obj = root / "rfd_modem_port.o"
        subprocess.run(["cc", *flags, "-Drfd_modem_run=rfd_modem_run_stub", "-c",
                        str(ROOT / "Core/Src/rfd_modem_port.c"), "-o", str(port_obj)],
                       check=True)
        subprocess.run(["cc", *flags, str(port_obj), str(ROOT / "Core/Src/rfd_modem.c"),
                        str(root / "harness.c"), "-o", str(cls.port)],
                       check=True)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def run_port(self, case):
        return subprocess.run([str(self.port), case], check=True, capture_output=True,
                              text=True).stdout

    def boot(self, case, image=1, env=None):
        return subprocess.run([str(self.port), case, str(image)], capture_output=True,
                              text=True).returncode

    def test_no_hold_after_boot_even_right_after_an_abort(self):
        # G-hitl (cohortG, RF 0090d41): Abort at 40.25 s, RF entered command
        # mode at 41.33 s and resumed data only at 48.51 s.
        self.assertEqual(self.boot("abort_after_idle"), 0)

    def test_check_runs_at_boot_before_the_network_from_startup_or_idle(self):
        self.assertEqual(self.boot("fresh"), 0)
        self.assertEqual(self.boot("restored_idle"), 0)

    def test_restored_phase_past_idle_never_holds_the_radio(self):
        self.assertEqual(self.boot("restored_prefill"), 0)
        self.assertEqual(self.boot("restored_aborted"), 0)

    def test_verified_profile_skips_the_check_on_later_boots_of_the_same_image(self):
        marker = self.run_port("marker_skip").split()[0]
        self.assertEqual(self.boot(marker), 0)
        # A new firmware image, or another profile's marker, checks again.
        self.assertNotEqual(self.boot(marker, image=2), 0)
        self.assertNotEqual(self.boot(str((int(marker) + 1) % (1 << 32))), 0)

    def test_unverified_outcomes_are_not_remembered(self):
        self.assertEqual(self.boot("mismatch"), 0)
        self.assertEqual(self.boot("attention"), 0)

    def test_skipping_boot_without_a_radio_link_forgets_the_marker(self):
        marker = self.run_port("marker_skip").split()[0]
        self.assertEqual(self.boot("p" + marker), 0)

    def test_application_gate_and_status_words_live_in_the_port(self):
        self.assertIn("rfd port policy passed", self.run_port("policy"))
        # The portable driver keeps only generic hooks: no flight phases and
        # no BOARD_HEALTH layout.
        driver = ((ROOT / "Core/Src/rfd_modem.c").read_text() +
                  (ROOT / "Core/Inc/rfd_modem.h").read_text())
        for name in ("rfd_flight_state_safe", "rfd_status_words", "BOARD_HEALTH",
                     "Idle", "PreFill", "FillTest", "Aborted", "RRLS"):
            self.assertNotIn(name, driver)

    def test_radio_refuses_the_hold_while_tx_owns_frames(self):
        radio = (ROOT / "Core/Src/radio.c").read_text()
        start = radio.index("uint8_t radio_uart_set_modem_hold(uint8_t on)\n{")
        end = radio.index("\n}\n", start) + 3
        with tempfile.TemporaryDirectory() as d:
            src = Path(d) / "hold.c"
            src.write_text(HOLD_HARNESS.replace("@HOLD@", radio[start:end]))
            exe = Path(d) / "hold"
            subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                            "-Wno-unused-function", str(src), "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True, capture_output=True)


if __name__ == "__main__":
    unittest.main()
