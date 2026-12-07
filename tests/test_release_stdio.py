import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "Core" / "Src"
BARE_PRINTF = re.compile(r"(?<![\w.])printf\s*\(")


class ReleaseStdioTests(unittest.TestCase):
    """Release images keep newlib stdio out: their _write discards stdout."""

    def test_release_write_discards_stdout(self):
        main = (SRC / "main.c").read_text(encoding="utf-8")
        release = main.split("#else", main.count("#else"))[-1]
        self.assertIn("int _write(int file, char *ptr, int len)", release)
        self.assertIn("return len;", release)

    def test_rf_printf_compiles_out_only_without_usb_console(self):
        header = (ROOT / "Core" / "Inc" / "rf_stdio.h").read_text(encoding="utf-8")
        self.assertIn(
            "#if defined(RF_USB_DEBUG_ENABLED) && !RF_USB_DEBUG_ENABLED", header)
        self.assertIn("#define rf_printf(...) ((void)printf(__VA_ARGS__))", header)
        self.assertIn("format(printf, 1, 2)", header)

    def test_release_reachable_prints_use_rf_printf(self):
        for name in ("telemetry.c", "telemetry_hooks.c"):
            source = (SRC / name).read_text(encoding="utf-8")
            self.assertIn('#include "rf_stdio.h"', source, name)
            self.assertIsNone(BARE_PRINTF.search(source), name)

    def test_tlsf_diagnostics_compile_out_in_release(self):
        tlsf = (ROOT / "third_party" / "tlsf" / "tlsf.c").read_text(encoding="utf-8")
        self.assertIn("#define tlsf_printf(...) ((void)0)", tlsf)
        self.assertIsNone(BARE_PRINTF.search(tlsf.split("#define tlsf_printf printf", 1)[1]))

    def test_can_rx_byte_dump_only_runs_for_can_debug(self):
        can = (SRC / "can_bus.c").read_text(encoding="utf-8")
        self.assertRegex(can, r"if \(CAN_BUS_DEBUG\)\s*\n\s*can_bus_dbg_dump_bytes\(f\.data, f\.len\);")


if __name__ == "__main__":
    unittest.main()
