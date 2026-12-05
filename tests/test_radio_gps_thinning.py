"""GPS_DATA is thinned on the radio only (Core/Src/radio.c radio_gps_thin).

The RF board sends GPS_DATA at the fix rate (4 Hz) for the FC over CAN; the
radio keeps the station's 1 Hz per sender. Built from the real frame parser.
"""
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def function(source, name):
    match = re.search(r'^static [^\n]*\b' + name + r'\(', source, re.M)
    start = match.start()
    end = source.index('\n}\n', start) + 3
    return source[start:end]


class RadioGpsThinningTests(unittest.TestCase):
    def test_gps_data_one_per_second_per_sender_other_types_untouched(self):
        source = (ROOT / 'Core/Src/radio.c').read_text()
        block_start = source.index('#ifndef RF_RADIO_GPS_PERIOD_MS')
        thin = source.index('radio_gps_thin(const uint8_t')
        block_end = source.rindex('\n', 0, thin) + 1
        code = r'''
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#define RADIO_UART_FRAME_SYNC_0 0xA5U
#define RADIO_UART_FRAME_SYNC_1 0x5AU
#define RADIO_UART_FRAME_HEADER_SIZE 4U
#define RADIO_UART_SCHED_FALLBACK_FLOW 0U
#define SEDS_DT_GPS_DATA 100U
#define SEDS_DT_GPS_NAV 238278026U
''' + ''.join(function(source, n) for n in (
            'radio_hash_update', 'radio_hash_finish', 'radio_hash_type_and_sender',
            'radio_read_uleb128', 'radio_uart_flow_id_from_payload')) + \
            source[block_start:block_end] + function(source, 'radio_gps_thin') + r'''
/* A canonical frame: sync, length, flags, uleb type, uleb source, payload. */
static uint16_t frame(uint8_t *f, uint32_t type, uint32_t source) {
  uint16_t n = 4; f[n++] = 0x00;
  do { uint8_t b = type & 0x7F; type >>= 7; f[n++] = b | (type ? 0x80 : 0); } while (type);
  do { uint8_t b = source & 0x7F; source >>= 7; f[n++] = b | (source ? 0x80 : 0); } while (source);
  for (int i = 0; i < 44; ++i) f[n++] = (uint8_t)i;
  f[0] = 0xA5; f[1] = 0x5A; f[2] = (uint8_t)(n - 4); f[3] = (uint8_t)((n - 4) >> 8);
  return n;
}
static uint32_t flow(const uint8_t *f, uint16_t n) {
  uint64_t t; return radio_uart_flow_id_from_payload(f + 4, n - 4U, &t);
}
int main(void) {
  uint8_t rf[64], fc[64], imu[64]; uint16_t nr = frame(rf, 100, 0x1111), nf = frame(fc, 100, 0x2222),
      ni = frame(imu, 101, 0x1111);
  unsigned rf_sent = 0, fc_sent = 0, imu_sent = 0;
  /* 10 s: RF fixes at 4 Hz, FC reports at 2 Hz, IMU at 4 Hz. */
  for (uint32_t t = 1000; t < 11000; t += 250) {
    if (!radio_gps_thin(rf, nr, flow(rf, nr), t)) ++rf_sent;
    if (t % 500 == 0 && !radio_gps_thin(fc, nf, flow(fc, nf), t)) ++fc_sent;
    if (!radio_gps_thin(imu, ni, flow(imu, ni), t)) ++imu_sent;
  }
  assert(rf_sent == 10 && fc_sent == 10 && imu_sent == 40);
  assert(g_radio_gps_thinned == 30 + 10);
  /* A side-transport frame (type not visible) is never thinned. */
  uint8_t side[8] = {0xA5, 0x5A, 4, 0, 0x60, 1, 2, 3};
  for (int i = 0; i < 5; ++i) assert(!radio_gps_thin(side, 8, 99, 20000));
  return 0;
}
'''
        with tempfile.TemporaryDirectory() as temp:
            src = Path(temp) / 'test.c'
            exe = Path(temp) / 'test'
            src.write_text(code)
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                            str(src), '-o', str(exe)], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == '__main__':
    unittest.main()
