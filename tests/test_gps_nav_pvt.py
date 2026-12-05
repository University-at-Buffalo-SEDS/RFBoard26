"""NEO-M9N UBX NAV-PVT reading (Core/Src/neom9n.c) on the host.

The real driver is compiled against stub HAL headers; a fake SPI feeds it the
receiver's byte stream. Covers the NAV-PVT fields packed into GPS_DATA, the
checksum, skipping other UBX frames, fixes that are not usable, NMEA ignored
while NAV-PVT flows, and the NMEA fallback's unknown accuracies.
"""
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

HAL = r'''
#pragma once
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef struct { int unused; } SPI_HandleTypeDef;
typedef struct { int unused; } GPIO_TypeDef;
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx, uint16_t n, uint32_t t);
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, int state);
'''
MAIN = r'''
#pragma once
#include "stm32g4xx_hal.h"
extern GPIO_TypeDef gps_cs_port;
#define GPS_CS_Pin 1U
#define GPS_CS_GPIO_Port (&gps_cs_port)
'''

DRIVER = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "neom9n.h"
GPIO_TypeDef gps_cs_port;
static uint8_t stream[4096]; static size_t len, pos; static uint32_t tick = 1000;
uint32_t HAL_GetTick(void) { return tick; }
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, int s) { (void)p; (void)pin; (void)s; }
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx, uint16_t n, uint32_t t) {
  (void)h; (void)tx; (void)t;
  for (uint16_t i = 0; i < n; ++i) rx[i] = pos < len ? stream[pos++] : 0xFF;
  return HAL_OK;
}
static void feed(const uint8_t *b, size_t n) { memcpy(stream, b, n); len = n; pos = 0; }
#define NEAR(a, b) assert(fabsf((a) - (b)) < 1e-3f)
int main(void) {
  NEOM9N_t g; SPI_HandleTypeDef spi; gps_init(&g, &spi);
  float d[GPS_NAV_COUNT]; (void)d;
  /* FRAMES */
  return 0;
}
'''


def ubx(cls, mid, payload):
    body = bytes([cls, mid]) + struct.pack('<H', len(payload)) + payload
    a = b = 0
    for x in body:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return b'\xb5\x62' + body + bytes([a, b])


def nav_pvt(fix_type=3, fix_ok=True, valid=0x07, lat=42.9634, lon=-78.7421, h_msl=210.5,
            h_acc=1.8, v_acc=3.1, vel=(1.25, -0.5, -120.25), s_acc=0.35, num_sv=17,
            itow=345678250, date=(2026, 12, 5, 14, 3, 7)):
    p = bytearray(92)
    struct.pack_into('<I', p, 0, itow)
    struct.pack_into('<HBBBBB', p, 4, *date)
    p[11] = valid
    p[20] = fix_type
    p[21] = 0x01 if fix_ok else 0x00
    p[23] = num_sv
    struct.pack_into('<ii', p, 24, round(lon * 1e7), round(lat * 1e7))
    struct.pack_into('<ii', p, 32, round(h_msl * 1000) + 34000, round(h_msl * 1000))
    struct.pack_into('<II', p, 40, round(h_acc * 1000), round(v_acc * 1000))
    struct.pack_into('<iii', p, 48, *(round(v * 1000) for v in vel))
    struct.pack_into('<I', p, 68, round(s_acc * 1000))
    return ubx(0x01, 0x07, bytes(p))


def c_bytes(name, data):
    return f'static const uint8_t {name}[] = {{{", ".join(str(x) for x in data)}}};\n'


class GpsNavPvtTests(unittest.TestCase):
    def run_driver(self, frames, body):
        with tempfile.TemporaryDirectory() as temp:
            t = Path(temp)
            (t / 'stm32g4xx_hal.h').write_text(HAL)
            (t / 'stm32g4xx_hal_def.h').write_text('#pragma once\n')
            (t / 'stm32g4xx_hal_spi.h').write_text('#pragma once\n')
            (t / 'main.h').write_text(MAIN)
            decls = ''.join(c_bytes(n, d) for n, d in frames.items())
            (t / 'test.c').write_text(DRIVER.replace('int main(void) {', decls + 'int main(void) {')
                                      .replace('  /* FRAMES */', body))
            # Copies beside the stubs, so the driver's own "main.h" is the stub.
            for name in ('Core/Inc/neom9n.h', 'Core/Inc/gps_time.h', 'Core/Src/neom9n.c', 'Core/Src/gps_time.c'):
                (t / Path(name).name).write_text((ROOT / name).read_text())
            exe = t / 'test'
            subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                            '-I', str(t), str(t / 'test.c'), str(t / 'neom9n.c'), str(t / 'gps_time.c'),
                            '-lm', '-o', str(exe)], check=True)
            subprocess.run([str(exe)], check=True)

    def test_nav_pvt_fills_every_gps_data_field(self):
        self.run_driver({'pvt': nav_pvt()}, r'''
  feed(pvt, sizeof pvt);
  assert(receive_nmea(&g, 5, 50) == NEOM9N_OK);
  assert(g.valid_fix && g.new_fix && g.fix_type == 3 && gps_has_fix(&g));
  pack_gps_data(&g, d);
  NEAR(d[0], 42.9634f); NEAR(d[1], -78.7421f); NEAR(d[2], 210.5f);
  NEAR(d[3], 1.25f); NEAR(d[4], -0.5f); NEAR(d[5], -120.25f);
  NEAR(d[6], 1.8f); NEAR(d[7], 3.1f); NEAR(d[8], 0.35f);
  assert(d[9] == 3.0f && d[10] == 17.0f);
  /* Date and time: two-digit year, milliseconds from iTOW. */
  assert(gps_datetime_valid(&g));
  assert(g.year == 26 && g.month == 12 && g.day == 5);
  assert(g.hours == 14 && g.minutes == 3 && g.seconds == 7 && g.milliseconds == 250);
''')

    def test_bad_checksum_and_other_frames_are_not_applied(self):
        bad = bytearray(nav_pvt())
        bad[-1] ^= 0x55
        ack = ubx(0x05, 0x01, bytes([0x06, 0x8A]))
        self.run_driver({'bad': bytes(bad), 'mixed': ack + nav_pvt(lat=10.0)}, r'''
  feed(bad, sizeof bad);
  assert(receive_nmea(&g, 5, 50) == NEOM9N_PARSE_ERR);
  assert(!g.valid_fix && !g.new_fix && !g.pvt_seen);
  /* An ACK is skipped whole; the NAV-PVT after it is read. */
  feed(mixed, sizeof mixed);
  assert(receive_nmea(&g, 5, 50) == NEOM9N_PARSE_ERR);
  assert(receive_nmea(&g, 5, 50) == NEOM9N_OK);
  NEAR(g.lat, 10.0f);
''')

    def test_fixes_that_are_not_usable(self):
        self.run_driver({'nofixok': nav_pvt(fix_ok=False), 'timeonly': nav_pvt(fix_type=5),
                         'nodate': nav_pvt(valid=0x00), 'twod': nav_pvt(fix_type=2)}, r'''
  feed(nofixok, sizeof nofixok);
  assert(receive_nmea(&g, 5, 50) == NEOM9N_OK);
  assert(!g.valid_fix && !g.new_fix && g.fix_type == 0 && g.num_satellites == 17);
  feed(timeonly, sizeof timeonly);
  assert(receive_nmea(&g, 5, 50) == NEOM9N_OK && !g.valid_fix && g.fix_type == 0);
  /* A fix without a valid date: position yes, network time no. */
  feed(nodate, sizeof nodate);
  assert(receive_nmea(&g, 5, 50) == NEOM9N_OK && g.valid_fix && !gps_datetime_valid(&g));
  /* 2D: published, labelled 2 so consumers can refuse its altitude. */
  feed(twod, sizeof twod);
  assert(receive_nmea(&g, 5, 50) == NEOM9N_OK && g.valid_fix && g.fix_type == 2);
''')

    def test_nmea_ignored_while_pvt_flows_and_fallback_marks_unknowns(self):
        gga = b'$GPGGA,140307.00,4000.0000,N,07000.0000,W,1,08,0.9,99.0,M,0.0,M,,*00\r\n'
        self.run_driver({'pvt': nav_pvt(), 'gga': gga}, r'''
  feed(pvt, sizeof pvt);
  assert(receive_nmea(&g, 5, 50) == NEOM9N_OK);
  g.new_fix = false;
  /* A GGA while NAV-PVT is fresh changes nothing. */
  feed(gga, sizeof gga);
  assert(receive_nmea(&g, 5, 50) == NEOM9N_OK);
  NEAR(g.lat, 42.9634f); assert(!g.new_fix);
  /* NAV-PVT stops: the GGA is applied, with unknown velocity and accuracy. */
  tick += GPS_PVT_FRESH_MS + 1U;
  feed(gga, sizeof gga);
  assert(receive_nmea(&g, 5, 50) == NEOM9N_OK);
  NEAR(g.lat, 40.0f); NEAR(g.altitude_msl, 99.0f); assert(g.new_fix);
  pack_gps_data(&g, d);
  assert(d[3] == 0.0f && d[4] == 0.0f && d[5] == 0.0f);
  assert(d[6] == -1.0f && d[7] == -1.0f && d[8] == -1.0f);
  assert(d[9] == 3.0f && d[10] == 8.0f);
''')


if __name__ == '__main__':
    unittest.main()
