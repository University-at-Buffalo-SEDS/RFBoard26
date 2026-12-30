"""The safety types are declared urgent through CoreLib SAFETY, and a refusal
keeps the board running (PowerBoard26's policy).

The actual k_telemetry_safety table and telemetry_declare_safety_locked()
from Core/Src/telemetry.c run with CoreLib's safety.c against the real host
SDK and the board's schema. SEDSnet's urgent-table call goes through a
recorder that can refuse: a refusal is a failed service (SEDS_ERR), a later
call declares exactly ABORT then FLIGHT_COMMAND, as the two
seds_dtype_set_scheduling_class() lines did. The service plumbing (fault bit
0x10, BOARD_HEALTH word 6 bit 20, the 5 s retry with the relay kept up) is
tests/test_router_lifecycle.py case 10; the checks below pin the order and
the bit.
"""
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest
from corelib_src import corelib_include, corelib_src
from native_sdk import prepare_native_sdk
from router_lifecycle_fixture import function

ROOT = Path(__file__).resolve().parents[1]

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "sedsnet_config.h"
#include "seds/corelib.h"
#undef seds_dtype_set_scheduling_class
bool seds_dtype_set_scheduling_class(uint32_t ty, int8_t scheduling_class);
static unsigned refuse, calls;
static uint32_t declared[8];
bool recorded_set_class(uint32_t ty, int8_t cls) {
  assert(cls == -1);
  if (refuse) return false;
  declared[calls++ % 8U] = ty;
  return seds_dtype_set_scheduling_class(ty, cls);
}
@@BLOCK@@
int main(int argc, char **argv) {
  assert(argc == 2);
  assert(seds_schema_register_json_file(argv[1], strlen(argv[1])) == SEDS_OK);
  SedsRouter *router = (SedsRouter *)&calls; /* not used by the declaration */
  /* Refused: a failed service, nothing declared, the type it stopped at named. */
  refuse = 1;
  assert(telemetry_declare_safety_locked(router) == SEDS_ERR);
  assert(calls == 0 && !seds_core_safety_declared());
  assert(seds_core_safety_failed_type() == (uint32_t)SEDS_DT_ABORT);
  /* The retry succeeds: exactly ABORT then FLIGHT_COMMAND. */
  refuse = 0;
  assert(telemetry_declare_safety_locked(router) == SEDS_OK && seds_core_safety_declared());
  assert(calls == 2 && declared[0] == (uint32_t)SEDS_DT_ABORT &&
         declared[1] == (uint32_t)SEDS_DT_FLIGHT_COMMAND);
  /* Declaring again is harmless. */
  assert(telemetry_declare_safety_locked(router) == SEDS_OK && calls == 4);
  printf("PASS safety declared=%u refusal is a failed service\n", calls);
  return 0;
}
'''


class CorelibSafetyTests(unittest.TestCase):
    def test_refusal_is_a_failed_service_and_retry_declares_the_two_types(self):
        sdk = prepare_native_sdk(ROOT)
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        start = telemetry.index('SEDS_CORE_SAFETY_TABLE(k_telemetry_safety')
        end = telemetry.index('#endif', start)
        block = telemetry[start:end]
        with tempfile.TemporaryDirectory(prefix='corelib-safety-') as tmp:
            path = Path(tmp)
            (path / 'harness.c').write_text(HARNESS.replace('@@BLOCK@@', block))
            exe = path / 'safety'
            command = ['cc', '-std=c11', '-D_XOPEN_SOURCE=700', '-DTELEMETRY_ENABLED=1', '-Wall', '-Wextra',
                       '-Werror', '-g', '-fsanitize=address,undefined', '-DSEDS_CORE_FAIL_REPORT=0',
                       '-Dseds_dtype_set_scheduling_class=recorded_set_class',
                       '-I' + str(ROOT / 'Core/Inc'), '-I' + str(corelib_include()),
                       '-I' + str(Path(sdk['header']).parent),
                       str(path / 'harness.c'), str(corelib_src('safety.c')), str(corelib_src('report.c')),
                       sdk['archive'], '-lpthread', '-lm']
            if sys.platform.startswith('linux'):
                command.append('-ldl')
            subprocess.run(command + ['-o', str(exe)], check=True)
            result = subprocess.run([str(exe), str(ROOT / 'config/sedsnet.json')], capture_output=True, timeout=60)
        out = result.stdout.decode(errors='replace')
        self.assertEqual(result.returncode, 0, out + result.stderr.decode(errors='replace'))
        self.assertIn('PASS safety declared=4', out)

    def test_declaration_is_service_0x10_and_runs_before_time_sync(self):
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        self.assertNotIn('seds_dtype_set_scheduling_class', telemetry)
        self.assertEqual(re.findall(r'SEDS_CORE_SAFETY_TABLE\(k_telemetry_safety, ([^)]*)\)', telemetry),
                         ['SEDS_DT_ABORT, SEDS_DT_FLIGHT_COMMAND'])
        self.assertRegex(telemetry, r'(?m)^#define TELEMETRY_SERVICE_SAFETY 0x10U$')
        self.assertRegex(telemetry, r'(?m)^#define TELEMETRY_SERVICE_ALL 0x1FU$')
        start = function(telemetry, 'telemetry_start_services_locked')
        # Before the service table, whose entry 0 is time sync.
        self.assertLess(start.index('telemetry_declare_safety_locked(r)'),
                        start.index('for (uint32_t i = 0U; i < 4U; i++)'))
        self.assertIn('failed |= TELEMETRY_SERVICE_SAFETY;', start)
        configure = function(telemetry, 'telemetry_configure_timesync_locked')
        self.assertNotIn('safety', configure)
        # Retried with the other failed services on their 5 s deadline.
        retry = function(telemetry, 'telemetry_retry_services_locked')
        self.assertIn('telemetry_start_services_locked(g_router.r, g_telemetry_service_faults)', retry)

    def test_board_health_reports_the_fault_in_word_6_bit_20(self):
        health = (ROOT / 'Core/Src/board_health.c').read_text()
        self.assertIn('((g_telemetry_service_faults & 0xFFU) << 16U)', health)
        self.assertEqual(0x10 << 16, 1 << 20)


if __name__ == '__main__':
    unittest.main()
