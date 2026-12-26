"""A store word that fails the flash ECC check is damage, never a hang.

A power loss while the STM32G4 programs a 64-bit flash word can leave one whose
ECC no longer matches. Reading it sets FLASH_ECCR.ECCD and raises NMI. This
test compiles the production Bootloader/storage_internal_flash.c and the
production NMI_Handler (Core/Src/stm32g4xx_it.c) over a model of the flash ECC:

- flags that record a new error only while both are clear, write 1 to clear;
- a read buffer of one word (a word still in it is not checked again);
- an NMI taken at the load, at the next barrier, a few accesses later, only
  after the read ended, or never;
- an interrupt after each read whose code fetch the ECC corrected (ECCC).

The production persistent_store.c then boots over the LaunchCore journal on
that flash: the three states a power loss inside a write leaves, each with an
ECC double error in the word the power loss cut off, boot ready with every
committed value kept; an erased word with one programmed bit (corrected) is
removed by the repair; a double error inside committed data is refused, the
store unchanged, without a hang. NMIs that are not store faults reset the board
only while the IWDG is off (RCC_CSR.LSIRDY clear) or 30 s after the start.

It does not prove the real G4 timing, the ECC register semantics or the
ART data cache bypass; the bench checks in README.md do.
"""
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

from native_sdk import configured_dependency_source
from test_store_power_loss import BANK, BASE, BUZZ, HARNESS, STUB_MAIN, STUB_TX, WIDTH, record, store_image

ROOT = Path(__file__).resolve().parents[1]
DOUBLE, CORRECTED = 1, 2

HAL = r'''
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef struct { uint32_t TypeErase, Banks, Page, NbPages; } FLASH_EraseInitTypeDef;
typedef struct { uint32_t SR, CR, ECCR, OPTR; } FLASH_TypeDef;
typedef struct { uint32_t CSR; } RCC_TypeDef;
extern FLASH_TypeDef model_flash; extern RCC_TypeDef model_rcc;
#define FLASH (&model_flash)
#define RCC (&model_rcc)
#define FLASH_BASE 0x08000000UL
#define FLASH_PAGE_SIZE 0x800U
#define FLASH_BANK_1 1U
#define FLASH_TYPEERASE_PAGES 0U
#define FLASH_TYPEPROGRAM_DOUBLEWORD 0U
#define FLASH_FLAG_SR_ERRORS (0xC3FAUL)
#define FLASH_ECCR_ECCC (1UL << 30)
#define FLASH_ECCR_ECCD (1UL << 31)
#define RCC_CSR_LSIRDY (1UL << 1)
#define __HAL_FLASH_CLEAR_FLAG(f) (FLASH->SR &= ~(uint32_t)(f))
#define __HAL_FLASH_INSTRUCTION_CACHE_RESET() ((void)0)
#define __HAL_FLASH_DATA_CACHE_DISABLE() ((void)0)
#define __HAL_FLASH_DATA_CACHE_ENABLE() ((void)0)
static inline HAL_StatusTypeDef HAL_FLASH_Unlock(void) { return HAL_OK; }
static inline HAL_StatusTypeDef HAL_FLASH_Lock(void) { return HAL_OK; }
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *bad);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t addr, uint64_t data);
uint32_t __get_PRIMASK(void); void __disable_irq(void); void __set_PRIMASK(uint32_t m);
void __DSB(void); void __ISB(void);
uint32_t HAL_GetTick(void); void NVIC_SystemReset(void);
uint64_t model_word(uint32_t a); void model_copy(void *d, uint32_t a, uint32_t n); int model_cmp(uint32_t a, const void *d, uint32_t n);
uint32_t model_read_ECCR(void); void model_write_ECCR(uint32_t v);
void model_blink(void);
'''

# The flash: the store (one kind per 64-bit word: 1 fails the check, 2 is corrected).
MODEL = r'''
#include <setjmp.h>
#include <stdio.h>
#include "stm32g4xx_hal.h"
#include "board_config.h"
FLASH_TypeDef model_flash; RCC_TypeDef model_rcc;
jmp_buf model_end; unsigned model_nmis, model_irq_runs;
uint8_t model_cells[BOARD_PERSIST_SIZE], model_kind[BOARD_PERSIST_SIZE / 8u];
int model_nmi_mode; /* 0 at the load, 1 next barrier, 2 three accesses later, 3 never, 4 after the read */
uint32_t model_tick;
static uint32_t buffered = UINT32_MAX, irq_off; static int pending, delay;
void NMI_Handler(void);
void model_blink(void) { longjmp(model_end, 3); }
void NVIC_SystemReset(void) { longjmp(model_end, 4); }
uint32_t HAL_GetTick(void) { return model_tick; }
static void take_nmi(void) { pending = 0; ++model_nmis; NMI_Handler(); }
static void tick(void) { if (pending && model_nmi_mode == 2 && --delay == 0) take_nmi(); }
static void raise_nmi(void)
{
    if (model_nmi_mode == 0) take_nmi(); else if (model_nmi_mode != 3) { pending = 1; delay = 3; }
}
void model_reset(int mode) { model_flash.ECCR = 0; buffered = UINT32_MAX; pending = 0; model_nmi_mode = mode; model_nmis = 0; }
void __DSB(void) { if (pending && model_nmi_mode == 1) take_nmi(); tick(); }
void __ISB(void) { __DSB(); }
uint32_t __get_PRIMASK(void) { return irq_off; }
void __disable_irq(void) { irq_off = 1; }
void __set_PRIMASK(uint32_t m)
{
    if (pending) take_nmi(); /* any NMI of the read is taken before the reader goes on */
    irq_off = m;
    if (!m) { /* an interrupt runs; the ECC corrected one of its code fetches */
        if (!(model_flash.ECCR & (FLASH_ECCR_ECCC | FLASH_ECCR_ECCD))) model_flash.ECCR |= FLASH_ECCR_ECCC | 0x123u;
        ++model_irq_runs;
    }
}
uint32_t model_read_ECCR(void) { tick(); return model_flash.ECCR; }
void model_write_ECCR(uint32_t v)
{
    tick();
    model_flash.ECCR &= ~(v & (FLASH_ECCR_ECCC | FLASH_ECCR_ECCD));
    if (!(model_flash.ECCR & (FLASH_ECCR_ECCC | FLASH_ECCR_ECCD))) model_flash.ECCR = 0; /* address only with a flag */
}
static int in_store(uint32_t a) { return a >= BOARD_PERSIST_BASE && a - BOARD_PERSIST_BASE < BOARD_PERSIST_SIZE; }
uint64_t model_word(uint32_t a)
{
    assert((a & 7u) == 0u);
    if (pending) { if (model_nmi_mode == 1) take_nmi(); else tick(); }
    if (!in_store(a)) { buffered = UINT32_MAX - 1u; return UINT64_MAX; }
    const uint32_t q = (a - BOARD_PERSIST_BASE) / 8u;
    if (q != buffered) {
        buffered = q;
        const uint8_t k = model_kind[q];
        if (k && !(model_flash.ECCR & (FLASH_ECCR_ECCC | FLASH_ECCR_ECCD))) {
            model_flash.ECCR |= (k == 1 ? FLASH_ECCR_ECCD : FLASH_ECCR_ECCC) | ((a - FLASH_BASE) & 0x7FFFFu);
            if (k == 1) raise_nmi();
        }
    }
    uint64_t v; memcpy(&v, model_cells + (a - BOARD_PERSIST_BASE), 8); return v;
}
void model_copy(void *d, uint32_t a, uint32_t n)
{
    for (uint32_t o = 0; o < n;) {
        const uint32_t w = (a + o) & ~7u, skip = (a + o) - w, take = 8u - skip < n - o ? 8u - skip : n - o;
        const uint64_t v = model_word(w);
        memcpy((uint8_t *)d + o, (const uint8_t *)&v + skip, take); o += take;
    }
}
int model_cmp(uint32_t a, const void *d, uint32_t n)
{
    uint8_t back[BOARD_PERSIST_SIZE]; assert(n <= sizeof back); model_copy(back, a, n); return memcmp(back, d, n);
}
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t a, uint64_t data)
{
    (void)type;
    if (!in_store(a) || (a & 7u)) return HAL_ERROR;
    const uint32_t q = (a - BOARD_PERSIST_BASE) / 8u; uint64_t old; memcpy(&old, model_cells + q * 8u, 8);
    if (old != UINT64_MAX || model_kind[q]) return HAL_ERROR; /* PROGERR: not an erased word */
    memcpy(model_cells + q * 8u, &data, 8); return HAL_OK;
}
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *bad)
{
    *bad = 0xFFFFFFFFu;
    const uint32_t a = FLASH_BASE + e->Page * FLASH_PAGE_SIZE;
    if (!in_store(a)) return HAL_ERROR;
    memset(model_cells + (a - BOARD_PERSIST_BASE), 0xFF, FLASH_PAGE_SIZE);
    memset(model_kind + (a - BOARD_PERSIST_BASE) / 8u, 0, FLASH_PAGE_SIZE / 8u);
    buffered = UINT32_MAX; return HAL_OK;
}
'''

HANDLER_TESTS = r'''
int handler_tests(void);
int handler_tests(void)
{
    int r;
    model_reset(0);
    /* Not a store fault, IWDG off (cold start, before board_watchdog_start, --no-watchdog): reset. */
    model_rcc.CSR = 0; model_tick = 0;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 10; }
    if (r != 4) { puts("NMI before the watchdog does not reset (dead until power cycle)"); return 11; }
    /* IWDG running (also after a timed-out setup, g_watchdog_started 0), soon after the start: IWDG resets. */
    model_rcc.CSR = RCC_CSR_LSIRDY; model_tick = 29999;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 12; }
    if (r != 3) { puts("NMI right after the start with the IWDG running resets at once (fast loop)"); return 13; }
    /* Later: reset at once. */
    model_tick = 30000;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 14; }
    if (r != 4) return 15;
    puts("NMI that is not a store fault: reset while the IWDG is off or after 30 s, else IWDG PASS");
#if HAVE_ECC
    /* During a store read any double error is store damage, whatever address it reports. */
    model_rcc.CSR = 0; model_tick = 0;
    store_read = true; model_flash.ECCR = FLASH_ECCR_ECCD | 0x1234u;
    if ((r = setjmp(model_end)) == 0) {
        NMI_Handler();
        if (model_flash.ECCR & FLASH_ECCR_ECCD) return 16;
        if (g_store_ecc_detection != (FLASH_ECCR_ECCD | 0x1234u)) return 17;
    } else { puts("store double error at another address reset the board"); return 18; }
    store_read = false; store_ecc = false;
    /* The late NMI of a fault the reader already counted: recognised once. */
    store_late = true; model_flash.ECCR = 0;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); if (store_late) return 19; } else return 20;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 21; }
    if (r != 4) return 22;
    /* A store read whose NMI never comes leaves no late flag behind. */
    model_reset(3); model_kind[4] = 1;
    (void)store_word(BOARD_PERSIST_BASE + 32u);
    model_kind[4] = 0;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); puts("foreign NMI after a store read swallowed"); return 23; }
    if (r != 4) return 24;
    puts("store read: every double error is damage, a late NMI is recognised once, never later PASS");
#endif
    return 0;
}
'''

STORE_MAIN = r'''
int handler_tests(void);
extern jmp_buf model_end; extern unsigned model_nmis, model_irq_runs;
extern uint8_t model_cells[], model_kind[];
void model_reset(int mode);
__attribute__((weak)) volatile uint32_t g_store_ecc_faults;
static int run(const char *expect, const char *image, const char *kinds, int mode)
{
    FILE *f = fopen(image, "rb"); assert(f && fread(model_cells, 1, STORE, f) == STORE); fclose(f);
    f = fopen(kinds, "rb"); assert(f && fread(model_kind, 1, STORE / UNIT, f) == STORE / UNIT); fclose(f);
    model_reset(mode);
    static uint8_t before[STORE]; memcpy(before, model_cells, STORE);
    switch (setjmp(model_end)) {
    case 0: break;
    case 3: printf("NMI handler loops (board dead until the IWDG, if running), %u NMIs\n", model_nmis); return 3;
    default: printf("NMI handler reset the board, %u NMIs\n", model_nmis); return 4;
    }
    const launchcore_persist_status_t status = boot();
    const int ready = persistent_store_controls_ready();
    printf("boot %d ready %d health %u repairs %u ecc_faults %u nmis %u irq runs %u: ", (int)status, ready,
        BOOT_HEALTH, REPAIRS, (unsigned)g_store_ecc_faults, model_nmis, model_irq_runs);
    if (!strcmp(expect, "refuse")) {
        assert(status == LAUNCHCORE_PERSIST_CORRUPT && !ready && !memcmp(before, model_cells, STORE));
        puts("refused, unchanged, no hang PASS"); return 0;
    }
    if (status != LAUNCHCORE_PERSIST_OK || !ready) { puts("store refused"); return 1; }
    const uint64_t identity = get64(UINT32_C(0x42524745));
    if (!strcmp(expect, "virgin")) assert(identity == 1);
    else { assert(identity == 5); assert(get8(UINT32_C(0x55474C57)) == 1); }
    assert(get8(UINT32_C(0x42555A5A)) == -1);
    const uint8_t on = 1;
    if (persistent_store_set(UINT32_C(0x42555A5A), &on, 1) != LAUNCHCORE_PERSIST_OK) { puts("next write failed"); return 1; }
    assert(get8(UINT32_C(0x42555A5A)) == 1 && persistent_store_controls_ready());
    puts("boot continued, committed values kept, writable PASS");
    return 0;
}
int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "handler")) return handler_tests();
    assert(argc == 5);
    return run(argv[1], argv[2], argv[3], atoi(argv[4]));
}
'''


def function(text, name):
    """The full definition of `name` in a C source."""
    start = re.search(r'^[^\n;{}]*\b' + re.escape(name) + r'\s*\([^;{]*\)\s*\{', text, re.M).start()
    depth, i = 0, text.index('{', start)
    while True:
        depth += {'{': 1, '}': -1}.get(text[i], 0)
        i += 1
        if depth == 0:
            return text[start:i]


def driver_source():
    text = (ROOT / 'Bootloader/storage_internal_flash.c').read_text()
    text = text.replace('return *(const volatile uint64_t *)(uintptr_t)addr;', 'return model_word(addr);')
    text = text.replace('memcpy(data, (const void *)(uintptr_t)addr, len);', 'model_copy(data, addr, len);')
    text = text.replace('memcmp((const void *)(uintptr_t)addr, data, len)', 'model_cmp(addr, data, len)')
    text = re.sub(r'FLASH->ECCR = ([^;]*);', r'model_write_ECCR(\1);', text)
    text = text.replace('FLASH->ECCR', 'model_read_ECCR()')
    text = text.replace('#include "stm32g4xx_hal.h"', '')
    return text


def handler_source():
    text = (ROOT / 'Core/Src/stm32g4xx_it.c').read_text().replace('\r\n', '\n')
    handler = function(text, 'void NMI_Handler')
    return re.sub(r'while\s*\(1\)\s*\{\s*\}', 'model_blink();', handler)


class StoreFlashEccTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        lc = configured_dependency_source(ROOT, 'sedslaunchcore', 'SDK_FREE_LAUNCHCORE_SOURCE')
        cls.tmp = tempfile.TemporaryDirectory()
        d = Path(cls.tmp.name)
        (d / 'stubs').mkdir()
        (d / 'stubs/stm32g4xx_hal.h').write_text(HAL)
        (d / 'stubs/main.h').write_text(STUB_MAIN)
        (d / 'stubs/tx_api.h').write_text(STUB_TX)
        driver = driver_source()
        ecc = int('storage_ecc_fault' in driver)
        (d / 'flash.c').write_text('#include <assert.h>\n' + MODEL + driver + '\nbool storage_ecc_fault(void);\n'
                                   + handler_source() + f'\n#define HAVE_ECC {ecc}\n' + HANDLER_TESTS)
        store = HARNESS[:HARNESS.index('int main(int argc')]
        (d / 'store.c').write_text('#include <setjmp.h>\n' + store + STORE_MAIN)
        diag = int('g_persistent_store_repairs' in (ROOT / 'Core/Src/persistent_store.c').read_text())
        flags = ['-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unused-function', '-Wno-unused-const-variable',
                 '-fsanitize=address,undefined', '-fno-sanitize-recover=all']
        cls.exe = d / 'ecc'
        # The store harness keeps its media driver; the production flash driver replaces it here.
        store_c = (d / 'store.c').read_text()
        store_c = store_c.replace('const launchcore_storage_driver_t launchcore_board_storage_driver =',
                                  'static const launchcore_storage_driver_t unused_media_driver =')
        (d / 'store.c').write_text(store_c)
        subprocess.run(['cc', *flags, '-DBOARD_STORE_ECC_READS=1', '-I' + str(d / 'stubs'), '-I' + str(ROOT / 'Bootloader'),
                        '-I' + str(lc / 'bootloader/include'), '-c', str(d / 'flash.c'), '-o', str(d / 'flash.o')],
                       check=True)
        subprocess.run(['cc', *flags, f'-DBANK_SIZE={BANK}', f'-DUNIT_SIZE={WIDTH}', f'-DSTORE_BASE={BASE}u',
                        f'-DSTORE_DIAG={diag}', '-I' + str(d / 'stubs'), '-I' + str(ROOT / 'Core/Inc'),
                        '-I' + str(ROOT / 'Core/Src'), '-I' + str(lc / 'bootloader/include'),
                        str(d / 'store.c'), str(d / 'flash.o'), str(lc / 'bootloader/src/storage.c'),
                        str(lc / 'bootloader/src/persist.c'), str(lc / 'bootloader/src/crc32.c'),
                        '-o', str(cls.exe)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_case(self, name, mode, damage, expect):
        if mode == 'healthy':  # BRGE=5 and UGLW=1, nothing torn
            image = bytearray(store_image('torn_append'))
            image[self.torn():self.torn() + WIDTH] = b'\xff' * WIDTH
        else:
            image = bytearray(store_image(mode))
        kinds = bytearray(len(image) // WIDTH)
        for offset, kind in damage:
            kinds[offset // WIDTH] = kind
            if kind == CORRECTED:
                image[offset:offset + WIDTH] = b'\xff' * WIDTH
            elif image[offset:offset + WIDTH] == b'\xff' * WIDTH:
                image[offset:offset + WIDTH] = bytes(range(WIDTH))  # half-programmed junk
        d = Path(self.tmp.name)
        (d / 'image.bin').write_bytes(image)
        (d / 'kinds.bin').write_bytes(kinds)
        for nmi in (0, 1, 2, 3, 4):
            with self.subTest(case=name, nmi_timing=nmi):
                result = subprocess.run([str(self.exe), expect, str(d / 'image.bin'), str(d / 'kinds.bin'), str(nmi)],
                                        capture_output=True, text=True, timeout=120)
                print(f'{name} (NMI timing {nmi}): {result.stdout.strip()}')
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    @staticmethod
    def torn():
        """Offset of the word a power loss cut off in the torn_append image."""
        return store_image('torn_append').index(record(BUZZ, 3, b'\x01')[:WIDTH])

    def test_torn_record_with_ecc_double_error(self):
        self.run_case('torn append, ECC double error', 'torn_append', [(self.torn(), DOUBLE)], 'keep')

    def test_interrupted_provisioning_header_ecc_double_error(self):
        self.run_case('interrupted provisioning, ECC double error', 'interrupted_provisioning', [(0, DOUBLE)], 'virgin')

    def test_interrupted_compaction_header_ecc_double_error(self):
        self.run_case('interrupted compaction, ECC double error', 'interrupted_compaction', [(BANK, DOUBLE)], 'keep')

    def test_corrected_erased_word_is_damage(self):
        self.run_case('ECC-corrected erased word after the last record', 'healthy', [(self.torn(), CORRECTED)], 'keep')

    def test_committed_record_ecc_double_error_is_refused_without_hang(self):
        self.run_case('ECC double error in committed data', 'healthy', [(32, DOUBLE)], 'refuse')

    def test_nmi_handler(self):
        result = subprocess.run([str(self.exe), 'handler'], capture_output=True, text=True, timeout=60)
        print(result.stdout.strip())
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


    def test_ecc_store_reads_are_application_only(self):
        cmake = (ROOT / 'cmake/launchcore_stm32.cmake').read_text()
        app = cmake[cmake.index('target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE\n        LAUNCHCORE_SIGNING'):]
        self.assertIn('BOARD_STORE_ECC_READS=1', app[:app.index('\nendif()')])
        boot = cmake[cmake.index('target_compile_definitions(${LAUNCHCORE_BOOTLOADER_TARGET}'):]
        self.assertNotIn('BOARD_STORE_ECC_READS', boot)

if __name__ == '__main__':
    unittest.main()
