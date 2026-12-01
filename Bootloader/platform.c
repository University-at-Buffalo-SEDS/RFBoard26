#include "board_config.h"
#include "launchcore/drivers/cortex_m_dwt.h"
#include "launchcore/platform.h"
#include "launchcore/storage.h"
#include "stm32g4xx.h"

extern const launchcore_storage_driver_t launchcore_board_storage_driver;

#define BOOT_STATUS_GREEN_PIN 11u
#define BOOT_STATUS_BLUE_PIN 15u

static void status_led_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    (void)RCC->AHB2ENR;

    GPIOB->MODER = (GPIOB->MODER &
                    ~((3u << (BOOT_STATUS_GREEN_PIN * 2u)) |
                      (3u << (BOOT_STATUS_BLUE_PIN * 2u)))) |
                   (1u << (BOOT_STATUS_GREEN_PIN * 2u)) |
                   (1u << (BOOT_STATUS_BLUE_PIN * 2u));
    GPIOB->OTYPER &= ~((1u << BOOT_STATUS_GREEN_PIN) |
                       (1u << BOOT_STATUS_BLUE_PIN));
    GPIOB->PUPDR &= ~((3u << (BOOT_STATUS_GREEN_PIN * 2u)) |
                      (3u << (BOOT_STATUS_BLUE_PIN * 2u)));

    /* Blue means LaunchCore is running or has fallen into recovery. */
    GPIOB->BSRR = (1u << BOOT_STATUS_BLUE_PIN) |
                  (1u << (BOOT_STATUS_GREEN_PIN + 16u));
}

void platform_early_init(void)
{
    platform_feed_watchdog();
    launchcore_dwt_init();
    status_led_init();
    launchcore_storage_set_driver(&launchcore_board_storage_driver);
}

void platform_clock_init(void) {}
void platform_external_ram_init(void) {}
void platform_external_flash_init(void) {}
void platform_deinit_before_jump(void)
{
    platform_feed_watchdog();
    /* Green marks a validated application jump; application GPIO init takes
     * ownership of both pins immediately afterward. */
    GPIOB->BSRR = (1u << BOOT_STATUS_GREEN_PIN) |
                  (1u << (BOOT_STATUS_BLUE_PIN + 16u));
}
bool platform_recovery_requested(void) { return false; }

/* Held in recovery (nothing verified to boot; launchcore_recovery_hold()):
 * blue blinks at 2 Hz instead of staying on, green off. */
void platform_recovery_idle(void)
{
    const bool on = ((launchcore_dwt_millis(SystemCoreClock) / 250u) & 1u) != 0u;
    GPIOB->BSRR = (1u << (BOOT_STATUS_GREEN_PIN + 16u)) |
                  (on ? (1u << BOOT_STATUS_BLUE_PIN) : (1u << (BOOT_STATUS_BLUE_PIN + 16u)));
}

void platform_system_reset(void)
{
    NVIC_SystemReset();
    for (;;) {}
}

uint32_t platform_get_reset_reason(void) { return RCC->CSR; }
void platform_feed_watchdog(void) { IWDG->KR = 0xAAAAU; }

bool platform_validate_app_vector(uint32_t vector_table_addr, uint32_t stack_pointer,
                                  uint32_t reset_handler)
{
    const uint32_t app_end = BOARD_SLOT_A_BASE + BOARD_SLOT_A_SIZE;
    const bool vector_ok = vector_table_addr == BOARD_VECTOR_TABLE &&
                           (vector_table_addr & 0x1FFu) == 0u;
    const bool stack_ok = stack_pointer >= LAUNCHCORE_INTERNAL_SRAM_BASE &&
                          stack_pointer <= LAUNCHCORE_INTERNAL_SRAM_BASE +
                                               LAUNCHCORE_INTERNAL_SRAM_SIZE;
    const bool reset_ok = reset_handler >= BOARD_VECTOR_TABLE && reset_handler < app_end &&
                          (reset_handler & 1u) != 0u;
    return vector_ok && stack_ok && reset_ok;
}

/* HAL flash/ICACHE/HASH timeouts are milliseconds, so HAL_GetTick() is a
 * real clock (DWT cycle counter at SystemCoreClock, the reset clock here).
 * A counter that advanced once per call expired the HAL's 1 ms ICACHE
 * invalidation wait after two polls and its 1 s flash wait after about a
 * thousand: a metadata commit then reported an erase failure after erasing
 * the page (DAQ, 2026-11-30). Feeding the watchdog here keeps long flash
 * waits safe. */
uint32_t HAL_GetTick(void)
{
    platform_feed_watchdog();
    return launchcore_dwt_millis(SystemCoreClock);
}
