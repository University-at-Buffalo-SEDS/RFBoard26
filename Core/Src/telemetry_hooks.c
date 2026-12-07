// telemetry_hooks_threadx.c
#include "tx_api.h"
#include "tx_thread.h"
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "rf_stdio.h"
#include "main.h"
#ifdef TELEMETRY_USE_TLSF
#include "telemetry_tlsf.h"
extern volatile uint32_t g_telemetry_tlsf_free_bytes;
extern volatile uint32_t g_telemetry_tlsf_free_blocks;
extern volatile uint32_t g_telemetry_tlsf_active;
#endif
#ifndef TELEMETRY_USE_TLSF
#include "telemetry_packet_reserve.h"
#endif

#ifndef TELEMETRY_STDIO_DEBUG
#define TELEMETRY_STDIO_DEBUG 0
#endif

/* These ThreadX-only counters have no writers in the TLSF build. Keep
 * explicit read-only zeroes for debugger/simulator probes without charging RAM.
 * Active TLSF failure and free-space counters remain live and writable. */
#ifdef TELEMETRY_USE_TLSF
#define THREADX_ONLY_PROBE const __attribute__((used, section(".rodata.telemetry_probes")))
#else
#define THREADX_ONLY_PROBE volatile
#endif

#ifndef TELEMETRY_USE_TLSF
static TX_BYTE_POOL *rust_byte_pool_external = NULL;
static TX_BYTE_POOL *rust_large_byte_pool_external = NULL;
static TX_BYTE_POOL *rust_emergency_byte_pool_external = NULL;
#endif
#define TELEMETRY_LARGE_ALLOCATION_THRESHOLD 1024U
/* Successful fixed-packet fallback and reuse counters. */
volatile uint32_t g_telemetry_alloc_reserve_recoveries = 0U;
volatile uint32_t g_telemetry_alloc_reserve_rearms = 0U;
static TX_MUTEX g_telemetry_mutex;
static UINT g_telemetry_mutex_ready = 0U;
volatile uint32_t g_telemetry_lock_get_fail = 0U;
volatile uint32_t g_telemetry_lock_put_fail = 0U;
volatile uint32_t g_telemetry_alloc_fail = 0U;
THREADX_ONLY_PROBE uint32_t g_telemetry_alloc_cross_pool_recoveries = 0U;
volatile uint32_t g_telemetry_panic_count = 0U;
/* Preserve the first bytes of the Rust panic message for debugger/simulator
 * post-mortems. USB CDC may not be connected when a field failure occurs. */
volatile uint32_t g_telemetry_panic_len = 0U;
volatile uint32_t g_telemetry_panic_word0 = 0U;
volatile uint32_t g_telemetry_panic_word1 = 0U;
volatile uint32_t g_telemetry_panic_word2 = 0U;
volatile uint32_t g_telemetry_panic_word3 = 0U;
volatile size_t g_telemetry_last_alloc_request = 0U;
volatile size_t g_telemetry_alloc_failure_request = 0U;
volatile ULONG g_telemetry_alloc_failure_available = 0U;
volatile ULONG g_telemetry_alloc_failure_fragments = 0U;
volatile UINT g_telemetry_alloc_failure_status = TX_SUCCESS;
volatile ULONG g_telemetry_alloc_failure_system_state = 0U;
volatile uint32_t g_telemetry_alloc_failure_thread = 0U;
volatile ULONG g_telemetry_pool_available = 0U;
volatile ULONG g_telemetry_pool_low_water = ~0UL;
volatile ULONG g_telemetry_pool_fragments = 0U;
THREADX_ONLY_PROBE ULONG g_telemetry_small_pool_available = 0U;
volatile ULONG g_telemetry_small_pool_fragments = 0U;
THREADX_ONLY_PROBE ULONG g_telemetry_large_pool_available = 0U;
volatile ULONG g_telemetry_large_pool_fragments = 0U;
THREADX_ONLY_PROBE ULONG g_telemetry_emergency_pool_available = 0U;
volatile size_t g_telemetry_max_alloc_request = 0U;
volatile uint32_t g_telemetry_alloc_count = 0U;
volatile uint32_t g_telemetry_free_count = 0U;
/* Stages: pre-router, router, CAN, radio, timesync, OTA, discovery, reserved. */
volatile ULONG g_telemetry_profile_available[8] = {0U};
volatile ULONG g_telemetry_profile_fragments[8] = {0U};
static volatile uint8_t g_last_err_memory_hint = 0U;
static volatile uint8_t g_last_err_mutex_hint = 0U;

static void telemetry_busy_delay(volatile uint32_t n)
{
    while (n--) { __NOP(); }
}

static void telemetry_panic_led_loop_memory(void)
{
    __disable_irq();
    for (;;)
    {
        /* Memory panic: two BLUE pulses, GREEN off, then pause. */
        HAL_GPIO_WritePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BLUE_LEDS_GPIO_Port, BLUE_LEDS_Pin, GPIO_PIN_SET);
        telemetry_busy_delay(9000000U);
        HAL_GPIO_WritePin(BLUE_LEDS_GPIO_Port, BLUE_LEDS_Pin, GPIO_PIN_RESET);
        telemetry_busy_delay(5000000U);
        HAL_GPIO_WritePin(BLUE_LEDS_GPIO_Port, BLUE_LEDS_Pin, GPIO_PIN_SET);
        telemetry_busy_delay(9000000U);
        HAL_GPIO_WritePin(BLUE_LEDS_GPIO_Port, BLUE_LEDS_Pin, GPIO_PIN_RESET);
        telemetry_busy_delay(25000000U);
    }
}

static void telemetry_panic_led_loop_mutex(void)
{
    __disable_irq();
    for (;;)
    {
        /* Mutex panic: two GREEN pulses, BLUE off, then pause. */
        HAL_GPIO_WritePin(BLUE_LEDS_GPIO_Port, BLUE_LEDS_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin, GPIO_PIN_SET);
        telemetry_busy_delay(9000000U);
        HAL_GPIO_WritePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin, GPIO_PIN_RESET);
        telemetry_busy_delay(5000000U);
        HAL_GPIO_WritePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin, GPIO_PIN_SET);
        telemetry_busy_delay(9000000U);
        HAL_GPIO_WritePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin, GPIO_PIN_RESET);
        telemetry_busy_delay(25000000U);
    }
}

static void telemetry_panic_led_loop_unknown(void)
{
    __disable_irq();
    for (;;)
    {
        /* Unknown panic: alternating BLUE/GREEN. */
        HAL_GPIO_WritePin(BLUE_LEDS_GPIO_Port, BLUE_LEDS_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin, GPIO_PIN_RESET);
        telemetry_busy_delay(12000000U);
        HAL_GPIO_WritePin(BLUE_LEDS_GPIO_Port, BLUE_LEDS_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GREEN_LED_GPIO_Port, GREEN_LED_Pin, GPIO_PIN_SET);
        telemetry_busy_delay(12000000U);
    }
}

static int str_contains_ci_n(const char *s, size_t n, const char *needle)
{
    if (!s || !needle) return 0;
    size_t needle_len = strlen(needle);
    if (needle_len == 0U || n < needle_len) return 0;

    for (size_t i = 0; i + needle_len <= n; ++i)
    {
        size_t j = 0;
        for (; j < needle_len; ++j)
        {
            char a = s[i + j];
            char b = needle[j];
            if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
            if (b >= 'A' && b <= 'Z') b = (char)(b - 'A' + 'a');
            if (a != b) break;
        }
        if (j == needle_len) return 1;
    }
    return 0;
}

static void telemetry_memory_profile_sample(void)
{
#ifdef TELEMETRY_USE_TLSF
    /* Explicit stage snapshots only; malloc/free use constant-time counters. */
    if (!g_telemetry_tlsf_active) return;
    telemetry_tlsf_sample();
    g_telemetry_pool_available = g_telemetry_tlsf_free_bytes;
    g_telemetry_pool_fragments = g_telemetry_tlsf_free_blocks;
    if (g_telemetry_pool_available < g_telemetry_pool_low_water)
        g_telemetry_pool_low_water = g_telemetry_pool_available;
#else
    ULONG small_available = 0U;
    ULONG small_fragments = 0U;
    ULONG large_available = 0U;
    ULONG large_fragments = 0U;
    ULONG emergency_available = 0U;
    if (rust_byte_pool_external == NULL)
    {
        return;
    }
    if (tx_byte_pool_info_get(rust_byte_pool_external, TX_NULL,
                              &small_available, &small_fragments,
                              TX_NULL, TX_NULL, TX_NULL) == TX_SUCCESS)
    {
        if (rust_large_byte_pool_external != NULL)
        {
            (void)tx_byte_pool_info_get(rust_large_byte_pool_external, TX_NULL,
                                        &large_available, &large_fragments,
                                        TX_NULL, TX_NULL, TX_NULL);
        }
        g_telemetry_small_pool_available = small_available;
        g_telemetry_small_pool_fragments = small_fragments;
        g_telemetry_large_pool_available = large_available;
        g_telemetry_large_pool_fragments = large_fragments;
        if (rust_emergency_byte_pool_external != NULL)
        {
            (void)tx_byte_pool_info_get(rust_emergency_byte_pool_external, TX_NULL,
                                        &emergency_available, TX_NULL,
                                        TX_NULL, TX_NULL, TX_NULL);
            g_telemetry_emergency_pool_available = emergency_available;
        }
        g_telemetry_pool_available = small_available + large_available +
                                     g_telemetry_emergency_pool_available +
                                     rf_packet_reserve_available();
        g_telemetry_pool_fragments = small_fragments + large_fragments;
        if (g_telemetry_pool_available < g_telemetry_pool_low_water)
        {
            g_telemetry_pool_low_water = g_telemetry_pool_available;
        }
    }
#endif
}

void telemetry_memory_profile_mark(uint32_t stage)
{
    telemetry_memory_profile_sample();
    if (stage < 8U)
    {
        g_telemetry_profile_available[stage] = g_telemetry_pool_available;
        g_telemetry_profile_fragments[stage] = g_telemetry_pool_fragments;
    }
}

void telemetry_set_byte_pool(TX_BYTE_POOL *pool)
{
#ifdef TELEMETRY_USE_TLSF
    telemetry_tlsf_register_pool(pool);
#else
    rust_byte_pool_external = pool;
    telemetry_memory_profile_sample();
#endif
}

void telemetry_set_large_byte_pool(TX_BYTE_POOL *pool)
{
#ifdef TELEMETRY_USE_TLSF
    telemetry_tlsf_register_pool(pool);
#else
    rust_large_byte_pool_external = pool;
    telemetry_memory_profile_sample();
#endif
}

void telemetry_set_emergency_byte_pool(TX_BYTE_POOL *pool)
{
#ifdef TELEMETRY_USE_TLSF
    telemetry_tlsf_register_pool(pool);
#else
    if (rf_packet_reserve_init(pool) != TX_SUCCESS) {
        Error_Handler();
        return;
    }
    rust_emergency_byte_pool_external = pool;
    telemetry_memory_profile_sample();
#endif
}

void telemetry_init_lock(void)
{
    if (g_telemetry_mutex_ready == 0U)
    {
        if (tx_mutex_create(&g_telemetry_mutex, "telemetry_mutex", TX_INHERIT) == TX_SUCCESS)
        {
            g_telemetry_mutex_ready = 1U;
        }
    }
}
void telemetry_lock(void)
{
    if (g_telemetry_mutex_ready == 0U)
    {
        return;
    }

    TX_THREAD *self = tx_thread_identify();
    if (self == TX_NULL)
    {
        /* Never block in ISR/startup context. */
        return;
    }

    UINT st = tx_mutex_get(&g_telemetry_mutex, TX_WAIT_FOREVER);
    if (st != TX_SUCCESS)
    {
        g_telemetry_lock_get_fail++;
    }
}

void telemetry_unlock(void)
{
    if (g_telemetry_mutex_ready == 0U)
    {
        return;
    }

    TX_THREAD *self = tx_thread_identify();
    if (self == TX_NULL)
    {
        /* Never block/touch mutex in ISR/startup context. */
        return;
    }

    UINT st = tx_mutex_put(&g_telemetry_mutex);
    if (st != TX_SUCCESS)
    {
        g_telemetry_lock_put_fail++;
    }
}

/* C application ownership is checked separately from the unchanged Rust ABI
 * hooks. Reuse the recursive ThreadX mutex without adding shadow owner state. */
#ifdef TELEMETRY_ENABLED
int telemetry_router_context_ready(void)
{
    return g_telemetry_mutex_ready != 0U && __get_IPSR() == 0U && tx_thread_identify() != TX_NULL;
}

int telemetry_router_enter(void)
{
    if (!telemetry_router_context_ready()) return 0;
    if (tx_mutex_get(&g_telemetry_mutex, TX_WAIT_FOREVER) != TX_SUCCESS) {
        ++g_telemetry_lock_get_fail;
        return 0;
    }
    return 1;
}

int telemetry_router_leave(void)
{
    if (tx_mutex_put(&g_telemetry_mutex) != TX_SUCCESS) {
        ++g_telemetry_lock_put_fail;
        return 0;
    }
    return 1;
}
#endif

void *telemetryMalloc(size_t xSize)
{
#ifdef TELEMETRY_USE_TLSF
    if (xSize == 0U) xSize = 1U;
    g_telemetry_last_alloc_request = xSize;
    if (xSize > g_telemetry_max_alloc_request) g_telemetry_max_alloc_request = xSize;
    void *ptr = telemetry_tlsf_malloc(xSize);
    if (!ptr) {
        ++g_telemetry_alloc_fail;
        g_telemetry_alloc_failure_request = xSize;
        g_telemetry_alloc_failure_available = g_telemetry_tlsf_free_bytes;
        g_telemetry_alloc_failure_fragments = g_telemetry_tlsf_free_blocks;
        g_telemetry_alloc_failure_status = TX_NO_MEMORY;
        g_telemetry_alloc_failure_system_state = TX_THREAD_GET_SYSTEM_STATE();
        g_telemetry_alloc_failure_thread = (uint32_t)(uintptr_t)tx_thread_identify();
    } else ++g_telemetry_alloc_count;
    return ptr;
#else
    void *ptr = NULL;

    /* Defensive: if byte pool isn't registered yet, return NULL */
    if (rust_byte_pool_external == NULL)
    {
        return NULL;
    }

    if (xSize == 0U)
    {
        /* Rust allocator contract expects non-NULL for successful alloc. */
        xSize = 1U;
    }
    g_telemetry_last_alloc_request = xSize;
    if (xSize > g_telemetry_max_alloc_request)
    {
        g_telemetry_max_alloc_request = xSize;
    }

    TX_BYTE_POOL *selected_pool = rust_byte_pool_external;
    if (xSize >= TELEMETRY_LARGE_ALLOCATION_THRESHOLD &&
        rust_large_byte_pool_external != NULL)
    {
        selected_pool = rust_large_byte_pool_external;
    }
    /* Allocation can be reached from ThreadX timer/system callbacks. A finite
     * wait is illegal there and returns TX_WAIT_ERROR even when blocks are
     * available, which Rust reports as an OOM panic. Never suspend here. */
    UINT allocation_status =
        tx_byte_allocate(selected_pool, &ptr, xSize, TX_NO_WAIT);
    if (allocation_status != TX_SUCCESS && rust_large_byte_pool_external != NULL)
    {
        TX_BYTE_POOL *alternate_pool =
            selected_pool == rust_byte_pool_external
                ? rust_large_byte_pool_external
                : rust_byte_pool_external;
        allocation_status = tx_byte_allocate(alternate_pool, &ptr, xSize,
                                             TX_NO_WAIT);
        if (allocation_status == TX_SUCCESS)
        {
            g_telemetry_alloc_cross_pool_recoveries++;
        }
    }
    if (allocation_status != TX_SUCCESS && rust_emergency_byte_pool_external != NULL)
    {
        allocation_status = tx_byte_allocate(
            rust_emergency_byte_pool_external, &ptr, xSize, TX_NO_WAIT);
        if (allocation_status == TX_SUCCESS)
        {
            g_telemetry_alloc_cross_pool_recoveries++;
        }
    }
    if (allocation_status == TX_NO_MEMORY)
    {
        ptr = rf_packet_reserve_allocate(xSize);
        if (ptr != NULL) {
            allocation_status = TX_SUCCESS;
            g_telemetry_alloc_reserve_recoveries++;
        }
    }
    if (allocation_status != TX_SUCCESS)
    {
        ULONG available = 0U;
        ULONG fragments = 0U;
        (void)tx_byte_pool_info_get(selected_pool, TX_NULL,
                                    &available, &fragments,
                                    TX_NULL, TX_NULL, TX_NULL);
        g_telemetry_alloc_failure_available = available;
        g_telemetry_alloc_failure_fragments = fragments;
        g_telemetry_alloc_failure_status = allocation_status;
        g_telemetry_alloc_failure_system_state = TX_THREAD_GET_SYSTEM_STATE();
        g_telemetry_alloc_failure_thread =
            (uint32_t)(uintptr_t)tx_thread_identify();
        g_telemetry_alloc_failure_request = xSize;
        g_telemetry_alloc_fail++;
        return NULL;
    }
    g_telemetry_alloc_count++;
    telemetry_memory_profile_sample();
    return ptr;
#endif
}

/* CAN's async queue uses fallible foreground allocations, never ISR heap
 * work. Leave at least 4 KiB available for router dispatch/control traffic. */
void *telemetry_can_tx_allocate(size_t bytes)
{
#ifdef TELEMETRY_USE_TLSF
    if (!telemetry_tlsf_admit(bytes + 512U, bytes)) return NULL;
#else
    ULONG available = 0U;
    if (!rust_byte_pool_external ||
        tx_byte_pool_info_get(rust_byte_pool_external, TX_NULL, &available,
                             TX_NULL, TX_NULL, TX_NULL, TX_NULL) != TX_SUCCESS)
        return NULL;
    if (bytes > (size_t)available || (size_t)available - bytes < 4096U)
        return NULL;
#endif
    return telemetryMalloc(bytes);
}

/* Only bounded priority CAN packets may borrow control headroom. Bulk queue
 * copies and diagnostic exports retain the ordinary 4 KiB reserve. */
void *telemetry_can_tx_allocate_priority(size_t bytes, uint8_t protected_control)
{
    if (!protected_control || bytes == 0U || bytes > 160U)
        return telemetry_can_tx_allocate(bytes);
#ifdef TELEMETRY_USE_TLSF
    if (!telemetry_tlsf_admit_can_control(bytes)) return NULL;
#else
    ULONG available = 0U;
    if (!rust_byte_pool_external ||
        tx_byte_pool_info_get(rust_byte_pool_external, TX_NULL, &available,
                             TX_NULL, TX_NULL, TX_NULL, TX_NULL) != TX_SUCCESS)
        return NULL;
    const size_t free_bytes = (size_t)available;
    const size_t working = bytes + 512U;
    if (working > free_bytes || free_bytes - working < 512U) return NULL;
#endif
    return telemetryMalloc(bytes);
}

void telemetryFree(void *pv)
{
#ifdef TELEMETRY_USE_TLSF
    if (pv) {
        telemetry_tlsf_free(pv);
        ++g_telemetry_free_count;
    }
#else
    if (pv != NULL)
    {
        if (rf_packet_reserve_owns(pv)) {
            rf_packet_reserve_release(pv);
            g_telemetry_alloc_reserve_rearms++;
        } else {
            (void)tx_byte_release(pv);
        }
        g_telemetry_free_count++;
        telemetry_memory_profile_sample();
    }
#endif
}

void seds_error_msg(const char *str, size_t len)
{
    if (str != NULL && len > 0U)
    {
        g_last_err_memory_hint = (uint8_t)(
            str_contains_ci_n(str, len, "alloc") ||
            str_contains_ci_n(str, len, "memory") ||
            str_contains_ci_n(str, len, "oom"));
        g_last_err_mutex_hint = (uint8_t)(
            str_contains_ci_n(str, len, "mutex") ||
            str_contains_ci_n(str, len, "lock"));
#if TELEMETRY_STDIO_DEBUG
        rf_printf("%.*s\r\n", (int)len, str);
#endif
    }
}

void telemetry_panic_hook(const char *str, size_t len)
{
    g_telemetry_panic_count++;
    g_telemetry_panic_len = (uint32_t)len;
    volatile uint32_t *panic_words[] = {
        &g_telemetry_panic_word0, &g_telemetry_panic_word1,
        &g_telemetry_panic_word2, &g_telemetry_panic_word3};
    for (size_t word = 0U; word < 4U; word++)
    {
        uint32_t value = 0U;
        for (size_t byte = 0U; byte < 4U; byte++)
        {
            const size_t index = word * 4U + byte;
            if (str != NULL && index < len)
            {
                value |= ((uint32_t)(uint8_t)str[index]) << (byte * 8U);
            }
        }
        *panic_words[word] = value;
    }

    /* USB CDC is the RF board's available post-mortem channel.  Emit the
     * allocator snapshot before interrupts are disabled by the LED loop. */
    rf_printf("\r\nSEDSNet panic: request=%lu available=%lu fragments=%lu "
              "low_water=%lu allocs=%lu frees=%lu\r\n",
              (unsigned long)g_telemetry_alloc_failure_request,
              (unsigned long)g_telemetry_alloc_failure_available,
              (unsigned long)g_telemetry_alloc_failure_fragments,
              (unsigned long)g_telemetry_pool_low_water,
              (unsigned long)g_telemetry_alloc_count,
              (unsigned long)g_telemetry_free_count);
    if (str != NULL && len > 0U)
    {
        rf_printf("PANIC: %.*s\r\n", (int)len, str);
    }

    /* Prefer explicit text match if available. */
    if ((str != NULL && len > 0U &&
         (str_contains_ci_n(str, len, "alloc") || str_contains_ci_n(str, len, "memory"))) ||
        (g_telemetry_alloc_fail != 0U))
    {
        telemetry_panic_led_loop_memory();
    }

    if ((str != NULL && len > 0U &&
         (str_contains_ci_n(str, len, "mutex") || str_contains_ci_n(str, len, "lock"))) ||
        (g_last_err_mutex_hint != 0U) ||
        ((g_telemetry_lock_get_fail + g_telemetry_lock_put_fail) != 0U))
    {
        telemetry_panic_led_loop_mutex();
    }

    telemetry_panic_led_loop_unknown();
    
}
