#include "board_config.h"
#include "launchcore/storage.h"
#include "stm32g4xx_hal.h"
#include <stdint.h>
#include <string.h>

static const launchcore_storage_layout_t layout = {
    .slot_a_base = BOARD_SLOT_A_BASE,
    .slot_a_size = BOARD_SLOT_A_SIZE,
    .slot_b_base = BOARD_DELTA_BASE,
    .slot_b_size = BOARD_DELTA_SIZE,
    .metadata0_base = BOARD_METADATA0_BASE,
    .metadata1_base = BOARD_METADATA1_BASE,
    .metadata_size = LAUNCHCORE_FLASH_ERASE_SIZE,
    .bootloader_base = LAUNCHCORE_INTERNAL_FLASH_BASE,
    .bootloader_size = LAUNCHCORE_BOOTLOADER_SIZE,
    .persistent_data_base = BOARD_PERSIST_BASE,
    .persistent_data_size = BOARD_PERSIST_SIZE,
    .persistent_data_erase_size = LAUNCHCORE_FLASH_ERASE_SIZE,
    .persistent_data_write_size = 8u,
    .slot_erase_size = LAUNCHCORE_FLASH_ERASE_SIZE,
    .slot_b_is_delta = true,
    .supports_xip = true,
};

static bool range_within(uint32_t addr, uint32_t len, uint32_t base, uint32_t size)
{
    return len <= size && addr >= base && addr - base <= size - len;
}

static bool writable_range(uint32_t addr, uint32_t len)
{
    return range_within(addr, len, layout.slot_a_base, layout.slot_a_size) ||
           range_within(addr, len, layout.slot_b_base, layout.slot_b_size) ||
           range_within(addr, len, layout.metadata0_base, layout.metadata_size) ||
           range_within(addr, len, layout.metadata1_base, layout.metadata_size) ||
           range_within(addr, len, layout.persistent_data_base, layout.persistent_data_size);
}

static launchcore_storage_status_t storage_init(void) { return LAUNCHCORE_STORAGE_OK; }

/* FLASH_SR error bits are sticky and HAL fails the next erase/program on any
 * of them. 'dfu-util ... :leave' starts the image without a reset, so the ROM
 * DFU loader's leftovers (and OPTVERR, which reset can set) reach the first
 * operation of the boot: the persistent-store provisioning. Each operation
 * here checks its own result, so bits present before it never describe it. */
static bool flash_unlock(void)
{
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_SR_ERRORS);
    return true;
}

static void flash_page_for_address(uint32_t addr, uint32_t *bank, uint32_t *page)
{
#if defined(FLASH_OPTR_DBANK)
    if ((FLASH->OPTR & FLASH_OPTR_DBANK) != 0u &&
        addr >= FLASH_BASE + FLASH_BANK_SIZE)
    {
        *bank = FLASH_BANK_2;
        *page = (addr - (FLASH_BASE + FLASH_BANK_SIZE)) / FLASH_PAGE_SIZE;
        return;
    }
#endif
    *bank = FLASH_BANK_1;
    *page = (addr - FLASH_BASE) / FLASH_PAGE_SIZE;
}

static launchcore_storage_status_t storage_erase(uint32_t addr, uint32_t len)
{
    if (len == 0u || (addr % FLASH_PAGE_SIZE) != 0u || (len % FLASH_PAGE_SIZE) != 0u ||
        !writable_range(addr, len))
    {
        return LAUNCHCORE_STORAGE_ERR_RANGE;
    }

    if (!flash_unlock())
    {
        return LAUNCHCORE_STORAGE_ERR_ERASE;
    }

    launchcore_storage_status_t status = LAUNCHCORE_STORAGE_OK;
    for (uint32_t current = addr; current < addr + len; current += FLASH_PAGE_SIZE)
    {
        FLASH_EraseInitTypeDef erase = {0};
        uint32_t page_error = 0u;
        erase.TypeErase = FLASH_TYPEERASE_PAGES;
        erase.NbPages = 1u;
        flash_page_for_address(current, &erase.Banks, &erase.Page);
        if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK)
        {
            status = LAUNCHCORE_STORAGE_ERR_ERASE;
            break;
        }
    }
    (void)HAL_FLASH_Lock();
    __HAL_FLASH_INSTRUCTION_CACHE_RESET();
    return status;
}

#ifdef BOARD_STORE_ECC_READS /* application only: the bootloader never reads the store */
/* A power loss during a write can leave a 64-bit word that fails the flash ECC
 * check (RM0440 flash ECC, FLASH_ECCR.ECCD). Reading it raises NMI, whose handler
 * asks storage_ecc_fault() first. In a store read the word then reads as zero,
 * so it counts as damaged, never as erased, and the boot repair removes a torn
 * write instead of the board hanging in NMI_Handler. Any double error while a
 * store word is read counts, whatever address FLASH_ECCR reports: a wrong guess
 * about its format must not turn a store fault into a reset loop, and a lasting
 * code-flash fault loops whatever this handler does. */
volatile uint32_t g_store_ecc_faults __attribute__((used));    /* store words read as damaged */
volatile uint32_t g_store_ecc_detection __attribute__((used)); /* FLASH_ECCR of the last store double error */
static volatile bool store_read, store_ecc, store_late;
/* ECCC and ECCD are cleared by writing 1; keep the other flag and ECCCIE. */
static void ecc_clear(uint32_t flag)
{
    FLASH->ECCR = (FLASH->ECCR & ~(FLASH_ECCR_ECCC | FLASH_ECCR_ECCD)) | flag;
}
static uint64_t flash_word(uint32_t addr) { return *(const volatile uint64_t *)(uintptr_t)addr; }
static void store_double(uint32_t eccr)
{
    ecc_clear(FLASH_ECCR_ECCD);
    g_store_ecc_detection = eccr;
    store_ecc = true;
}
/* True for a double error while a store word is read, or for the late NMI of
 * one that read already counted (store_late, cleared at the start and the end
 * of every store word read). Anything else is not a store fault. */
bool storage_ecc_fault(void)
{
    const uint32_t eccr = FLASH->ECCR;
    if ((eccr & FLASH_ECCR_ECCD) == 0u)
    {
        if (!store_late) return false;
        store_late = false;
        return true;
    }
    if (!store_read) return false;
    store_double(eccr);
    return true;
}
/* RM0440 flash ECC: a fault is recorded only while both flags are clear, and not
 * for a word still in the read buffer. So read another word first and clear
 * the old flag, with no interrupt reading flash in between. An erased word with
 * one programmed bit is corrected to all ones but cannot be written: damaged
 * too. A double error whose NMI has not been taken after the barriers is
 * counted here, and its NMI, if it still comes, is recognised once. */
static uint64_t store_word(uint32_t addr)
{
    const uint32_t masked = __get_PRIMASK();
    __disable_irq();
    store_late = false;
    (void)flash_word(LAUNCHCORE_INTERNAL_FLASH_BASE);
    __DSB();
    __ISB();
    ecc_clear(FLASH_ECCR_ECCC);
    store_ecc = false;
    store_read = true;
    uint64_t word = flash_word(addr);
    __DSB();
    __ISB();
    const uint32_t eccr = FLASH->ECCR;
    if ((eccr & FLASH_ECCR_ECCD) != 0u)
    {
        store_double(eccr);
        store_late = true;
    }
    store_read = false;
    const bool damaged = store_ecc || (word == UINT64_MAX && (eccr & FLASH_ECCR_ECCC) != 0u);
    store_ecc = false;
    __set_PRIMASK(masked);
    store_late = false; /* any NMI of this read has been taken by now */
    if (damaged)
    {
        word = 0u;
        g_store_ecc_faults++;
    }
    return word;
}
#endif

static launchcore_storage_status_t storage_read(uint32_t addr, void *data, uint32_t len)
{
    if (data == NULL ||
        !range_within(addr, len, LAUNCHCORE_INTERNAL_FLASH_BASE,
                      LAUNCHCORE_INTERNAL_FLASH_SIZE))
    {
        return LAUNCHCORE_STORAGE_ERR_RANGE;
    }
#ifdef BOARD_STORE_ECC_READS
    if (!range_within(addr, len, layout.persistent_data_base, layout.persistent_data_size))
#endif
    {
        memcpy(data, (const void *)(uintptr_t)addr, len);
        return LAUNCHCORE_STORAGE_OK;
    }
#ifdef BOARD_STORE_ECC_READS
    /* Uncached, so that every word really comes from the flash. */
    __HAL_FLASH_DATA_CACHE_DISABLE();
    for (uint32_t done = 0u, take; done < len; done += take)
    {
        const uint32_t skip = (addr + done) & 7u;
        const uint64_t word = store_word(addr + done - skip);
        take = 8u - skip;
        if (take > len - done) take = len - done;
        memcpy((uint8_t *)data + done, (const uint8_t *)&word + skip, take);
    }
    __HAL_FLASH_DATA_CACHE_ENABLE();
    return LAUNCHCORE_STORAGE_OK;
#endif
}

static launchcore_storage_status_t storage_write(uint32_t addr, const void *data, uint32_t len)
{
    if (data == NULL || len == 0u || (addr & 7u) != 0u || !writable_range(addr, len))
    {
        return LAUNCHCORE_STORAGE_ERR_RANGE;
    }
    if (!flash_unlock())
    {
        return LAUNCHCORE_STORAGE_ERR_WRITE;
    }

    const uint8_t *src = (const uint8_t *)data;
    launchcore_storage_status_t status = LAUNCHCORE_STORAGE_OK;
    for (uint32_t offset = 0u; offset < len; offset += 8u)
    {
        uint8_t bytes[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
        uint64_t word;
        uint32_t take = len - offset;
        if (take > sizeof(bytes)) take = sizeof(bytes);
        memcpy(bytes, src + offset, take);
        memcpy(&word, bytes, sizeof(word));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + offset, word) != HAL_OK)
        {
            status = LAUNCHCORE_STORAGE_ERR_WRITE;
            break;
        }
    }
    (void)HAL_FLASH_Lock();
    __HAL_FLASH_INSTRUCTION_CACHE_RESET();
    /* Through storage_read: a word just written can fail the ECC check too. */
    for (uint32_t done = 0u, take; status == LAUNCHCORE_STORAGE_OK && done < len; done += take)
    {
        uint8_t back[8];
        take = len - done < sizeof(back) ? len - done : sizeof(back);
        if (storage_read(addr + done, back, take) != LAUNCHCORE_STORAGE_OK ||
            memcmp(back, src + done, take) != 0)
            status = LAUNCHCORE_STORAGE_ERR_VERIFY;
    }
    return status;
}

static launchcore_storage_status_t enable_memory_mapped(void)
{
    return LAUNCHCORE_STORAGE_OK;
}

static bool executable(uint32_t addr)
{
    return addr >= BOARD_VECTOR_TABLE &&
           addr < BOARD_SLOT_A_BASE + BOARD_SLOT_A_SIZE;
}

static const launchcore_storage_layout_t *layout_fn(void) { return &layout; }

const launchcore_storage_driver_t launchcore_board_storage_driver = {
    .init = storage_init,
    .erase = storage_erase,
    .write = storage_write,
    .read = storage_read,
    .enable_memory_mapped = enable_memory_mapped,
    .is_executable_addr = executable,
    .layout = layout_fn,
};
