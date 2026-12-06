/** 
 * @file    neom9n_config.c
 * @author  John Welgoss
 * @brief   NEO-M9N GPS Config File
 */

#include "neom9n_config.h"
#include "neom9n.h"
#include "tx_api.h"
#include <string.h>

/* -- CONFIGURATION PRESETS ------------------------- */

/**
 * Safe rocket configuration - RAM only (not saved to flash)
 * If power cycles, reverts to factory defaults
 */
const gps_config_t GPS_CONFIG_ROCKET_SAFE = {
    .dynamic_model = DYNMODEL_AIR4,
    .update_rate_ms = 100,       // 10 Hz: every fix goes to the FC over CAN (the radio keeps 1 Hz)
    .enable_gga = false,         // NAV-PVT replaces GGA (left on if the config stops early)
    .enable_rmc = false,         // NAV-PVT replaces RMC
    .enable_gns = false,         // Redundant with GGA
    .enable_nav_pvt = true,      // Position, velocity, accuracy, fix type, time
    .layers = UBX_CFG_LAYER_RAM  // RAM only - SAFE
};

/**
 * Persistent rocket configuration - saved to flash
 * WARNING: If this fails mid-config, GPS might be misconfigured!
 * Only use after testing with SAFE config first.
 */
const gps_config_t GPS_CONFIG_ROCKET_PERSISTENT = {
    .dynamic_model = DYNMODEL_AIR4,
    .update_rate_ms = 1000,
    .enable_gga = true,
    .enable_rmc = true,
    .enable_gns = false,
    .enable_nav_pvt = false,
    .layers = UBX_CFG_LAYER_RAM | UBX_CFG_LAYER_FLASH  // PERSISTENT
};

/**
 * Test configuration - portable mode, 1Hz
 */
const gps_config_t GPS_CONFIG_TEST = {
    .dynamic_model = DYNMODEL_PORTABLE,
    .update_rate_ms = 1000,
    .enable_gga = true,
    .enable_rmc = true,
    .enable_gns = false,
    .layers = UBX_CFG_LAYER_RAM
};

/* -- INTERNAL BUFFERS ------------------------------ */

static uint8_t ubx_tx_buffer[256];
static uint8_t ubx_rx_buffer[256];

/* -- LOW-LEVEL UBX FUNCTIONS ----------------------- */

/**
 * @brief Calculate UBX Fletcher checksum
 */
void ubx_calculate_checksum(const uint8_t *data, uint16_t len, uint8_t *ck_a, uint8_t *ck_b) {
    *ck_a = 0;
    *ck_b = 0;
    for (uint16_t i = 0; i < len; i++) {
        *ck_a += data[i];
        *ck_b += *ck_a;
    }
}

/* An ACK/NAK the receiver already clocked out during the send's trailing
 * read (a receiver that answers within those bytes, as the firmware
 * simulator's does): ubx_wait_for_ack takes it instead of waiting. */
static struct { bool seen, ack; uint8_t cls, id; } ubx_early_ack;

static void ubx_note_early_ack(const uint8_t *rx, uint16_t len, uint8_t cls, uint8_t id)
{
    ubx_early_ack.seen = false;
    for (uint16_t i = 0; i + 8U <= len; ++i) {
        if (rx[i] == UBX_SYNC1 && rx[i + 1] == UBX_SYNC2 && rx[i + 2] == UBX_CLASS_ACK &&
            rx[i + 4] == 0x02U && rx[i + 5] == 0x00U && rx[i + 6] == cls && rx[i + 7] == id) {
            ubx_early_ack.seen = true;
            ubx_early_ack.ack = rx[i + 3] == UBX_ACK_ACK;
            ubx_early_ack.cls = cls;
            ubx_early_ack.id = id;
            return;
        }
    }
}

/**
 * @brief Send UBX message over SPI
 */
bool ubx_send_message(SPI_HandleTypeDef *hspi, uint8_t msg_class, uint8_t msg_id, const uint8_t *payload, uint16_t payload_len, uint32_t timeout_ms) {
    uint16_t idx = 0;
    uint8_t ck_a, ck_b;
    
    // Build message header
    ubx_tx_buffer[idx++] = UBX_SYNC1;
    ubx_tx_buffer[idx++] = UBX_SYNC2;
    ubx_tx_buffer[idx++] = msg_class;
    ubx_tx_buffer[idx++] = msg_id;
    ubx_tx_buffer[idx++] = payload_len & 0xFF;        // Length LSB
    ubx_tx_buffer[idx++] = (payload_len >> 8) & 0xFF; // Length MSB
    
    // Copy payload
    if (payload_len > 0 && payload != NULL) {
        memcpy(&ubx_tx_buffer[idx], payload, payload_len);
        idx += payload_len;
    }
    
    // Calculate checksum over CLASS, ID, LENGTH, PAYLOAD
    ubx_calculate_checksum(&ubx_tx_buffer[2], idx - 2, &ck_a, &ck_b);
    ubx_tx_buffer[idx++] = ck_a;
    ubx_tx_buffer[idx++] = ck_b;
    
    // Prepare for SPI transfer
    NEOGPS_CS_LOW();
    
    // Fill rest of buffer with 0xFF for SPI read
    memset(&ubx_tx_buffer[idx], 0xFF, sizeof(ubx_tx_buffer) - idx);
    
    // Send over SPI
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(hspi, ubx_tx_buffer, ubx_rx_buffer, idx + 50, timeout_ms);
    
    NEOGPS_CS_HIGH();

    /* The trailing 50 bytes are read too: a receiver that answers quickly
     * puts its ACK there, where ubx_wait_for_ack would never see it. */
    if (status == HAL_OK) ubx_note_early_ack(ubx_rx_buffer, (uint16_t)(idx + 50U), msg_class, msg_id);
    else ubx_early_ack.seen = false;
    
    return (status == HAL_OK);
}

/** 
 * @brief Wait for ACK/NAK response from GPS
 */
bool ubx_wait_for_ack(SPI_HandleTypeDef *hspi, uint8_t msg_class, uint8_t msg_id, uint32_t timeout_ms) {
    uint8_t rx_byte;
    uint32_t start_tick = HAL_GetTick();
    uint8_t state = 0;
    uint8_t ack_class = 0, ack_id = 0, ack_msg_class = 0, ack_msg_id = 0;

    if (ubx_early_ack.seen && ubx_early_ack.cls == msg_class && ubx_early_ack.id == msg_id) {
        ubx_early_ack.seen = false;
        return ubx_early_ack.ack;  /* already answered during the send */
    }
    
    NEOGPS_CS_LOW();
    
    // State machine to parse ACK message
    while ((HAL_GetTick() - start_tick) < timeout_ms) {
        // Read one byte
        memset(ubx_tx_buffer, 0xFF, 1);
        if (HAL_SPI_TransmitReceive(hspi, ubx_tx_buffer, &rx_byte, 1, 10) != HAL_OK) {
            continue;
        }
        
        switch (state) {
            case 0: // Looking for SYNC1
                if (rx_byte == UBX_SYNC1) state = 1;
                break;
                
            case 1: // Looking for SYNC2
                state = (rx_byte == UBX_SYNC2) ? 2 : 0;
                break;
                
            case 2: // CLASS
                ack_class = rx_byte;
                state = 3;
                break;
                
            case 3: // ID
                ack_id = rx_byte;
                state = 4;
                break;
                
            case 4: // LENGTH LSB (should be 2 for ACK)
                state = (rx_byte == 0x02) ? 5 : 0;
                break;
                
            case 5: // LENGTH MSB (should be 0 for ACK)
                state = (rx_byte == 0x00) ? 6 : 0;
                break;
                
            case 6: // ACK message class
                ack_msg_class = rx_byte;
                state = 7;
                break;
                
            case 7: // ACK message ID
                ack_msg_id = rx_byte;
                NEOGPS_CS_HIGH();
                
                // Check if this is ACK for our message
                if (ack_class == UBX_CLASS_ACK && 
                    ack_msg_class == msg_class && 
                    ack_msg_id == msg_id) {
                    return (ack_id == UBX_ACK_ACK);  // true if ACK, false if NAK
                }
                state = 0;
                break;
        }
    }
    
    NEOGPS_CS_HIGH();
    return false;  // Timeout
}

/**
 * @brief Set a single configuration value
 */
bool ubx_set_config(SPI_HandleTypeDef *hspi, uint32_t key_id, uint32_t value, uint8_t value_size, uint8_t layers, uint32_t timeout_ms) {
    if (timeout_ms == 0U) return false;
    const uint32_t started = HAL_GetTick();
    uint8_t payload[64];
    uint16_t idx = 0;
    
    // CFG-VALSET header
    payload[idx++] = 0x01;      // Version
    payload[idx++] = layers;    // Layers to write
    payload[idx++] = 0x00;      // Reserved
    payload[idx++] = 0x00;      // Reserved
    
    // Key -> 4 bytes little-endian
    payload[idx++] = (key_id >> 0) & 0xFF;
    payload[idx++] = (key_id >> 8) & 0xFF;
    payload[idx++] = (key_id >> 16) & 0xFF;
    payload[idx++] = (key_id >> 24) & 0xFF;
    
    // Value -> 1, 2, 4, or 8 bytes little-endian
    for (uint8_t i = 0; i < value_size; i++) {
        payload[idx++] = (value >> (i * 8)) & 0xFF;
    }
    
    // Send message
    if (!ubx_send_message(hspi, UBX_CLASS_CFG, UBX_CFG_VALSET, payload, idx, timeout_ms)) {
        return false;
    }
    
    // The send, processing delay and ACK share one deadline.
    uint32_t elapsed = (uint32_t)(HAL_GetTick() - started);
    if (elapsed >= timeout_ms) return false;
    uint32_t settle = timeout_ms - elapsed;
    if (settle > 100U) settle = 100U;
    tx_thread_sleep((settle * TX_TIMER_TICKS_PER_SECOND + 999U) / 1000U);
    elapsed = (uint32_t)(HAL_GetTick() - started);
    if (elapsed >= timeout_ms) return false;
    return ubx_wait_for_ack(hspi, UBX_CLASS_CFG, UBX_CFG_VALSET, timeout_ms - elapsed);
}

/* -- HIGH-LEVEL CONFIGURATION FUNCTIONS ------------ */

/**
 * @brief Test if GPS is responding on SPI
 */
bool gps_test_spi_connection(SPI_HandleTypeDef *hspi, uint32_t timeout_ms) {
    uint8_t test_tx[100];
    uint8_t test_rx[100];
    memset(test_tx, 0xFF, sizeof(test_tx));
    
    NEOGPS_CS_LOW();
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(hspi, test_tx, test_rx, 100, timeout_ms);
    NEOGPS_CS_HIGH();
    
    if (status != HAL_OK) {
        return false;
    }
    
    // Check if we got anything other than all 0xFF
    for (int i = 0; i < 100; i++) {
        if (test_rx[i] != 0xFF) {
            return true;  // GPS is responding
        }
    }
    
    return false;  // Only got 0xFF - GPS might not be transmitting
}

/**
 * @brief Set only dynamic model (minimum config for rockets)
 */
bool gps_set_dynamic_model_only(SPI_HandleTypeDef *hspi, gps_dynamic_model_t model, uint32_t timeout_ms) {
    // Only write to RAM - safest option
    return ubx_set_config(hspi, CFG_NAVSPG_DYNMODEL, (uint32_t)model, 1, UBX_CFG_LAYER_RAM, timeout_ms);
}

/**
 * @brief Configure GPS with custom settings
 */
bool gps_configure_custom(SPI_HandleTypeDef *hspi, const gps_config_t *config, uint32_t timeout_ms) {
    if (config == NULL || timeout_ms == 0U) return false;
    const uint32_t started = HAL_GetTick();
    const struct {
        uint32_t key, value;
        uint8_t size;
        uint16_t settle_ms;
    } steps[] = {
        {CFG_NAVSPG_DYNMODEL, (uint32_t)config->dynamic_model, 1, 200},
        {CFG_RATE_MEAS, (uint32_t)config->update_rate_ms, 2, 200},
        {CFG_RATE_NAV, 1, 2, 200},
        /* NAV-PVT before the NMEA outputs go off: a configuration that stops
         * early (a short recovery budget) keeps NMEA, never leaves nothing. */
        {CFG_SPIOUTPROT_UBX, 1, 1, 0},
        {CFG_MSGOUT_UBX_NAV_PVT_SPI, config->enable_nav_pvt ? 1U : 0U, 1, 100},
        {CFG_MSGOUT_NMEA_ID_GGA_SPI, config->enable_gga ? 1U : 0U, 1, 100},
        {CFG_MSGOUT_NMEA_ID_RMC_SPI, config->enable_rmc ? 1U : 0U, 1, 100},
        {CFG_MSGOUT_NMEA_ID_GNS_SPI, config->enable_gns ? 1U : 0U, 1, 100},
        {CFG_MSGOUT_NMEA_ID_GLL_SPI, 0, 1, 100},
        {CFG_MSGOUT_NMEA_ID_GSA_SPI, 0, 1, 100},
        {CFG_MSGOUT_NMEA_ID_GSV_SPI, 0, 1, 100},
        {CFG_MSGOUT_NMEA_ID_VTG_SPI, 0, 1, 0},
    };
    /* One deadline for the whole attempt. A missing GPS must not consume ten
     * separate timeouts before acquisition can report progress to the watchdog. */
    for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); ++i) {
        uint32_t elapsed = (uint32_t)(HAL_GetTick() - started);
        if (elapsed >= timeout_ms) return false;
        if (!ubx_set_config(hspi, steps[i].key, steps[i].value, steps[i].size,
                            config->layers, timeout_ms - elapsed)) return false;
        elapsed = (uint32_t)(HAL_GetTick() - started);
        if (elapsed >= timeout_ms) return false;
        uint32_t settle = steps[i].settle_ms;
        if (settle > timeout_ms - elapsed) settle = timeout_ms - elapsed;
        if (settle != 0U) {
            tx_thread_sleep((settle * TX_TIMER_TICKS_PER_SECOND + 999U) / 1000U);
        }
    }
    return true;
}

/**
 * @brief Try to configure GPS with safe defaults
 */
bool gps_config(SPI_HandleTypeDef *hspi, uint32_t timeout_ms) {
    return gps_configure_custom(hspi, &GPS_CONFIG_ROCKET_SAFE, timeout_ms);  //use safe RAM-only config
}
 