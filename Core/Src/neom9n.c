/** 
 * @file    neom9n.c
 * @author  John Welgoss
 * @brief   NEO-M9N GPS Driver File
 */

#include "neom9n.h"
#include "gps_time.h"
#include "main.h"
#include <stdio.h>

#ifndef NEOM9N_STDIO_DEBUG
#define NEOM9N_STDIO_DEBUG 0
#endif

static uint8_t GLOBAL_HIGH_TX[NMEA_MAX_SENTENCE_LENGTH] = {
    [0 ... NMEA_MAX_SENTENCE_LENGTH-1] = 0xFF
};  // Static TX buffer filled with 0xFF for SPI reads

/**
 * @brief Initialize GPS packet structure
 */
void gps_init(NEOM9N_t *packet, SPI_HandleTypeDef *hspi) {
    memset(packet, 0, sizeof(NEOM9N_t));
    packet->hspi = hspi;
}


/**
 * @brief Convert GPS datetime to milliseconds since UTC Epoch
 * 
 * Assumptions: 
 *  -year is yy (00–99) and full year is 2000 + yy
 *  -Gregorian calendar
 *  -UTC (no timezone offsets) 
 *  -Leap years handled correctly
 */
uint64_t get_datetime_data(const NEOM9N_t *packet) {
    return utc_to_epoch_ms(
        packet->day,
        packet->month,
        packet->year,
        packet->hours,
        packet->minutes,
        packet->seconds,
        packet->milliseconds
    );
}


/**
 * @brief Pack GPS_NAV (11 little-endian float32)
 *
 * lat, lon (deg), alt_msl (m), vel_n, vel_e, vel_d (m/s, NED), h_acc, v_acc
 * (m), s_acc (m/s), fix_type, num_sv. Under NMEA (no NAV-PVT) the receiver
 * reports no velocity or accuracy: accuracies -1, velocities 0, fix_type 3.
 */
void pack_gps_data(const NEOM9N_t *packet, float buffer[GPS_NAV_COUNT]) {
    const bool pvt = packet->pvt_seen &&
        (uint32_t)(HAL_GetTick() - packet->last_pvt_tick) <= GPS_PVT_FRESH_MS;
    buffer[0] = packet->lat;
    buffer[1] = packet->lon;
    buffer[2] = packet->altitude_msl;
    buffer[3] = pvt ? packet->vel_n : 0.0f;
    buffer[4] = pvt ? packet->vel_e : 0.0f;
    buffer[5] = pvt ? packet->vel_d : 0.0f;
    buffer[6] = pvt ? packet->h_acc : -1.0f;
    buffer[7] = pvt ? packet->v_acc : -1.0f;
    buffer[8] = pvt ? packet->s_acc : -1.0f;
    buffer[9] = pvt ? (float)packet->fix_type : (packet->valid_fix ? 3.0f : 0.0f);
    buffer[10] = (float)packet->num_satellites;
}


/**
 * @brief Check if GPS has valid fix
 */
bool gps_has_fix(const NEOM9N_t *packet) {
    return packet->valid_fix;
}

/**
 * @brief Pack GPS_STATUS: state, satellites, last-byte age (s), last-fix age (s)
 *
 * Ages are -1 when never seen. The station uses this to tell a missing or
 * unpowered module from a module without sky view from a working fix.
 */
void gps_pack_status(const NEOM9N_t *packet, uint32_t now_tick, float status[4]) {
    uint32_t state = GPS_STATUS_NO_RESPONSE;
    float satellites = 0.0f;

    if (packet->byte_seen) {
        if ((uint32_t)(now_tick - packet->last_byte_tick) > GPS_STATUS_SILENT_MS) {
            state = GPS_STATUS_SILENT;
        } else if (packet->valid_fix && packet->fix_seen &&
                   (uint32_t)(now_tick - packet->last_fix_tick) <= GPS_STATUS_STALE_MS) {
            state = GPS_STATUS_FIX;
        } else {
            state = GPS_STATUS_NO_FIX;
        }
    }
    if (state >= GPS_STATUS_NO_FIX && packet->last_satellite_update_tick != 0U &&
        (uint32_t)(now_tick - packet->last_satellite_update_tick) <= GPS_STATUS_STALE_MS) {
        satellites = (float)packet->num_satellites;
    }
    status[0] = (float)state;
    status[1] = satellites;
    status[2] = packet->byte_seen ?
        (float)(uint32_t)(now_tick - packet->last_byte_tick) / 1000.0f : -1.0f;
    status[3] = packet->fix_seen ?
        (float)(uint32_t)(now_tick - packet->last_fix_tick) / 1000.0f : -1.0f;
}

bool gps_datetime_valid(const NEOM9N_t *packet) {
    if (packet == NULL) {
        return false;
    }

    /* Without a fix the receiver still reports its power-up clock with a
     * placeholder date. That time would make RF the network time source and
     * pull every board to RF uptime, so only fixed GPS time is valid. */
    if (!packet->valid_fix ||
        packet->year < GPS_MIN_VALID_YEAR || packet->year > GPS_MAX_VALID_YEAR) {
        return false;
    }

    if (packet->month < 1U || packet->month > 12U ||
        packet->day < 1U || packet->day > 31U ||
        packet->hours > 23U || packet->minutes > 59U ||
        packet->seconds > 60U || packet->milliseconds > 999U) {
        return false;
    }

    return true;
}


/**
 * @brief Read one NMEA field 
 * @return 
 *      NEOM9N_OK -> if field read
 *      NEOM9N_PARSE_ERR -> if empty field
 *      NEOM9N_BUFFER_OVERFLOW -> if idx reaches max
 */
NEOM9N_status_t read_field(NEOM9N_t *packet, uint8_t *buffer, uint16_t max_len, uint32_t timeout) {
    uint16_t idx = 0;
    uint8_t byte;
    
    while (idx < max_len) {
        if (HAL_SPI_TransmitReceive(packet->hspi, GLOBAL_HIGH_TX, &byte, 1, timeout) != HAL_OK) {
            return NEOM9N_SPI_ERR;
        }
        
        if (byte == ',' || byte == '*') {
            buffer[idx] = '\0';
            if (idx == 0) {
                return NEOM9N_PARSE_ERR;
            }
            return NEOM9N_OK;
        }
        buffer[idx++] = byte;
    }
    
    return NEOM9N_BUFFER_OVERFLOW;
}


/**
 * @brief Skip to next comma or asterisk
 */
NEOM9N_status_t skip_field(NEOM9N_t *packet, uint32_t timeout) {
    uint8_t byte;
    uint16_t count = 0U;

    while (count++ < NMEA_MAX_SENTENCE_LENGTH) {
        if (HAL_SPI_TransmitReceive(packet->hspi, GLOBAL_HIGH_TX, &byte, 1, timeout) != HAL_OK) {
            return NEOM9N_SPI_ERR;
        }
        if (byte == ',' || byte == '*') {
            return NEOM9N_OK;
        }
    }

    return NEOM9N_TIMEOUT;
}


/**
 * @brief Parse coordinate from NMEA format (ddmm.mmmmm or dddmm.mmmmm)
 * @param field Field containing coordinate string
 * @param deg_digits Number of degree digits (2 for lat, 3 for lon)
 * @return Coordinate in decimal degrees, or 0.0 on error
 */
float parse_coord(const uint8_t *field, uint8_t deg_digits) {
    // Parse degrees
    int32_t degrees = 0;
    for (uint8_t i = 0; i < deg_digits; i++) {
        if (!isdigit(field[i])) return 0.0f;
        degrees = degrees * 10 + (field[i] - '0');
    }
    
    // Parse minutes (mm.mmmmm format)
    float minutes = 0.0f;
    float divisor = 10.0f;
    bool past_decimal = false;
    
    for (uint8_t i = deg_digits; field[i] != '\0' && i < deg_digits + 9; i++) {
        if (field[i] == '.') {
            past_decimal = true;
            continue;
        }
        if (!isdigit(field[i])) {
            break;
        }
        if (!past_decimal) {
            minutes = minutes * 10 + (field[i] - '0');
        } 
        else {
            minutes += (field[i] - '0') / divisor;
            divisor *= 10.0f;
        }
    }
    return (float)degrees + (minutes / 60.0f);  // Convert to decimal degrees
}

/**
 * @brief Parse floating point number from field
 */
float parse_float(const uint8_t *field) {
    if (field[0] == '\0') {
        return 0.0f;
    }

    float result = 0.0f;
    int sign = 1;
    int idx = 0;
    
    if (field[0] == '-') {
        sign = -1;
        idx = 1;
    }
    
    // Integer part
    while (isdigit(field[idx])) {
        result = result * 10 + (field[idx] - '0');
        idx++;
    }
    
    // Decimal part
    if (field[idx] == '.') {
        idx++;
        float divisor = 10.0f;
        while (isdigit(field[idx])) {
            result += (field[idx] - '0') / divisor;
            divisor *= 10.0f;
            idx++;
        }
    }
    
    return result * sign;
}


/**
 * @brief Parse UTC date field (ddmmyy)
 */
void parse_date(const uint8_t *field, uint8_t *d, uint8_t *m, uint8_t *y) {
    if (strlen((char*)field) < 6) {
        *d = 0;
        *m = 0;
        *y = 0;
        return;
    }

    *d = (field[0] - '0') * 10 + (field[1] - '0');
    *m = (field[2] - '0') * 10 + (field[3] - '0');
    *y = (field[4] - '0') * 10 + (field[5] - '0');
}


/**
 * @brief Parse UTC time field (hhmmss.ss or hhmmss.sss)
 *
 * Handles fields where a leading zero may have been stripped,
 * PARSE: "22803.00" INSTEAD: of "022803.00".
 * Finds the decimal point (or end of str)
 * then read ss, mm, hh backwards from that anchor.
 */
void parse_time(const uint8_t *field, uint8_t *h, uint8_t *m, uint8_t *s, uint16_t *ms) {
    *h = *m = *s = 0;
    *ms = 0;

    // Find decimal point or end of integer part
    int dot_idx = -1;
    int len = (int)strlen((char*)field);

    for (int i = 0; i < len; i++) {
        if (field[i] == '.') {
            dot_idx = i;
            break;
        }
    }

    int int_end = (dot_idx >= 0) ? dot_idx : len;  // Index of first non-integer char

    // Need at least 6 integer digits (hhmmss), but tolerate 5 (hmmss) if leading zero stripped
    if (int_end < 5) return;

    // Parse backwards from int_end: ss at [-2:-1], mm at [-4:-3], hh at [-6:-5]
    *s = (field[int_end - 2] - '0') * 10 + (field[int_end - 1] - '0');
    *m = (field[int_end - 4] - '0') * 10 + (field[int_end - 3] - '0');

    if (int_end >= 6) {
        *h = (field[int_end - 6] - '0') * 10 + (field[int_end - 5] - '0');
    } else {
        *h = (field[0] - '0');  // 5 integer digits, leading zero was stripped, hour is single digit
    }

    // Parse fractional seconds -> millis
    if (dot_idx >= 0 && dot_idx + 1 < len) {
        uint16_t mult = 100;
        for (int i = dot_idx + 1; i < len && i < dot_idx + 4; i++) {
            if (isdigit(field[i])) {
                *ms += (field[i] - '0') * mult;
                mult /= 10;
            }
        }
    }
}

/**
 * @brief Parse GGA sentence: $GPGGA,time,lat,N/S,lon,E/W,quality,sats,hdop,alt,M,sep,...
 * 
 * EXTRACT: lat, lon, alt, time 
 * @note: GGA doesn't have date (we still update time in gps struct)
 */
NEOM9N_status_t read_nmea_gga(NEOM9N_t *packet, uint32_t max_wait) {
    NEOM9N_status_t status;
    bool position_valid = true;
    float lat = 0.0f, lon = 0.0f;
    
    // Time
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        parse_time(packet->field_buffer, &packet->hours, &packet->minutes, &packet->seconds, &packet->milliseconds);
    }
    
    /* Without a fix the position fields are empty. Keep reading so the
     * fix quality and satellite count of a no-fix sentence still arrive. */
    // Latt
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        lat = parse_coord(packet->field_buffer, 2);  // ddmm.mmmm
    } else if (status == NEOM9N_PARSE_ERR) {
        position_valid = false;
    } else {
        packet->valid_fix = false;
        return status;
    }
    
    // N/S
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        lat = (packet->field_buffer[0] == 'N') ? lat : -lat;
    } else if (status != NEOM9N_PARSE_ERR) {
        packet->valid_fix = false;
        return status;
    }
    
    // Long
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        lon = parse_coord(packet->field_buffer, 3);  // dddmm.mmmm
    } else if (status == NEOM9N_PARSE_ERR) {
        position_valid = false;
    } else {
        packet->valid_fix = false;
        return status;
    }
    
    // E/W
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        lon = (packet->field_buffer[0] == 'E') ? lon : -lon;
    } else if (status != NEOM9N_PARSE_ERR) {
        packet->valid_fix = false;
        return status;
    }
    
    // Fix qual
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        uint8_t fix_quality = packet->field_buffer[0] - '0';
        packet->valid_fix = (fix_quality > 0) && position_valid;
    } else if (status == NEOM9N_PARSE_ERR) {
        packet->valid_fix = false;
    } else {
        packet->valid_fix = false;
        return status;
    }
    if (packet->valid_fix) {
        packet->lat = lat;
        packet->lon = lon;
    }
    
    // Number of satellites
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        uint8_t val = 0;
        for (int i = 0; packet->field_buffer[i] != '\0'; i++) {
            if (isdigit(packet->field_buffer[i])) {
                val = val * 10 + (packet->field_buffer[i] - '0');
            }
        }
        packet->num_satellites = val;
        packet->last_satellite_update_tick = HAL_GetTick();
    }

    status = skip_field(packet, max_wait);    // HDOP
    if (status != NEOM9N_OK) {
        packet->valid_fix = false;
        return status;
    }
    
    // Alt
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        packet->altitude_msl = parse_float(packet->field_buffer);
    }
    if (packet->valid_fix) {
        /* A GGA fix is a position update to publish (RMC has no altitude). */
        packet->new_fix = true;
        packet->fix_tick = HAL_GetTick();
    }
    
    return NEOM9N_OK;
}

/**
 * @brief Parse RMC sentence: $GPRMC,time,status,lat,N/S,lon,E/W,speed,course,date,...
 * 
 * EXTRACT: date, time
 * @note: RMC doesn't have alt (gpsz)
 */
NEOM9N_status_t read_nmea_rmc(NEOM9N_t *packet, uint32_t max_wait) {
    NEOM9N_status_t status;
    
    // Time
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
#if NEOM9N_STDIO_DEBUG
        printf("RAW TIME FIELD: [%s] len=%d\r\n", packet->field_buffer, strlen((char*)packet->field_buffer));
#endif
        parse_time(packet->field_buffer, &packet->hours, &packet->minutes, &packet->seconds, &packet->milliseconds);
    }
    
    // Status
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        packet->valid_fix = (packet->field_buffer[0] == 'A');
    }
    
    // Latt
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status != NEOM9N_OK) return status;
    float lat = parse_coord(packet->field_buffer, 2);
    
    // N/S
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        packet->lat = (packet->field_buffer[0] == 'N') ? lat : -lat;
    }
    
    // Long
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status != NEOM9N_OK) return status;
    float lon = parse_coord(packet->field_buffer, 3);
    
    // E/W
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        packet->lon = (packet->field_buffer[0] == 'E') ? lon : -lon;
    }

    status = skip_field(packet, max_wait);   // Speed
    if (status != NEOM9N_OK) return status;
    status = skip_field(packet, max_wait);   // Course
    if (status != NEOM9N_OK) return status;

    // Date
    status = read_field(packet, packet->field_buffer, sizeof(packet->field_buffer), max_wait);
    if (status == NEOM9N_OK) {
        parse_date(packet->field_buffer, &packet->day, &packet->month,&packet->year);
    }

    
    // Skip remaining fields
    // RMC doesn't provide alt, do not change from last entry

    return NEOM9N_OK;
}

static uint32_t ubx_u32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int32_t ubx_i32(const uint8_t *p) {
    return (int32_t)ubx_u32(p);
}

/* Read len bytes in chunks of the 0xFF transmit buffer. */
static NEOM9N_status_t gps_read_bytes(NEOM9N_t *packet, uint8_t *out, uint16_t len, uint32_t timeout) {
    while (len != 0U) {
        const uint16_t n = len > NMEA_MAX_SENTENCE_LENGTH ? NMEA_MAX_SENTENCE_LENGTH : len;
        if (HAL_SPI_TransmitReceive(packet->hspi, GLOBAL_HIGH_TX, out, n, timeout) != HAL_OK) {
            return NEOM9N_SPI_ERR;
        }
        out += n;
        len = (uint16_t)(len - n);
    }
    return NEOM9N_OK;
}

/**
 * @brief Apply one UBX NAV-PVT payload (92 bytes, u-blox M9 layout)
 *
 * A fix is gnssFixOK with fixType 2D, 3D or GNSS+DR (2D: altitude held; the
 * fix_type tells consumers). Date and time count only when validDate and
 * validTime are set (otherwise the year is cleared so gps_datetime_valid()
 * refuses it). Milliseconds come from iTOW, which is aligned to the second.
 * @return true when the payload was applied
 */
bool gps_parse_nav_pvt(NEOM9N_t *packet, const uint8_t *p, uint16_t len) {
    if (packet == NULL || p == NULL || len != UBX_NAV_PVT_LEN) {
        return false;
    }
    const uint8_t valid = p[11];
    const uint8_t fix_type = p[20];
    const bool fix_ok = (p[21] & 0x01U) != 0U;
    const bool fix = fix_ok && fix_type >= 2U && fix_type <= 4U;
    const uint32_t now = HAL_GetTick();

    packet->fix_type = fix ? fix_type : 0U;
    packet->num_satellites = p[23];
    packet->last_satellite_update_tick = now;
    packet->valid_fix = fix;
    if ((valid & 0x03U) == 0x03U) {
        const uint16_t year = (uint16_t)(p[4] | (p[5] << 8));
        packet->year = (year >= 2000U && year < 2100U) ? (uint8_t)(year - 2000U) : 0U;
        packet->month = p[6];
        packet->day = p[7];
        packet->hours = p[8];
        packet->minutes = p[9];
        packet->seconds = p[10];
        packet->milliseconds = (uint16_t)(ubx_u32(&p[0]) % 1000U);
    } else {
        packet->year = 0U;
    }
    if (fix) {
        packet->lon = (float)((double)ubx_i32(&p[24]) * 1e-7);
        packet->lat = (float)((double)ubx_i32(&p[28]) * 1e-7);
        packet->altitude_msl = (float)ubx_i32(&p[36]) * 1e-3f;
        packet->h_acc = (float)ubx_u32(&p[40]) * 1e-3f;
        packet->v_acc = (float)ubx_u32(&p[44]) * 1e-3f;
        packet->vel_n = (float)ubx_i32(&p[48]) * 1e-3f;
        packet->vel_e = (float)ubx_i32(&p[52]) * 1e-3f;
        packet->vel_d = (float)ubx_i32(&p[56]) * 1e-3f;
        packet->s_acc = (float)ubx_u32(&p[68]) * 1e-3f;
        packet->new_fix = true;
        packet->fix_tick = now;
    }
    packet->pvt_seen = true;
    packet->last_pvt_tick = now;
    return true;
}

/**
 * @brief Read one UBX frame after its first sync byte (0xB5)
 *
 * NAV-PVT is checked (Fletcher-8) and applied; any other frame is skipped
 * whole, so its payload cannot be mistaken for the start of a sentence.
 */
NEOM9N_status_t read_ubx_frame(NEOM9N_t *packet, uint32_t max_wait) {
    uint8_t head[5];
    NEOM9N_status_t st = gps_read_bytes(packet, head, sizeof head, max_wait);
    if (st != NEOM9N_OK) return st;
    if (head[0] != 0x62U) return NEOM9N_PARSE_ERR;
    const uint8_t cls = head[1], id = head[2];
    const uint16_t len = (uint16_t)(head[3] | (head[4] << 8));
    if (len > UBX_MAX_SKIP_LEN) return NEOM9N_PARSE_ERR;

    if (cls == UBX_CLASS_NAV && id == UBX_NAV_PVT && len == UBX_NAV_PVT_LEN) {
        uint8_t body[UBX_NAV_PVT_LEN + 2U];
        st = gps_read_bytes(packet, body, sizeof body, max_wait);
        if (st != NEOM9N_OK) return st;
        uint8_t ck_a = 0U, ck_b = 0U;
        for (unsigned i = 1U; i < sizeof head; ++i) { ck_a += head[i]; ck_b += ck_a; }
        for (unsigned i = 0U; i < UBX_NAV_PVT_LEN; ++i) { ck_a += body[i]; ck_b += ck_a; }
        if (ck_a != body[UBX_NAV_PVT_LEN] || ck_b != body[UBX_NAV_PVT_LEN + 1U]) {
            return NEOM9N_PARSE_ERR;
        }
        return gps_parse_nav_pvt(packet, body, UBX_NAV_PVT_LEN) ? NEOM9N_OK : NEOM9N_PARSE_ERR;
    }

    /* Not ours (an ACK, another message): skip payload and checksum. */
    uint8_t sink[16];
    uint32_t left = (uint32_t)len + 2U;
    while (left != 0U) {
        const uint16_t n = left > sizeof sink ? (uint16_t)sizeof sink : (uint16_t)left;
        st = gps_read_bytes(packet, sink, n, max_wait);
        if (st != NEOM9N_OK) return st;
        left -= n;
    }
    return NEOM9N_PARSE_ERR;
}


/**
 * @brief Main function to receive and parse NMEA sentence
 */
NEOM9N_status_t receive_nmea(NEOM9N_t *packet, uint32_t max_wait, uint32_t max_ignores) {
    uint8_t byte;
    uint32_t ignores = 0;
    
    NEOGPS_CS_LOW();  // Begin transaction
    
    // Find sentence start at '$'
    while (ignores < max_ignores) {
        if (HAL_SPI_TransmitReceive(packet->hspi, GLOBAL_HIGH_TX, &byte, 1, max_wait) != HAL_OK) {
            NEOGPS_CS_HIGH();  // End transaction
            return NEOM9N_SPI_ERR;
        }
        if (byte != 0xFFU && byte != 0x00U) {
            // Any non-idle byte proves the module is powered and talking.
            packet->byte_seen = true;
            packet->last_byte_tick = HAL_GetTick();
        }
        if (byte == '$' || byte == 0xB5U) break;
        ignores++;
    }

    if (byte == 0xB5U) {
        NEOM9N_status_t ubx = read_ubx_frame(packet, max_wait);
        if (ubx == NEOM9N_OK) {
            packet->last_update_tick = HAL_GetTick();
            packet->last_byte_tick = packet->last_update_tick;
            if (packet->valid_fix) {
                packet->fix_seen = true;
                packet->last_fix_tick = packet->last_update_tick;
            }
        }
        NEOGPS_CS_HIGH();
        return ubx;
    }
    
    if (byte != '$') {
        NEOGPS_CS_HIGH();  // End transaction
        return NEOM9N_TIMEOUT;
    }
    
    // Read talkerID + sentence type ("GPGGA" or "GPRMC")
    uint8_t header[6] = {0};
    if (HAL_SPI_TransmitReceive(packet->hspi, GLOBAL_HIGH_TX, header, 5, max_wait) != HAL_OK) {
        NEOGPS_CS_HIGH();  // End transaction
        return NEOM9N_SPI_ERR;
    }
    
    NEOM9N_state_t sentence_type = (header[2] << 16) | (header[3] << 8) | header[4];  // Extract sentence type (last 3 characters)
    if (HAL_SPI_TransmitReceive(packet->hspi, GLOBAL_HIGH_TX, &byte, 1, max_wait) != HAL_OK) {
        NEOGPS_CS_HIGH();
        return NEOM9N_SPI_ERR;
    }

    if (byte != ',') {
        NEOGPS_CS_HIGH();
        return NEOM9N_PARSE_ERR;
    }
    
    /* NAV-PVT carries everything NMEA does and more. A partly applied
     * configuration can leave NMEA on as well: while NAV-PVT flows, the
     * sentences are read past (resync finds the next frame) and not applied,
     * so a GGA cannot overwrite a NAV-PVT fix. */
    if (packet->pvt_seen &&
        (uint32_t)(HAL_GetTick() - packet->last_pvt_tick) <= GPS_PVT_FRESH_MS) {
        packet->last_byte_tick = HAL_GetTick();
        NEOGPS_CS_HIGH();
        return NEOM9N_OK;
    }

    // Parse based on sentence type
    NEOM9N_status_t result;
    switch (sentence_type) {
        case NEOM9N_GGA:
            result = read_nmea_gga(packet, max_wait);
            break;
        case NEOM9N_RMC:
            result = read_nmea_rmc(packet, max_wait);
            break;
        default:
            // Ignore sentence types we do not parse.
#if NEOM9N_STDIO_DEBUG
            printf("Not the desired sentence type - %s\r\n", header);
#endif
            result = NEOM9N_PARSE_ERR;
            break;
    }
    
    if (result == NEOM9N_OK) {
        packet->last_update_tick = HAL_GetTick();
        packet->last_byte_tick = packet->last_update_tick;
        if (packet->valid_fix) {
            packet->fix_seen = true;
            packet->last_fix_tick = packet->last_update_tick;
        }
    }
    
    NEOGPS_CS_HIGH();   // End transaction
    return result;
}
