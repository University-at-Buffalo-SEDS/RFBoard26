#pragma once
/* Radio packet FEC in RF's turn (docs/rfd900-air-budget.md, "Packet FEC in
 * the turn"). The radio side carries compact bundles that radio.c packs and
 * writes itself, so radio.c protects them: after an ordinary DMA item is
 * assembled, each of its UART data frames goes to
 * seds_router_fec_protect_frame, and the repairs it hands back are appended
 * to the same item as UART data frames of their own, only while they fit the
 * item's limit (what is left of RF's turn burst, the batch limit, the
 * buffer) and the air budget. A repair that does not fit is dropped and
 * counted, never carried into a later turn. Pure helpers: no HAL, no router,
 * so host tests compile them directly. */
#include <stddef.h>
#include <stdint.h>

#define RADIO_FEC_UART_SYNC_0 0xA5U
#define RADIO_FEC_UART_SYNC_1 0x5AU
#define RADIO_FEC_UART_HEADER 4U

static inline uint8_t radio_fec_uleb(const uint8_t *body, size_t len, size_t *at,
                                     uint32_t *out)
{
  uint32_t value = 0U;
  for (uint32_t shift = 0U; shift <= 28U; shift += 7U) {
    if (*at >= len) return 0U;
    const uint8_t b = body[(*at)++];
    value |= (uint32_t)(b & 0x7FU) << shift;
    if (!(b & 0x80U)) {
      *out = value;
      return 1U;
    }
  }
  return 0U;
}

/* SEDSnet data type of a canonical frame body (flags, type ULEB128), or of a
 * FULL template frame (0x60, template id and base delta ULEB128s, then the
 * canonical frame); UINT32_MAX for any other side-transport kind or a short
 * body (same reading as sim_network_probe.h). */
static inline uint32_t radio_fec_frame_type(const uint8_t *body, size_t len)
{
  size_t at = 0U;
  uint32_t type = UINT32_MAX;
  if (len < 2U) return UINT32_MAX;
  if ((body[0] & 0x60U) == 0x60U) {
    if (body[0] != 0x60U) return UINT32_MAX;
    at = 1U;
    if (!radio_fec_uleb(body, len, &at, &type) || !radio_fec_uleb(body, len, &at, &type))
      return UINT32_MAX;
  }
  at += 1U;
  return radio_fec_uleb(body, len, &at, &type) ? type : UINT32_MAX;
}

/* Whether a DMA item of plain UART data frames may carry repairs: no time
 * sync frame (SEDSnet types 4-6, announce/request/response) is in it. Trailing
 * repair bytes in the same modem packet would move that frame's end of air,
 * which the receiver stamps for time sync (and RF's turn grid rests on).
 * Only checked before compact-bundle packing, while the frames are plain. */
static inline uint8_t radio_fec_item_eligible(const uint8_t *data, size_t len)
{
  size_t at = 0U;
  if (len == 0U) return 0U;
  while (at < len) {
    if (at + RADIO_FEC_UART_HEADER > len || data[at] != RADIO_FEC_UART_SYNC_0 ||
        data[at + 1U] != RADIO_FEC_UART_SYNC_1) return 0U;
    const size_t n = (size_t)data[at + 2U] | ((size_t)data[at + 3U] << 8U);
    if (n == 0U || at + RADIO_FEC_UART_HEADER + n > len) return 0U;
    const uint32_t type = radio_fec_frame_type(&data[at + RADIO_FEC_UART_HEADER], n);
    if (type >= 4U && type <= 6U) return 0U;
    at += RADIO_FEC_UART_HEADER + n;
  }
  return 1U;
}

/* A repair of `repair_len` bytes, as its own UART data frame after an item
 * of `item_len` bytes, stays within `limit`. */
static inline uint8_t radio_fec_repair_fits(uint32_t item_len, uint32_t repair_len,
                                            uint32_t limit)
{
  return repair_len != 0U && item_len + RADIO_FEC_UART_HEADER + repair_len <= limit;
}
