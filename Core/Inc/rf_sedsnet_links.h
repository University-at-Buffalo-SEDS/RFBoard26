#ifndef RF_SEDSNET_LINKS_H
#define RF_SEDSNET_LINKS_H
/* SEDSnet 9 link configuration of the RF board's two relay sides: declared
 * link estimates for path scheduling and packet FEC on the radio. Applied
 * once both sides exist (telemetry.c, init_telemetry_router). */
#include <stdint.h>
#include "sedsnet.h"
#include "sedsnet_link_estimate.h"

/* Avionics CAN-FD: PLL 170 MHz / prescaler 10 / (1 + 13 + 3) tq = 1 Mbit/s,
 * frames without bit-rate switch (main.c MX_FDCAN2_Init). */
#define RF_CAN_NOMINAL_BIT_RATE 1000000U

/* RFD900x toward the ground (docs/rfd900-air-budget.md): air 64 kbit/s with
 * S5=1 ECC is 32 kbit/s of payload; RF's air spans about 100 ms of each
 * 200 ms network-time turn (UART writes in phase 0-60 ms, air done by about
 * 115 ms), so about 400 B per turn: 2000 B/s. */
#define RF_RADIO_LINK_RATE_BPS 2000U
/* Mean wait for RF's write window: a frame queued in phase 60-200 ms (70 % of
 * the turn) waits on average 70 ms for the next turn: 49 ms. */
#define RF_RADIO_TURN_WAIT_US 49000U

/* serial_break_ms: the modem's S6 packet-close idle; at least 4 ms of modem
 * TX setup follow it before the air. */
static inline void rf_sedsnet_configure_links(SedsRouter *r, int32_t can_side,
                                              int32_t radio_side,
                                              uint32_t serial_break_ms)
{
  (void)seds_router_set_side_link_estimate(r, can_side,
                                           SEDSNET_LINK_CAN_FD_RATE_BPS(RF_CAN_NOMINAL_BIT_RATE),
                                           SEDSNET_LINK_CAN_LATENCY_US);
  (void)seds_router_set_side_link_estimate(r, radio_side, RF_RADIO_LINK_RATE_BPS,
                                           (serial_break_ms + 4U) * 1000U + RF_RADIO_TURN_WAIT_US);
#if defined(SEDS_ENABLE_FEC) && SEDS_ENABLE_FEC
  /* One XOR repair per two radio frames (k = 2, r = 1, flush 400 ms),
   * adaptive; an AUTO compact-bundle side resolves to the same. The CAN side
   * stays AUTO: a shared bus gets no repairs.
   *
   * The radio carries compact bundles that radio.c packs and writes itself,
   * so the router does not protect them: radio.c's writer does (radio_fec.h,
   * docs/rfd900-air-budget.md "Packet FEC in the turn"). It protects every
   * frame of an ordinary DMA item through telemetry.c's hook
   * (seds_router_fec_protect_frame) and appends the repairs that fit RF's
   * turn burst and air budget to the same item; at the end of a locked turn
   * with nothing queued it flushes an overdue block
   * (seds_router_fec_flush_side, force = false). Repairs that do not fit are
   * dropped and counted (g_radio_fec_repairs_skipped). */
  const SedsFecParams radio = SEDS_FEC_PARAMS_RADIO_INIT;
  (void)seds_router_set_side_fec(r, (uint32_t)radio_side, &radio);
#endif
}

#endif
