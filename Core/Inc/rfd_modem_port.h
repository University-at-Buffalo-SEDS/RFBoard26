#ifndef RFD_MODEM_PORT_H
#define RFD_MODEM_PORT_H
#include <stdbool.h>
#include <stdint.h>

#include "rfd_modem.h"

/* Once, at boot, before CAN and the SEDSnet router start: runs the modem
 * check unless this image already verified the profile or the restored
 * flight phase is past Idle. While it owns the UART, `service` keeps the
 * watchdog served and sleeps one tick. */
void rfd_modem_port_boot(void (*service)(void));
/* Every telemetry loop pass: never holds the radio. A boot that skipped on
 * its verified marker but hears no radio frame within the probation forgets
 * the marker, so the next boot checks the modem again. */
void rfd_modem_port_poll(void (*service)(void));
/* BOARD_HEALTH words 13, 15, 22 (all zero until the startup step ran). */
void rfd_modem_port_status_words(uint32_t words[3]);

/* RF application policy kept out of the portable driver (rfd_modem.c). */

/* The port's gate, consulted throughout the check (which runs only at boot,
 * before the network starts): Startup and Idle only. PreFill, FillTest,
 * Aborted and every flight phase never run; a closed gate ends the check at
 * once (ATO, or ATZ for unsaved writes). */
bool rfd_flight_state_safe(uint8_t state);

/* BOARD_HEALTH words 13, 15 and 22 on RF (flags 4/32/64 stay clear):
 * w13: [3:0] version 1, [7:4] outcome, [9:8] map source, [11:10] mode,
 *      [12] rolled out, [14:13] RTSCTS (3 unread), [23:16] flags, [31:24] S5;
 * w15: S3 | S6 << 16;  w22: S11 | S2 << 16 | S4 << 24.
 * u16 fields 0xFFFF and u8 fields 0xFF mean unread; 0xFE is "254 or more". */
void rfd_status_words(const rfd_report_t *r, bool rolled_out, uint32_t words[3]);

#endif
