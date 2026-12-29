# RFD900x transmit budget

## What limits RF egress in the shipped profile

`config/rfd-profile.json` (`rfd-async-64k-drain`) keeps UART at 115200 baud
(ATS1=115) and the modem air rate at 64000 bit/s (ATS2=64), and sets
`turn_period_ms = 200`. With a turn period, **air turns are the only RF
egress limiter**: RF starts frames for 30% of each 200 ms period (a 60 ms
burst, at most 691 UART bytes, one DMA write of ordinary frames at most
516 B), then stays quiet so the station answers in the gap. Ordinary frames
that arrive after the UART has been idle 5 ms inside the burst wait for the
next turn; control frames (ACKs, ABORT acks, status) may still start while
the burst lasts. `radio_uart_quiet_remaining_ms()` returns the turn result
before the air-time and burst/gap terms (`Core/Src/radio.c`), and
`tests/test_radio_turn_cadence.py` pins both the turn cadence and that
precedence.

### The air-time limiter is deliberately not applied with turns

The per-frame air-time limiter (below) is still compiled and is used only
when a profile sets `turn_period_ms = 0`. It is not layered on top of the
turns, because that was evaluated in November 2026 and made the link worse.
A host model of the production constants (turn 200/60 ms, 5 ms idle close,
516 B ordinary writes, chained reservations without idle credit; 300 s of
AV-bay relay load of 60–190 B frames plus a 40 B control frame every
250 ms on average) gave:

| AV-bay load | Scheduler | Ordinary latency mean / p99 | Control latency p99 / max | Backlog after 300 s |
| --- | --- | --- | --- | --- |
| 1.0 KB/s | turns only (shipped) | 0.10 / 0.25 s | 143 / 146 ms | 0 |
| 1.0 KB/s | turns + limiter, 30000 bit/s | 2.5 / 6.2 s | 201 / 260 ms | 0 |
| 1.5 KB/s | turns only (shipped) | 0.12 / 0.33 s | 142 / 153 ms | 0 |
| 1.5 KB/s | turns + limiter, 30000 bit/s | 49 / 81 s | 201 / 215 ms | growing |
| 1.5 KB/s | turns + limiter, S5 = 10 readback (5469 bit/s) | 211 / 310 s | 2.4 / 3.0 s | growing (413 B/s delivered) |
| 2.5 KB/s | turns only (shipped) | 0.33 / 1.0 s | 144 / 165 ms | 0 |
| 2.5 KB/s | turns + limiter, 30000 bit/s | 112 / 182 s | 200 / 297 ms | growing (1.7 KB/s delivered) |

Why: the limiter's reservation after a write (about 140 ms for a 516 B
write) is longer than the 5 ms idle close, so each turn carries one write,
and a turn opened by a small control frame carries nothing else. The AV bay
produces about 1.4–1.5 KB/s, so the queue grows without bound, which is the
same failure the 15% burst showed in the faithful fullnet (see the comment
at `RADIO_TURN_BURST_MS`). It also delays commands and ABORT acks by up to
one reservation. Fairness does not need it: the turn already bounds RF to
about 90 ms of air per 200 ms (691 B at 64000 bit/s), leaving the station
its gap, and RRLS relay timing is set by the station side, which the RF
limiter does not affect. When the modem check reads S5 above the profile,
the S5 correction would cut the pacing rate to about 5.5 kbit/s and delivery
to about 0.4 KB/s. Turn shares are unchanged by this decision.

## Turn grid on network time

While SEDSnet network time is valid with an error bound of at most 4 ms
(`seds_router_get_timesync_status`), RF's turns sit on a fixed grid: turn
*k* begins where network time % 200 ms == 0, and RF starts UART writes only
in phase 0–59 ms of a grid turn (the unchanged 60 ms share). A frame that
arrives later in the turn waits for the next grid boundary, ACKs and Abort
acks included; a DMA write is bounded to what is left of the share, so RF's
UART stops by phase 60 and its air by about phase 115. GroundStation26 and
the RRLS place their numbered gap slots on the same grid (GroundStation26
`docs/backend/rfd-modem-check.md`), so they can write correctly through
bursts they did not hear.

The telemetry thread refreshes the grid every loop pass (about 1 ms):
`radio_uart_set_turn_grid()` stores one word, `(network - local) ms % 200`
plus a locked bit, which `radio.c` reads to find the grid phase. Network
time already includes SEDSnet's learned oscillator rate, so this per-pass
refresh corrects the STM32G4 HSI's ~1% drift every turn; local ticks only
measure within a turn. A host model with a 1% fast clock keeps every turn
start within 0.4 ms of the network boundary; sampled once, the turns walk
off by about 2 ms per turn (`tests/test_radio_turn_grid.py`). Unlocked (no
network time, or a larger error bound) RF keeps the traffic-triggered turns
of before, and sends no beacon.

### Beacon (wire item added with the grid)

While locked RF queues one beacon per grid turn, in the first 40 ms of the
turn, so every turn carries air even with an empty queue. It is a UART
command frame (sync `A6 5B`, length 6) with this payload:

| Byte | Value |
| --- | --- |
| 0, 1 | `0x52 0x42` ("RB") |
| 2 | version, 1 |
| 3 | grid turn index (network ms / 200) & 0xFF |
| 4 | flags: bit 0 grid locked, bit 1 RF's cached flight state is Aborted |
| 5 | RF's cached flight state (`flight_state_cache`), 0xFF when none |

10 B on the UART, about 4 ms of air. It goes through the ordinary writer
at priority 253 and only while the queue keeps its control reserve, so it
never evicts queued work or delays an ACK beyond the same turn; it is not
queued during the startup modem check. A station that predates the beacon
logs it as a rejected command frame and otherwise ignores it.

## Packet FEC in the turn

SEDSnet 9 packet FEC runs on the radio side with `SEDS_FEC_PARAMS_RADIO_INIT`
(k = 2, r = 1 XOR repair, flush 400 ms, adaptive: no repairs below 2 %
measured loss, a probe repair at most once per 8 blocks and per second;
`SEDSNET_FEC_XOR`). The radio carries compact bundles that `radio.c` packs
and writes itself, so the router does not protect them; the writer does
(`Core/Inc/radio_fec.h`):

- After a DMA item is assembled (and packed into bundles), every UART data
  frame in it (`A5 5A`, a bundle or a plain SDK frame) goes to
  `seds_router_fec_protect_frame` through telemetry.c's hook (router lock
  taken; the repairs reach the writer after it is released).
- A repair is appended to the same item as a UART data frame of its own,
  after all of the item's frames, only while the item stays within its
  limit (what is left of RF's 60 ms burst share at 115200 baud, the batch
  limit, the 1028 B buffer) and `radio_uart_air_ms(item) <= budget_ms`. The
  repair bytes are part of the item, so `radio_uart_mark_tx_quiet` and the
  packet service credit charge their air like any other byte: the router's
  backlog model never sees them, the writer's turn budget does.
- A repair that does not fit is dropped and counted; the item takes no
  further repairs and its later frames are not protected (no block closes
  on a frame whose repair could not leave). Nothing is queued for a later
  turn, so a repair never takes the head of the next turn, never delays a
  queued frame, and never displaces an ACK or an Abort acknowledgement.
- Only ordinary batches carry repairs. ACK batches, commands and other
  independent control, the beacon (a command frame) and any item holding a
  time sync frame (types 4–6, or the frame `radio_uart_watch_frame` watches)
  are neither protected nor followed by repairs: trailing repair bytes in
  the same modem packet would move the time sync frame's end of air, which
  the station stamps (and the turn grid rests on).
- End of turn: on the locked grid, with nothing queued, the UART and air
  idle and the phase still inside RF's burst share, once per grid turn the
  writer calls `seds_router_fec_flush_side(force = false)`: a block past its
  400 ms flush deadline closes and its repairs leave as an item of their
  own if they fit what is left of the share. Otherwise a stale block closes
  at the next protected frame and its repair follows that item.
- A write that fails or times out is requeued without its repairs; its
  frames are protected again when written.

Received repairs (`0x68`/`0x69` first byte) arrive as UART data frames (CRC32
over the whole repair) or inside the station's RR envelope (`0xFA`
self-checked or `0xE5` AV-bay data); both unwrap to the repair, which the
radio receive path hands to the router's radio side unchanged (the copy
filter below keys only on known command types and never matches a repair).

Counters (RAM, read over SWD or in the simulator): `g_radio_fec_repairs_written`,
`g_radio_fec_repair_bytes_written`, `g_radio_fec_repairs_skipped`,
`g_radio_fec_repair_bytes_skipped`. BOARD_HEALTH has no free word, so they are
not reported on the air; the station's FEC receive counters (repairs
received, frames recovered) show the same traffic from the ground.

Cost: release image +1,840 B flash (the SEDSnet encoder now linked; free
flash 5,660 -> 3,820 B), +40 B RAM; the LoRa and no-telemetry images are unchanged.

### Bench checks (HITL)

1. Clean link, RF and GS on the bench: after about 64 protected frames the
   repairs stop except probes (`g_radio_fec_repairs_written` grows at most
   about once a second; the GS reports RF's measured loss below 2 %).
2. Attenuated link (step attenuator or distance until `ATI7` shows a few
   percent packet loss): repairs resume (one per two bundles), the GS's
   recovered-frame counter rises, and `g_radio_fec_repairs_skipped` stays a
   small fraction of `g_radio_fec_repairs_written`. Compare the GS's
   measured loss with the modem's own `ATI7` error counters on both ends.
3. Time sync and the turn grid stay locked with repairs on (beacon flag,
   station time-sync error unchanged against a run with RF's repairs off,
   `seds_router_set_fec_enabled(r, false)`).
4. Scope or modem log: RF's air still ends by about phase 115 ms with
   repairs in the burst.

## Abort/command copies and CAN egress pacing

The station repeats an Abort in its safety slot every turn and the RRLS in
its own slot, all byte-identical copies of one SEDSnet packet. The router's
recent-ID filter (`SEDSNET_MAX_RECENT_RX_IDS` = 16, unchanged) rolls over in
well under a second of AV-bay traffic, after which a copy is routed to CAN
again. RF's radio receive path therefore drops a copy of an ABORT,
FLIGHT_STATE, VALVE_COMMAND, FLIGHT_COMMAND or ACTUATOR_COMMAND packet whose
type, length and trailing CRC32 already arrived within 1000 ms (an 8-entry
cache, 64 B), before the router sees it. The first copy is always routed.
The filter is on radio ingress only: the router's own CAN retransmissions
are byte-identical too, and filtering CAN egress stalled managed-variable
delivery in the bay simulation. The 1 s window is shorter than the station
SDK's retry span (400 ms steps over 4.8 s), so if an end-to-end ACK was
lost, a later re-send still reaches the router and is answered. Ten radio
copies of one Abort in a second become one routed packet.
`g_telemetry_radio_copies_dropped` counts the copies dropped. Copies inside
a compact bundle (no top-level type) are not filtered; the router's
recent-ID filter still applies to them.
BOARD_RECOVERY_REQUEST and other types are never filtered.

`can_tx_queue.c` paces CAN egress with a token bucket of 40 CAN frames/s and
a burst of 8 (`CAN_TX_PACE_FRAMES_PER_S`, 0 disables), below the ~50
frames/s at which the AV-bay CAN path is modelled to drop (reports "Radio MAC
scheduling options" and "Custom RF frontend mesh design"; the knee itself is
still to be measured on the bench). Packets in the control band (arbitration
ID below 0x80: ABORT, commands, ACKs and the heartbeat) are never held; they
go ahead of paced traffic and still spend tokens, down to -8. Metadata and
data wait in FIFO order, at most 250 ms each, so pacing smooths a burst but
never lets a packet reach the queue's 1 s expiry (without that bound the
RF + FC bay simulation expired 45 packets in 16 s); a sustained load above
40 frames/s therefore still leaves, about 250 ms late. Admission limits are
unchanged. `g_can_tx_paced` counts the
pump passes that pacing held.

## Air-time limiter (profiles without turns)

With `turn_period_ms = 0` RF paces its UART for the shared channel:
`quiet = ceil((len + 16) x 8000 / air_bps)`, with `air_bps =
usable_air_bps x rf_share_percent / 100` (profile: 30000 x 100%), lowered to
`64000 x 0.94 / (1 + S5)` when the modem readback reports more broadcast
copies than the profile. Reservations chain from actual UART admission; idle
time does not accumulate credit, and a completed UART DMA transfer alone does
not grant the next transmission. Air heard from other modems is charged to
RF's pacing, up to 60%. RF checks the next-send deadline before selecting a
queued frame and returns without sleeping, so CAN and radio RX keep
progressing. `config/rfd-profile.json` supplies the CMake values on every
configure. Explicit custom profiles must be checked across every participant
before deployment.

Primary and RRLS hosts share each physical UART capacity state with SDK traffic;
reconnecting does not create another allowance. A relay may use an expanded
recovery allocation only with a nonce-bound peer grant and a matching RF
application/UART profile proof. Unrecognized or legacy RF40 cannot certify
that expansion. The profile response reports compiled application/UART settings,
not live modem AT configuration. The fill-system link remains Ethernet.

This backpressure does not enable LoRa scheduling, AUX/GRANT handshakes or
receive windows (`RFBOARD_LORA_SCHEDULER=OFF`).

Read `ATI` and `ATI5` before applying a profile. Parameter numbers differ
between SiK/peer-to-peer and ASYNC firmware revisions; use the names printed
by the installed modem. The captured **RFD ASYNC 4.03 / RFD900X2** reports:

| Parameter | Captured register | Meaning |
| --- | --- | --- |
| SERIAL_SPEED | S1 | UART rate (115 means 115200 baud) |
| AIR_SPEED | S2 | Air rate (64 means64000 bit/s) |
| MAX_RETRIES | S4 | Per-message retry limit, **not transmit power** |
| GLOBAL_RETRIES | S5 | Broadcast retry limit |
| TX_ENCAP_METHOD / RX_ENCAP_METHOD | S7 / S8 | Serial encapsulation |
| TXPOWER | S12 | Transmit power in dBm |
| MIN_FREQ | S14 | Minimum frequency, **not a latency window** |
| RTSCTS | S18 | Hardware flow control |

The older [RFDesign ASYNC manual](https://files.rfdesign.com.au/Files/documents/RFD900x%20Asynchronous%20User%20Manual%20V1.1.pdf)
also identifies S4 as retries, S12 as power, and flow control at S18.
The October 28 RRLS readback queried S18 and recorded flow control disabled.
That readback did not query S19 or establish a different register layout.
Do not copy register numbers from a different firmware table. In particular,
the earlier SiK-style `ATS4=30` / `ATS14=120` recipe does not configure 30 dBm /
a 120 ms window on this ASYNC firmware.

Pacing is an application budget, not a measured RF capacity guarantee. Check
both directions and discovery after restarting RF; real antenna loss, modem
retries and contention require field validation beyond the UART simulator.

## Bound packetization delay as well as average airtime

A small, continuous stream can stay below the byte budget while never leaving
an idle boundary for a transparent modem's packetizer. The production host
capacity gate produced 42-byte writes every 49 ms in the fallback share. With
a 50 ms serial-idle envelope and MAX_DATA 3968, the actual simulator modem
model held that stream for up to 5.11 seconds. The older 2 ms / 256-byte test
profile delivered the same writes in 17.2 ms and concealed this failure mode.
The active modems' packetization settings have not yet been read back; this is
a reproduced failure mechanism, not confirmation of their complete firmware
algorithm or configuration.

Without turns, RF and the GS/RRLS UART retain the shared-air reservation and
also bound a batch of writes (`RADIO_PACKET_BURST_MS`). Once that interval has
elapsed, they leave `RADIO_PACKET_GAP_MS` of serial silence after the last
UART stop bit before admitting another batch. The profile and the C defaults
are 250 ms / 15 ms; the original values were 100 ms / 55 ms. With turns the
turn's 5 ms idle close takes this role. Keeping a short batch preserves throughput for telemetry and discovery;
adding a gap after every frame failed an existing reliable-delivery test. RX
continues running throughout. This adds no AUX, GRANT or receive window, and
does not extend recovery leases.

The host uses the configured UART baud and anchors the gap to actual drain
completion. RF anchors it to its DMA completion callback. Both retain existing
frame ownership, queue priority, airtime debt, and tick-wrap handling. On RF
the compile definitions `RADIO_PACKET_BURST_MS` and `RADIO_PACKET_GAP_MS` come
from the profile (250 / 15). Match any explicit override to verified modem
settings; zero gap is retained for controlled negative tests or a modem whose
packetization has independently been verified not to need it.

Default builds explicitly pass `RFBOARD_LORA_SCHEDULER=OFF` to CMake, including
when reusing a build directory that previously selected LoRa. Select
`python3 build.py --radio-mode lora` only for the legacy LoRa hardware. The
GS/RRLS production worker uses independent RX and TX handles and does not
consult the legacy uplink grants or emit scheduler handshakes. A retained
serial framing boundary is not an uplink slot.

The same long-packet fixture now measures 173.7 ms with all 192 transport probes
delivered in order and no FIFO loss. A permanent negative control disables only
the boundary and reproduces 5.11 seconds. The fixture also runs against Renode's
actual virtual clock. These raw transport checks complement the real Mesh/SDK
reliable-command campaign; they do not replace physical command/receipt tests.

## Startup modem check

Once per boot the board checks its own RFD900x against
`config/rfd-profile.json` and repairs local drift (S6, S11, S13, RTSCTS),
matching registers by the names the modem reports in `ATI5`. It runs at boot,
before CAN and the SEDSnet router start, only from a restored Startup or Idle
(or no restored phase), and holds the radio only for the check itself (about
3 s, 10 to 14 s if it writes, at most 16 s). A boot of an image that already
verified the profile skips it. Link-wide registers
are written only with `--rfd-profile-rolled-out`. Select the mode with
`build.py build --rfd-modem-check default|skip|verify|fix` (default: fix;
skip for `SEDS_FIRMWARE_SIM_TEST=1`). The result is in BOARD_HEALTH words 13,
15 and 22 and is shown in the ground station's Connectivity → Radio modem
card. Details: GroundStation26 `docs/backend/rfd-modem-check.md`, phase 2.

The modem driver (`Core/Src/rfd_modem.c`, `Core/Inc/rfd_modem.h`) is portable
and application independent: it takes byte I/O, a clock and a gate callback
(`rfd_gate_fn`) and fills an `rfd_report_t`. RF's policy lives in the port
(`Core/Src/rfd_modem_port.c`, `Core/Inc/rfd_modem_port.h`): the gate
`rfd_flight_state_safe` (Startup and Idle only) and `rfd_status_words`, which
packs the report into BOARD_HEALTH words 13, 15 and 22.

`tests/test_rfd_modem_hold_gate.py` builds the real port and driver on the
host and replaces the port's `rfd_modem_run` call with a stub by compiling
`rfd_modem_port.c` alone with `-Drfd_modem_run=rfd_modem_run_stub`. It needs
no GNU ld `--wrap`, so it runs with GNU ld, lld and Apple ld64 (macOS).
