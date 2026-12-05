# GPS navigation data (GPS_NAV)

The RF board reads the u-blox NEO-M9N's binary **UBX NAV-PVT** message instead of NMEA and publishes a
new type, **GPS_NAV**, with velocity, accuracy and fix quality at the receiver's rate. The flight
computer uses the fix age and accuracy to decide which fixes it trusts; the ground station gets the
same packet. **GPS_DATA is unchanged** (3 floats) and still carries the FC's Recovery reports.

The writeup with the FC estimator in depth and the simulated-flight charts is
[`gps-nav-and-fc-estimator.pdf`](gps-nav-and-fc-estimator.pdf) (also in FlightComputer26/docs).

## Receiver configuration (`Core/Src/neom9n_config.c`)

`GPS_CONFIG_ROCKET_SAFE`, applied at boot in RAM only (CFG-VALSET, one key per step, one deadline for
the whole attempt):

| Step | Key | Value |
|------|-----|-------|
| dynamic model | CFG-NAVSPG-DYNMODEL | 8, Airborne <4g |
| measurement rate | CFG-RATE-MEAS / NAV | 250 ms (4 Hz), 1 |
| UBX out on SPI | CFG-SPIOUTPROT-UBX | 1 |
| NAV-PVT on SPI | CFG-MSGOUT-UBX_NAV_PVT_SPI | 1 |
| NMEA GGA/RMC/GNS/GLL/GSA/GSV/VTG on SPI | CFG-MSGOUT-NMEA_ID_*_SPI | 0 |

NAV-PVT is enabled **before** the NMEA outputs are switched off. A configuration that stops early
(no ACK, the shorter 1 s budget of an SPI recovery) leaves NMEA on, never nothing.

Airborne <4g is the most dynamic model the M9N has. u-blox's airborne models are documented with
limits around 4 g and roughly 100 m/s vertical speed (check the current M9N integration manual): past
them the receiver reports no fix. **Expect GPS loss during boost and fast ascent**; consumers must treat
GPS as intermittent in flight.

## Reading (`Core/Src/neom9n.c`)

`receive_nmea()` syncs on `$` (NMEA) or `0xB5 0x62` (UBX):

* **NAV-PVT** (class 0x01, id 0x07, 92 bytes) is read whole, Fletcher-checked and applied by
  `gps_parse_nav_pvt()`. Any other UBX frame (ACKs) is skipped whole so its payload cannot fake a sync.
* A fix is `gnssFixOK` with fixType 2 (2D), 3 (3D) or 4 (GNSS+DR). Date/time count only with
  validDate and validTime; milliseconds come from iTOW (aligned to the UTC second).
* **NMEA fallback:** if the receiver still sends NMEA (factory configuration, a failed or partial
  config, the firmware simulator's model), GGA/RMC are parsed as before, but only while no NAV-PVT has
  arrived for `GPS_PVT_FRESH_MS` (2 s), so a GGA never overwrites a NAV-PVT fix. Under NMEA, velocity
  and accuracies are unknown (see the packet below).

## Packet

**GPS_NAV**, a new type (automatic SEDSnet identity from the name: 238278026), same endpoints as
GPS_DATA (station, SD card, FC), unreliable, **11 x float32**:

| idx | field | unit | value |
|---|---|---|---|
| 0 | lat | deg | NAV-PVT lat |
| 1 | lon | deg | NAV-PVT lon |
| 2 | alt | m | MSL (hMSL) |
| 3-5 | vel_n, vel_e, vel_d | m/s, NED, down positive | NAV-PVT |
| 6 | h_acc | m | NAV-PVT hAcc |
| 7 | v_acc | m | NAV-PVT vAcc |
| 8 | s_acc | m/s | NAV-PVT sAcc |
| 9 | fix_type | 0, 2, 3, 4 | NAV-PVT (0 if gnssFixOK clear) |
| 10 | num_sv | count | NAV-PVT numSV |

* **-1 = unknown.** Velocities are valid only when `s_acc >= 0`. Under NMEA the RF board sends
  velocities 0, accuracies -1, fix_type 3.
* **Timestamp:** the packet is stamped with the network time at which the RF board read the fix from
  the receiver (`log_telemetry_asynchronous_aged`). Receivers compute `fix age = network now - stamp`
  in the same clock. The receiver's own output latency (tens of ms) is not included.
* **Rate:** one packet per new fix, at most `RF_GPS_DATA_RATE_HZ` (default 4, build option) on CAN;
  1 Hz on the radio (below).
* The RF board sends GPS_NAV only while it has a fix (fix_type >= 2), and **no longer sends
  GPS_DATA**. The FC still sends **GPS_DATA** (3 floats: filtered position, altitude above the launch
  site) in Recovery, unchanged.

### Why a new type, and which boards need new firmware

SEDSnet learns *compatible* schema additions at runtime: a node announces a type it registered, and
routers and relays forward it without a compiled copy ("A gateway does not need a compiled copy of a new
application's schema to forward it"). Changing the layout of an existing type is *incompatible*: nodes
would hold conflicting definitions, so every board would need the new schema at once. SEDSnet's own
guidance is a new wire name for a new layout.

So only the producer and the consumers carry GPS_NAV in their schema:

* **RF board** (sends it) and **FC** (decodes it): new firmware.
* **Ground station** (decodes it): software update.
* **Gateway, valve, power, actuator, DAQ, H7 boards: no change, no reflash.** They learn GPS_NAV from
  discovery and relay it. (The DAQ's SD logger receives it as a learned type.)

The FC also still accepts GPS_DATA from an RF board running older firmware (accuracy then unknown),
so the RF board and FC can be flashed in either order.

### Radio budget: unchanged

A type goes to every endpoint in its schema, and SEDSnet cannot limit one send to the FC. So the radio
transmit path thins GPS instead (`radio_gps_thin`, `Core/Src/radio.c`): **per sender and type, at most
one GPS_NAV or GPS_DATA frame per `RF_RADIO_GPS_PERIOD_MS` (1000 ms) goes on air**. CAN to the FC carries
every fix (4 Hz). The station therefore gets the RF board's GPS at 1 Hz as before; the payload grew
from 12 to 44 bytes (about +32 B/s, ~0.3 kbit/s of the 30 kbit/s budget in `rfd900-air-budget.md`).

* The RF board's own fixes and the FC's Recovery reports relayed through this board are separate
  senders, thinned separately: neither starves the other.
* Both types are unreliable and latest-value; a thinned frame is simply not sent (`g_radio_gps_thinned`
  counts them).
* Frames whose type is not visible (side-transport, compact) are never thinned.
* Test: `tests/test_radio_gps_thinning.py`.

## Consumers

**Flight computer** (`FlightComputer26`, `Core/Src/sensor_thread.c`, `estimator_thread.c`):

* Accepts GPS_NAV (44 bytes) and, from older RF firmware, GPS_DATA (12 bytes, accuracy unknown);
  **2D or no-fix packets are not used** (2D holds its altitude).
* Stores the navigation fields (`g_gps_nav`) and the **fix read time** (`g_gps_fix_ms`): the packet
  stamp converted to local time in the sensor thread (the router callback must not take the router
  again); without network time or with an implausible age (> 10 s), arrival time.
* The estimator's GPS freshness (`gps_trusted`, 2 s) now uses the fix read time instead of the
  packet-arrival timer, and refuses fixes with `v_acc > GPS_MAX_VACC_M` (15 m).
* The pad barometer anchor ignores fixes with `v_acc > BARO_GPS_MAX_VACC_M` (8 m).
* Unknown accuracy (-1, NMEA) passes both gates: behaviour then matches v1.
* The ascent filter still does not use GPS (see "Next" below).

**Ground station** (`GroundStation26`): GPS_NAV in its schema; it is treated as the RF board's rocket
fix wherever RF GPS_DATA was (antenna, map track, flight phases, recovery). Recordings from before this
change, with RF GPS_DATA, keep working. The simulated RF board emits GPS_NAV.

## Verification

**Host tests.**
* RF: `tests/test_gps_nav_pvt.py` (the real driver against a fake SPI: every field, checksum, skipped
  frames, unusable fixes, NMEA ignored while NAV-PVT flows, NMEA fallback),
  `tests/test_radio_gps_thinning.py` (1 Hz per sender on air, other types untouched),
  `tests/test_gps_config_budget.py` (the longer configuration inside its deadline).
* FC: `tests/test_packet_alignment.py` (GPS_NAV and GPS_DATA at every byte alignment, 2D refused),
  `tests/test_ground_test.py` (fix age from the stamp, replayed fixes).

**FC host replay** (`tools/igt_replay_host.py`, Linux `gcc -m32`; the real estimator through the five
`GroundStation26/test-data/igt` flights, all phases). `IGT_SILENT=baro:<t0>:<t1>` silences the
barometer (descent GPS fallback); `IGT_GPS_VACC=<m>` sets the replayed fixes' vertical accuracy.

* GPS and barometer healthy: identical to the previous firmware on all five flights.
* Barometer out in descent: the main fires within 0.25 s of the healthy run at every reported accuracy
  from 3 to 60 m (and unknown). A first version that *refused* fixes worse than 15 m fired the main
  about 12 s early (dead reckoning drifted low); fixes are now weighted by their accuracy instead.
  Landing is detected later with coarse fixes (up to ~10 s at 60 m): the estimate is smoother.

**Firmware simulation** (native bay on a Linux machine: every board's real firmware, the station's
flight model, `GroundStation26/tools/firmware_sim_e2e.py --mode hitl`):

* Full flight (fill, Armed, Launch, Ascent, Coast, Apogee, Descent, Reefing, Landed, Abort readback):
  all checks pass, apogee about 2.1-2.2 km, drogue ~T+23 s, main ~T+91 s.
* The receiver is configured for NAV-PVT; the station gets GPS_NAV at 1.0 Hz with accuracy and
  velocity (vertical velocity from -190 m/s climbing to +25 m/s under drogue); the FC gets every fix
  (GPS interval about 260 ms).
* With `gps_air4g_dropout`: one 14 s GPS gap from liftoff (boost, then 2 s reacquisition); flight and
  deployments unchanged; the FC's "delayed GPS" warning covers exactly the gap.

The simulation found three problems, all fixed:

1. SEDSnet telemetry reaches the radio through `radio_uart_send_bytes_priority`
   (`radio_uart_enqueue_sedsnet_parts`), not `radio_uart_enqueue_frame`: the GPS thinning now runs in
   both.
2. `ubx_send_message` reads 50 bytes after each frame; a receiver that ACKs within them (the
   simulator's, possibly a real one) had its ACK discarded, so the configuration stopped at its first
   step and the receiver stayed on NMEA. The ACK/NAK seen in that read is now used. This predates
   GPS_NAV.
3. The FC's `GPS_DELAY_MS` was 200 ms, shorter than any fix interval, so "delayed GPS" fired almost
   continuously; it is now 2 s (the estimator's GPS freshness).

## Next: GPS in the flight filter (not done)

Recommended order, each step only after the previous one is verified on recorded and simulated flights:

1. **Ground station first**: use GPS_NAV velocity and accuracy in the live trajectory prediction and
   the winds-aloft estimate (no firmware risk).
2. **Ascent filter**: add GPS vertical velocity (vel_d, weighted by s_acc), then altitude (weighted by
   v_acc), as delayed measurements: propagate the fix to the current step using the fix age, or keep a
   short state history and apply the update at the fix time. Innovation gate (e.g. 3 sigma) and fix
   gating (fix_type 3/4, fresh, accuracy bounds). Never let GPS alone trigger apogee; keep the
   barometer/IMU logic as the authority and use GPS to bound drift through the transonic region and the
   coast.
3. **Bias observability**: the ascent filter's transition matrix has no velocity-to-accelerometer-bias
   term (`F` only sets `F[0][1] = dt`), so the barometer never corrects the bias states. Add
   `F[1][5] = -dt` (and review Q) together with step 2, verified by replay.

### For the upcoming flight computer

* Treat GPS as a **separate, timestamped, intermittent sensor** from the start: a measurement queue
  with the fix's network time, consumed by the filter at that time (state history / fixed-lag
  smoothing), not "latest value".
* Prefer a **direct receiver** on the FC (UART/SPI with PPS) if the board allows: no CAN hop, PPS-aligned
  time, NAV-PVT at 10-25 Hz without any radio cost. Keep the RF board's receiver for recovery tracking
  and as a backup.
* If GPS stays on the RF board, keep the pattern used here: full rate on CAN, thinned on the radio
  (or an FC-only CAN type if the schema ever supports link-local types cleanly).
* Choose a receiver and configuration rated for the vehicle's dynamics (acceleration, velocity,
  altitude limits) and log the receiver's own status (fixType, flags, accuracies, numSV) on the SD card
  for post-flight analysis of GPS loss.
* Design the filter state with horizontal position/velocity from the start (3D), not just vertical, so
  GPS horizontal data and wind estimation feed the same estimate the ground station predicts from.

### GNSS receiver on the new board: Quectel LC29H

The upcoming board uses a **Quectel LC29H** instead of the u-blox NEO-M9N. The packet is receiver
neutral: the new board's driver fills the same GPS_NAV fields from the LC29H's own messages, and sends
-1 for anything the receiver does not report, so the FC and station code do not change.

To check against Quectel's LC29H documents (hardware design guide, GNSS protocol specification) before
the schematic and driver are final; none of this is verified here:

* **Messages:** which output gives **vertical velocity and position/velocity accuracy** (standard NMEA
  has no vertical velocity; GST carries position error estimates). If Quectel has a proprietary PVT
  sentence for the LC29H, prefer it, as NAV-PVT is preferred on the M9N.
* **Rate and dynamics:** the maximum fix rate of the variant chosen, and its dynamic and export limits
  (acceleration, velocity, altitude): plan for GPS loss in boost, as on the M9N.
* **Interfaces:** UART (and I2C); whether there is any USB. The update connector follows from that.
* **Firmware updates:** Quectel's update tool and procedure (and whether the protocol is public);
  which pins select boot/download mode and reset.

Wiring to plan for regardless:

* the receiver's **UART to an MCU UART** (data), plus a way to reach it for updates: a separate
  connector (UART header for a USB-serial adapter, or the receiver's USB if it has one) or an MCU
  passthrough mode;
* **RESET** and the **boot/download-mode pin** to the MCU or test points, so a failed update can be
  recovered;
* **1PPS** to a timer input, for fix timing;
* report the receiver's **firmware version** to the station at boot (the LC29H's version query), as
  planned for the M9N with UBX-MON-VER.

### NEO-M9N firmware (current RF board)

The M9N's firmware (u-blox SPG releases) is updated with u-blox's tool (`ubxfwupdate` / u-center,
**Windows only**; a Windows VM works from macOS/Linux); the protocol is available only under NDA, so
the STM32 does not update it. Its SAFEBOOT and RESET pins are not routed to the MCU on this board.
