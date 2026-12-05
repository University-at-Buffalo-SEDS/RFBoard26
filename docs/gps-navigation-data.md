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

## How the flight computer's estimator works

The FC (`FlightComputer26`: `Core/Src/kalman.c`, `Core/Src/estimator_thread.c`, `Core/Inc/fcconfig.h`)
estimates altitude and vertical velocity with **two Kalman filters, one per half of the flight**, and a
state machine that decides the phase and fires the parachutes from those estimates.

```
IMU (gyro+accel) ─┐                      ┌─ Ascent EKF  (Armed → Apogee) ─┐
Barometer 25 Hz ──┼─► plausibility ─────►┤        switch at Apogee        ├─► 8-step history ─► state machine ─► drogue / main
GPS_NAV 4 Hz ─────┘   (gates, silence)   └─ Descent KF  (Apogee → end) ───┘                   (+ vigilant, backup timer, break-up)
```

**Scheduling.** Ascent: each IMU pair runs the filter's predict, the next barometer sample (every 40 ms)
its update and then the state machine, so the filter steps at about 25 Hz. Descent: each fresh barometer
sample runs one predict + update step; a GPS fix also runs a step when the barometer has been silent for
200 ms. Every step's estimate goes into an 8-entry ring, `svec(0)` (newest) to `svec(7)` (280 ms
earlier), and every phase test compares entries of that ring.

**Stage 0, on the pad.** At Postinit the accelerometer gives roll and pitch from gravity (yaw 0), stored
as a quaternion: the starting attitude for integrating the gyros. Launch runs `ascent_initialize`.

### Stage 1: ascent filter (Armed → Apogee)

* **State** (6): altitude above the pad *h*, vertical velocity *v*, accelerometer bias *b_az*, gyro biases
  *b_gx, b_gy, b_gz*. The attitude quaternion is propagated alongside, outside the state and covariance.
* **Predict** (per IMU pair): remove the gyro biases and integrate the quaternion one first-order step,
  `q ← q + ½·dt·Ω(ω)·q`, renormalized; rotate the body acceleration into the vertical with the attitude's
  third rotation row, `a_vert = r13·ax + r23·ay + r33·az`; then `h ← h + dt·v`,
  `v ← v + dt·(a_vert − b_az − g)`; covariance `P ← F·P·Fᵀ + Q` with F the identity plus `F[h][v] = dt`.
* **Update** (per barometer sample): scalar, `y = h_baro − h`, `K = P·Hᵀ/(H·P·Hᵀ + R)`, H = [1 0 0 0 0 0],
  `x ← x + K·y`, `P ← (I − K·H)·P`. Velocity is corrected through the h–v covariance the dt term builds.
* **Tuning:** Q = 0.01 (h), 0.01 (v), 1e-7 (b_az), 1e-10 (gyro biases) per step; R_baro = 0.1 m²
  (barometer trusted to ~0.3 m); biases start at 0 unless set from the station.
* **What it amounts to:** a two-state altitude/velocity filter, the IMU driving the prediction and a
  tightly trusted barometer correcting it.
  * *The bias states never change*: F has no velocity-to-bias (or attitude-to-gyro-bias) term and Q is
    diagonal, so their covariance with altitude stays exactly zero and their gain is zero. In every replay
    the bias stayed 0.000000.
  * *It follows the barometer, errors included*: with R = 0.1 m², transonic/port pressure error drags the
    estimate (up to 59 m in the stress flight below).
* **Barometer unusable** (implausible jump, repeat at speed, outside a 150 m gate when suspect, or silent
  200 ms): the update is skipped and the filter dead-reckons on the IMU, re-seating on the last clean step
  when the barometer has just been judged bad. With a silent IMU the step uses the barometer alone.

### Handover at Apogee

`descent_initialize` switches filters: altitude and velocity carry over, the covariance resets to fixed
values, and the IMU is turned off for the rest of the flight.

### Stage 2: descent filter (Apogee → Recovery)

* **State** (4): GPS longitude and latitude offsets from a reference fix (deg), altitude, vertical velocity.
* **Model:** constant velocity, `h ← h + dt·v`, velocity and offsets random walks; `P ← A·P·Aᵀ + Q`.
* **Measurements** (3, H = [I₃ | 0]): the GPS offsets and an altitude. Velocity is never measured; it is
  inferred from how the altitude moves.
  * normal: barometer altitude (R = 0.05 m²), offsets from the latest fix (R = 1.2);
  * barometer out and a fresh GPS fix: GPS MSL altitude minus the site, with that update's variance raised
    to v_acc² from GPS_NAV (never below the barometer's). Fresh = read within 2 s, altitude moved within
    2 s, v_acc ≤ 100 m (unknown passes);
  * neither: hold the prediction, descending from the last trustworthy altitude at a conservatively fast
    rate (`deploy_backup.h`).
* **Tuning:** Q = 0.001 (offsets), 0.01 (h), 0.01 (v) per step; initial P 0.01 / 1 / 1.
* **What it amounts to:** velocity changes only as altitude innovations accumulate, so it **lags real
  changes in descent rate by about a second**: at apogee and when the main opens (charts below).

### Flight state machine

A passing step adds one to a confidence count, a failing one subtracts one (past two it is reported as a
filter deviation); the phase advances at the required count. Velocity checks are on by default.

| From → to | Test (all must hold) | Samples | Action |
|---|---|---|---|
| Armed → Launch | \|v\| ≥ 20 m/s and rising over the last 4 steps | 3 | launch clock |
| Launch → Ascent | \|v\| ≥ 30 m/s, rising vs 3 steps ago; altitude rising | 3 | |
| Ascent → Coast | v below its value 6 steps ago, ≥ 3.5 s after Launch | 3 | |
| Coast → Apogee | \|v\| ≤ 4 m/s now and 2 steps ago; a trusted apogee source | 4 | switch to descent filter |
| Apogee → Descent | v ≤ −4.25 m/s; altitude falling across the history | 4 | **drogue** |
| Descent → Reefing | altitude ≤ 457.2 m (1500 ft) and falling | 3 | **main** |
| Reefing → Landed | altitude ≤ 60 m, \|v\| ≤ 1 m/s, steady | 36 | |
| Landed → Recovery | 5 s after Landed | – | report position |

Around them: **plausibility** (`sensor_plausibility.h`) judges the barometer and IMU and hands apogee to
the barometer when the filter velocity is untrusted; **vigilant mode** forces Apogee if altitude has
clearly been falling; the **backup drogue timer** (`deploy_backup.h`) fires the drogue 30 s after Launch
if nothing has; the **break-up detector** (`rud_detect.c`) stops automatic deployment from Launch to Coast.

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

### Simulated flights: true apogee against detected, and the filters against truth

The FC's real estimator (`tools/igt_replay_host.py`, with a trace of every filter step) on the committed
integrated-ground-test flights, against the flight-profile model's true trajectory. Times are seconds
after T0 (ignition at 10 s). The PDF has the same charts with captions:
[`gps-nav-and-fc-estimator.pdf`](gps-nav-and-fc-estimator.pdf).

![Nominal flight: altitude and vertical velocity, truth against the FC filter](figures/gps-nav/nominal_10k_flight.svg)

![Around apogee: true apogee, the FC's Apogee state and drogue](figures/gps-nav/nominal_10k_apogee.svg)

| Flight | True apogee | FC Apogee state | Drogue fired | True / FC peak altitude |
|---|---|---|---|---|
| Nominal 10k | T+36.58 s | 36.40 s (−0.18) | 37.92 s (+1.34) | 3047.7 / 3045.9 m |
| High wind | T+36.44 s | 36.28 s (−0.16) | 37.76 s (+1.32) | 3017.4 / 3015.6 m |
| Kalman stress | T+36.56 s | 36.36 s (−0.20) | 37.76 s (+1.20) | 3039.1 / 3039.1 m |

Where the nominal flight's 1.34 s to drogue goes: 0.44 s for true velocity to reach −4.25 m/s (the
threshold itself), 0.78 s of descent-filter velocity lag (it reaches −4.25 m/s at T+37.80 s against
T+37.02 s for truth), 0.12 s of confirming samples. The rocket falls about 9 m in that time.

![Filter error against truth, nominal flight](figures/gps-nav/nominal_10k_error.svg)

| Flight | Altitude RMSE ascent / descent | Velocity RMSE ascent / descent | Max velocity true / FC | Main (FC / true altitude) |
|---|---|---|---|---|
| Nominal 10k | 4.2 / 1.4 m | 1.6 / 1.2 m/s | 219.4 / 221.4 m/s | T+140.84 s (454.9 / 452.6 m) |
| High wind | 4.1 / 1.3 m | 1.5 / 1.3 m/s | 218.1 / 220.7 m/s | T+140.88 s (455.3 / 452.9 m) |
| Kalman stress | 28.0 / 2.2 m | 7.4 / 1.5 m/s | 219.0 / 230.4 m/s | T+140.96 s (455.4 / 452.4 m) |

The stress flight (noisy barometer, Mach/port error, outliers, a false-descent step before apogee, large
ejection spikes): apogee and drogue within 0.05 s of the nominal timing; the filter follows the Mach error
through boost (up to 59 m, 18 m/s); the false-descent step is rejected by the history tests.

![Stress flight around apogee](figures/gps-nav/early_apogee_noise_apogee.svg)

![Stress flight filter error](figures/gps-nav/early_apogee_noise_error.svg)

Barometer silent from T+45 s, descent carried by GPS_NAV altitude: the main fires at T+140.92 s with a
3 m or a 30 m v_acc, 0.08 s after the healthy run. With the 30 m fix the estimate undershoots by up to
24 m just after the main opens (velocity lag, gentle correction), which only delays Landed.

![Barometer out in descent, GPS v_acc 3 m and 30 m](figures/gps-nav/baro_out_descent.svg)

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

**Would GPS help apogee detection?** Not as the trigger. In the replays the ascent filter already enters
Apogee within 0.2 s of true apogee; the delay to the drogue (1.34 s) is the −4.25 m/s threshold (0.44 s)
plus the descent filter's velocity lag (0.78 s), which is a filter fix, not a sensor gap. GPS NAV-PVT is
4 Hz, arrives 100-300 ms late over CAN, and may drop out in boost. Where it helps:

* **Ascent:** bounding the barometer's Mach/port error (the filter follows it, up to 59 m in the stress
  flight) and making the accelerometer bias observable. This is the main value.
* **Around apogee and in descent:** the rocket is slow, so vel_d is accurate there. As a velocity
  measurement in the descent filter it removes most of the lag at apogee and main opening, and it is
  the best velocity source when the barometer is out.
* **As a cross-check:** vel_d agreeing that the rocket is falling can confirm Descent; it must never
  fire a deployment on its own.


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
   `F[1][2] = -dt` (velocity to b_az; state order h, v, b_az, b_gx, b_gy, b_gz) and review Q together with step 2, verified by replay.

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
