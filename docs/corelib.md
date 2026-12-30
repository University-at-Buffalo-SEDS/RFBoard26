# SEDS CoreLib on the RF Board

RFBoard26 takes [SEDS CoreLib](https://github.com/University-at-Buffalo-SEDS/seds-corelib),
the shared application code of the SEDS boards, after the PowerBoard26 pilot.
It uses CoreLib v0.1.1, pinned by commit
`19e854fc985ec19355682ad91b678d36b40530c6` in `cmake/seds_corelib_fetch.cmake`,
the same way as LaunchCore: the checkout is cached in
`.deps/seds-corelib-<commit>/` (it survives `build.py clean`, and with that
commit there no network is needed), and a cached checkout at any other commit
is fetched again. `-DFETCHCONTENT_SOURCE_DIR_SEDS_CORELIB=/path` builds
against a local CoreLib checkout instead.

CoreLib is built with the board's toolchain and flags (it is added after
SEDSnet and `TELEMETRY_ENABLED`), only with the modules below, and with
`SEDS_CORE_FAIL_REPORT=OFF` (a failure is the returned status; no text tables).
The release link is LTO, so the static library is archived with `gcc-ar`
(CMake's IPO property on `seds_corelib`); everything CoreLib contributes is
inlined into the board's functions. Without telemetry (`--no-telemetry`) only
CoreLib's include path is used.

## Where the code lives now

| was in this repository | now | this board's name for it |
|---|---|---|
| the two unchecked `(void)seds_dtype_set_scheduling_class(..., -1)` lines in `telemetry_configure_timesync_locked()` | CoreLib SAFETY `seds_core_declare_safety_types()` with the table `k_telemetry_safety` in `telemetry.c`, called by service `TELEMETRY_SERVICE_SAFETY` | `telemetry_declare_safety_locked()` |
| `payload_compress_threshold = SIZE_MAX` and `batch_max_delay_ms = 0` in `init_telemetry_router_locked()` | CoreLib SAFETY `seds_core_tuning_no_batch(true)`, still before `seds_router_new_with_memory()` | the board keeps its own `reliable_retransmit_ms = 550` / `reliable_max_retries = 8` read-modify-write just before it |
| `network_stamp.h` (48-bit stamp key, 0 = none) | CoreLib STAMP `seds/core/stamp.h` | `network_stamp.h` keeps `network_stamp_key/epoch/ms`, `NETWORK_STAMP_OF`, `NETWORK_STAMP_MS_MASK` as macros |
| `board_temperature_math.h` | CoreLib HEALTH `seds_core_temperature_convert()` / `seds_core_temperature_pack()` | `board_temperature_math.h` keeps `board_temperature_convert/pack` as macros |
| `log_error_impl[_locked]()` behind `log_error_{a,}synchronous()` (and the `asyncronous`/`syncronous` spellings), `print_telemetry_error()` | CoreLib LOG `seds_core_log_error_v()`, `seds_core_print_error()`, bound at build time by `Core/Inc/board_corelib_port.h` (`SEDS_CORE_PORT_HEADER`): router `g_router.r` made by `init_telemetry_router()`, lock `telemetry_router_enter/leave()`, sink `rf_printf` to stdout, type `SEDS_DT_TELEMETRY_ERROR` (SEDSnet's built-in 0) | the same five names in `telemetry.c` as thin wrappers |
| BOARD_HEALTH words 0..4 and the TLSF words 7..10 with flag bit 0 in `board_health_poll()` | CoreLib HEALTH `seds_core_health_begin()`, `seds_core_health_put_tlsf()` | word 6 (watchdog mask, service faults, time-sync health), words 11..23 (CAN and UART drops, RFD modem check, radio TX timing) and the board flags stay in `board_health.c` |

The stamp layout was already CoreLib's (epoch in bits 48..63, ms in bits
0..47, 0 for a zero or out-of-range stamp), byte for byte, so the stored
marks (recovery floor, command cutoff, last applied stamp) read the same.

## The error log

The error string frame is unchanged: the same 513-byte format buffer, the
length clamped to 512 (the fix of fda2923 is CoreLib's too), sent with
`seds_router_log_string_ex(router, SEDS_DT_TELEMETRY_ERROR, ...)`, queued for
the asynchronous names and at once for the synchronous ones, under the
router mutex, with the router made on first use. CoreLib 0.1.0 refused type 0
and would have dropped every string; 0.1.1 sends the bound type as given.
`print_telemetry_error()` writes `Error: <SEDSnet's text>\r\n` with
`rf_printf` as before (nothing in a release image without the USB console);
two corner cases differ: the text is cut at 95 bytes (SEDSnet 11.0's longest
is 21), and if SEDSnet cannot produce the text the result is returned without
the old follow-up TELEMETRY_ERROR frame. Nothing in this board calls these
functions today, so the release image contains none of them; they stay for
code that reports errors. `tests/test_corelib_log_router.py` sends through
the actual wrappers into a real host SDK router and checks the frame its side
emits is type 0 with the text; `tests/test_error_format_bounds.py` checks the
clamp under ASan against CoreLib's `log.c` built with the board's port header.

## The safety types

`k_telemetry_safety` declares **ABORT and FLIGHT_COMMAND** urgent, the same
two types as before, ABORT first. VALVE_COMMAND and ACTUATOR_COMMAND are not
declared: under SEDSnet 11.0 an urgent type is scheduled at 255 instead of
its schema priority in this board's queues, a scheduling change left for the
SEDSnet 11.1 bump.

CoreLib checks every type before declaring any (an unknown type declares
none; a full urgent table keeps those declared before it) and checks every
SEDSnet result. **On a failure the board keeps running**: the declaration is
an optional service like time sync or OTA. `telemetry_start_services_locked()`
runs it first, before time sync (the order the two lines always had), and a
failure

- prints `Error: failed services 0x10 (<result>)` (`rf_printf`, debug builds),
- sets bit `0x10` of `g_telemetry_service_faults`, sent in BOARD_HEALTH word 6
  bits 16..23 (so word 6 bit 20), and fails the simulator qualification (its
  `service_faults` probe must stay 0),
- is retried every `TELEMETRY_SERVICE_RETRY_MS` (5 s) until it succeeds; the
  CAN<->radio relay, discovery and BOARD_HEALTH keep running meanwhile.

`seds_core_safety_failed_type()` names the type it stopped at (debugger).
`tests/test_corelib_safety.py` runs the actual table and declaration with
CoreLib's `safety.c` on the host SDK (a refusal, then exactly ABORT and
FLIGHT_COMMAND); `tests/test_router_lifecycle.py` (case `10`) shows the relay
staying up, the fault bit set and the retry clearing it.

The ground station labels and alerts on word 6 bit 20 per board; RF has to be
added to its list before an RF refusal is shown by name.

## Not moved yet

- **ROUTER**: not a drop-in. RF is a time source with GPS UTC and keeps its
  time-step policy (`timesync_step_policy.h`) and its router lock with owner
  tracking.
- **CRC32**: CoreLib's unit stays off the fast path until its self-test passes
  and drops the board's split-call test; a behaviour change, so it is its own
  later step.
- **PERSIST**: new in CoreLib; the board's `persistent_store` records are not
  replaced by CoreLib 0.1.1.

## Tests

`tests/corelib_src.py` finds the pinned CoreLib checkout (or
`SEDS_CORELIB_DIR` / `FETCHCONTENT_SOURCE_DIR_SEDS_CORELIB`) and clones the
pinned commit into `.deps/` when no build has fetched it yet. Host tests that
compile board sources take `-I corelib_include()`; tests that read moved code
read `corelib_src("safety.c")`; fixtures that paste
`network_stamp.h` get CoreLib's `stamp.h` first (`tests/network_stamp_model.py`).
