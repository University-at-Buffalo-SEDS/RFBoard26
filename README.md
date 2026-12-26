# RFBoard26 firmware

**Firmware design** · [SDD (PDF)](docs/RFBoard26-SDD.pdf) · [Editable source](docs/sdd/README.md) · [Overleaf ZIP](docs/RFBoard26-SDD-Overleaf.zip)

RFBoard26 targets the STM32G491 and bridges the avionics CAN-FD network to the
RFD900x radio link. The two links are separate SEDSNet router sides; SEDSNet
discovery and learned subscriptions select routes, so the board does not
manually fan out application packets. The radio UART runs at 115200 baud. The
radio side relies on the RFD900x link's acknowledgement/retry mechanism;
SEDSNet hop acknowledgements remain disabled there to avoid nested retry
queues, stale managed-variable delivery, and application-traffic starvation.

Telemetry publication is configured at compile time with `RF_TELEMETRY_RATE_HZ`
in `Core/Inc/telemetry_rate.h` (default: 1 Hz). Set a whole-number rate from
1 to 1000 Hz and rebuild/reflash the board. Actual throughput is limited by
sensor acquisition and link capacity; this is not a network variable.

CMake fetches rolling SEDSNet `main` and SEDS LaunchCore 4.0 (pinned commit). Neither dependency is
a submodule. LaunchCore generates the linker scripts from
`Bootloader/board_config.h`, packages Slot A firmware, and reserves its approved
persistent-data and delta-update regions.

The bootloader is a LaunchCore 3.0 signing bootloader: it runs only images
signed with the team key (`keys/seds-signing.pub`), so `./build.py build`
signs the image and asks for the key passphrase; `--no-sign` builds a bench
bootloader instead. The 24 KiB bootloader region moved slot A to `0x08006000`:
boards on the old layout need one wired factory flash. See
[docs/launchcore-security.md](docs/launchcore-security.md).

## Build and flash

```sh
./build.py build --release
./build.py flash --release --method dfu
```

A factory flash (the default `--image factory`) also erases the board's
LaunchCore persistent store, so records from an older flash layout cannot
survive into the new image and block the store. It wipes the cached flight
state, boot identity, recovery floor, commissioning record, the underglow
setting and the RFD modem check marker. With `stm32prog-cli` and `st-flash`
(1.8.0 or newer) only the store pages are erased. `dfu` cannot erase a page
range, so it mass-erases the whole chip (including the OTA delta region) before
writing the factory image. `st-util` and `stlink-gdbserver` cannot erase and
refuse unless you pass `--keep-persist`. Pass `--keep-persist` to keep the
store, or `--erase-persist` to erase it with an app-only flash.

The default flash operation writes the complete `.factory.bin` at
`0x08000000`; use an application-only option only on a board that already has a
compatible bootloader and metadata. Run `./build.py flash --help` for all
supported methods. `./build.py clean` removes generated build output.

Console diagnostics use `rf_printf` (`Core/Inc/rf_stdio.h`). They print over
USB CDC in debug builds only; release images have no USB console, so the calls
compile out and newlib's stdio is not linked into the flight image.

OTA output uses the `.seds` extension. A delta is generated when a suitable
previous packaged image exists and fits; otherwise the package requests
LaunchCore full-image recovery.

### Power loss during a store write

A power loss during a store write does not need the store erase a factory
flash does. During the boot
phase (from `persistent_store_boot_begin` until `persistent_store_runtime_start`,
while MAIN is the only store user) every `persistent_store_init()` first undoes
a store write that a power loss cut off
(`launchcore_persist_repair_interrupted_strict` in `Core/Src/persistent_store.c`):
an interrupted provisioning, an interrupted compaction or a torn last record.
The first call is in `persistent_store_boot_begin`, before the boot identity
and the controls are checked; later boot-time callers run it again, which
changes nothing on a healthy store. After the boot phase
`persistent_store_init()` only checks (strict probe). Every value a write
reported as stored stays; the value being written is the old or the new one.
Before this the board refused its store after such a power loss until the
store was erased. The Flight Computer and the Valve and Actuator boards do the
same.

A bank that holds no journal commit (an interrupted provisioning, or bytes an
older layout left there) is erased without being refused. With no committed
bank left the store is VIRGIN, and the boot provisions boot identity 1 exactly
like a new part: there is no stored value to keep, and none is invented. A
boot-time store write that fails without a power loss can also leave a torn
record; the failed write already turned the controls off for that boot, and the
next boot-phase `persistent_store_init()` undoes the record.

Damage no interrupted write leaves (a damaged record followed by more data, a
damaged header, equal generations, read errors) is not changed and is still
refused: the controls stay off and `g_persistent_store_errors` counts it. The
reason is kept in RAM for the debugger: `g_persistent_store_boot_health` is the
LaunchCore strict health after the repair of the last boot-phase
`persistent_store_init()` (1 virgin, 2 healthy, 3 corrupt, 4 ambiguous,
0 unknown/read error), and `g_persistent_store_repairs` is 1 once any
boot-phase call repaired the store (until the next restart). Nothing reports
these over the network yet.

A record that was written completely but later fails its CRC, with only erased
flash after it, looks exactly like a torn append, so the repair drops it and
the key reads its previous value. On the STM32G4 a changed flash double word
fails the ECC check instead of reading back as a valid but wrong value, so
this is practically unreachable.

Not handled yet: a power loss while a flash double word is programmed can leave
one that fails the ECC check. Reading it raises an NMI, and `NMI_Handler` here
loops forever (the board is dead until the watchdog, if it already runs,
resets it, and the next boot reads the same word). The Flight Computer and the
Valve and Actuator boards treat such a word in a store read as damage, which
the repair above then removes.

Each boot-phase `persistent_store_init()` on a healthy store costs one strict
probe, as before; the repair writes only when it finds an interrupted write.
`tests/test_store_power_loss.py` runs the production store code over the
LaunchCore journal on a model of this store (4 KiB, two 2 KiB pages, 8-byte double-word programming), cutting power at every
program unit and erase.

## Configuration and validation

The board-owned network schema is `config/sedsnet.json`. `sim/board.json`
describes the STM32G491 memory map, GPS peripheral, and memory/network probes
used by FirmwareSimulator. The linked-system topology assembled by
`sim/run_full.py` models the avionics CAN-FD and RFD900x UART router sides.

```sh
./build.py test
./build.py test --all --release
./build.py test --all --release --ultra-soak
```

On Docker hosts that cannot create bridge interfaces (including the Jupiter
validation host), prefix the command with
`SEDS_FIRMWARE_SIM_DOCKER_NETWORK=host`. The linked test requires GroundStation
to label all seven graph nodes, attribute real payload traffic to each board,
and correlate a routed valve command with its returned state ACK.

`--ultra-soak` keeps the normal 16-second full-network test first, then adds a
separate 600,000 ms firmware-time fault/rejoin, command/ACK, and memory-leak
qualification. Commands must execute and return an ACK throughout the soak,
including its final interval.

The full suite builds firmware and OTA artifacts, checks flash/RAM and allocator
limits, boots the real ELF in the containerized simulator, injects traffic and
faults, and validates linked discovery, synchronization, managed variables,
and bidirectional routing.


## Radio TX timing in BOARD_HEALTH

The five-second `BOARD_HEALTH` report (still version 1, 24 words) carries an
RF-only block in words 16..21, which other boards use only with capability
flags 16, 32 or 128; RF leaves those flags clear. Word 16 is the tag
`0x31544652` ("RFT1"). Words 17..19 are the number of canonical SEDSNet ACK
frames whose UART DMA completed since the previous report and their mean and
maximum enqueue-to-DMA-complete time in ms. Batched ACKs are timed from their
own enqueue; a batch requeued after a DMA failure is timed from its oldest
frame. Word 20 is the highest owned radio TX queue depth (descriptors, of 12)
since the previous report, and word 21 is the cumulative stale-drop count.
Compare these with the GroundStation receive time: a fast RF departure with a
late GS arrival places the delay in the modem or air link.

## Radio turn grid, beacon and CAN egress

With network time locked (error bound at most 4 ms) RF's 200 ms air turns
sit on a network-time grid and RF sends a 6-byte turn beacon (UART command
frame `A6 5B`, payload `"RB"`, version, turn index, flags, flight state)
every turn. Repeated radio copies of one Abort or command are routed once per
second, and CAN egress other than controls/ACKs is paced to 40 frames/s.
See [docs/rfd900-air-budget.md](docs/rfd900-air-budget.md#turn-grid-on-network-time).

## Regenerating with STM32CubeMX

Open the checked-in `.ioc` file and generate with the CMake toolchain. Keep user
code enabled. The `.ioc` is the source of truth for the ThreadX and USBX pool
sizes; unit tests compare those values with the generated Azure RTOS headers so
regeneration cannot silently shrink, grow, or repartition the pools.

The top-level CMake project is board-owned and reconnects generated STM32
sources with SEDSNet, LaunchCore, its generated linker scripts, persistence, and
the simulator probes. After generation, run
`python3 build.py test --full --release` before flashing or committing.

## Hardware watchdog

[Board watchdog configuration and validation](docs/watchdog.md). Build with
`./build.py build --release --watchdog`.
Watchdogs are enabled by default and require the matching bootloader.
Use `--no-watchdog` only for a diagnostic build.

## SEDSnet build configuration

Use `python3 build.py build --release --sedsnet-ref dev` to build the current
SEDSnet `dev` commit. The same option is accepted by `test` and `flash`.
Normal builds continue to select `main`. Each branch has its own source cache;
when the network is unavailable the last usable on-disk source is retained.
The selected revision is printed during configure. An explicit CMake source
override remains local and is never fetched or reset.

### Default TLSF and compact storage

```sh
python3 build.py build --release
```

This selects the latest compatible SEDSnet `main` commit and initializes a 8192-byte,
64-handle arena before the router starts. It uses the existing allocator
pool and leaves ThreadX scheduling unchanged. Compression stays disabled.
Use `--packet-store heap` to disable the arena, including in a previously enabled build cache.
Startup fails cleanly if the reservation does not fit; router retries reuse
the arena. TLSF and compact stores are the defaults; physical hardware qualification remains separate.

TLSF allocation and compact packet stores are enabled by default in both `build.py`
and direct CMake builds. Use `--allocator threadx --packet-store heap` for an
explicit fallback; direct CMake accepts
`-DTELEMETRY_USE_TLSF=OFF` and `-DSEDSNET_COMPACT_PACKET_STORE=OFF`. ThreadX still schedules all firmware tasks.
