# LaunchCore 3.0 security model

RFBoard26 runs the SEDS LaunchCore 3.0 security model (LaunchCore
4.2.0, `543945e`, pinned in `cmake/launchcore_stm32.cmake`): the bootloader checks an Ed25519
signature on every application image it installs or boots, and trusts only
the team signing key. LaunchCore's own documents describe the model in full:
`docs/security_model.md`, `docs/key_management.md`, `docs/provisioning.md`
and `docs/migration.md` in the pinned checkout
(`build/<subdir>/_deps/sedslaunchcore-src/`).

## What the bootloader checks

- **Signing bootloader** (flight, the default build): the image header must
  be signed by a built-in key; CRC-32, SHA-256 and the signature of the slot
  are checked on every boot (`LAUNCHCORE_VERIFY_AT_BOOT`), and a slot that
  fails is not run.
- **No-sign bootloader** (bench, `--no-sign`): checks CRC-32 and SHA-256 but
  no signature, and runs signed (flight) and unsigned images alike, so bench
  boards can use the release artifacts. Never fly it.
- `strings` on the bootloader binary tells them apart:
  `LAUNCHCORE-SIGNING-ED25519` or `LAUNCHCORE-NO-SIGN-BENCH-BUILD`.

Verifier: Monocypher (`LAUNCHCORE_ED25519_BACKEND=monocypher`, about 12-16 ms per check at 170 MHz). Hashing hardware: the STM32G4 CRC unit computes the image CRC-32 in the bootloader (`crc32_stm32.c`); the application keeps the software CRC-32 (see Sizes); the G4 has no HASH peripheral, so SHA-256 stays in software.

## Team key

`keys/seds-signing.pub` is a copy of LaunchCore's `keys/seds-signing.pub`
(the same file in every board repository): key id `0x8c831a93`, fingerprint
`SHA256:931a838c8477e3bccb9dcf49d8ff39c3`. Every signing bootloader is built
with it (`LAUNCHCORE_SIGNING_PUBLIC_KEYS`), and `tests/test_launchcore_security.py`
checks its key id. The encrypted private key is not copied into this
repository: images are signed with `keys/seds-signing.lckey` of the pinned
LaunchCore checkout, or the file given with `--key-file`. Only the passphrase
is secret; see LaunchCore's `docs/key_management.md`.

## Building

```sh
./build.py build --release                 # flight: signing bootloader, signed image (asks for the passphrase)
./build.py build --release --passphrase-fd 3  # passphrase from a pipe
./build.py build --release --no-sign       # bench: no-sign bootloader, unsigned image
./build.py test --all --release            # simulator qualification (throwaway key)
```

- **Flight** (default): CMake builds the signing bootloader and packages the
  application unsigned; `build.py` then signs the image with
  `tools/launchcore_sign.py image` and rebuilds the factory image from it.
  The passphrase comes from `--passphrase-fd N`, `--passphrase-file F`
  (mode 600), `LAUNCHCORE_KEY_PASSPHRASE_FD`/`_FILE`, the OS password store
  (`tools/launchcore_keys.py remember --key-file <lckey>` in the LaunchCore
  checkout; `--no-keyring` ignores it) or the terminal prompt. The OTA
  `.seds` file is made from the signed image.
- **Python packages for signing**: LaunchCore's key and signing tools need
  `cryptography`, `argon2-cffi` and `keyring`. On first use they create a venv
  in this repository's `.venv` (git-ignored; `uv` when installed, else
  `python3 -m venv`), install LaunchCore's pinned `tools/requirements.txt`
  there and reuse it for every build tree. `LAUNCHCORE_VENV=DIR` puts it
  elsewhere. If uv's cache is not writable (a `~/.cache/uv` once created with
  `sudo`), the install retries without the cache and then with pip; fix the
  cache with `sudo chown -R "$USER" ~/.cache/uv` or `uv cache clean`.
- **Bench** (`--no-sign`): no-sign bootloader, image labelled unsigned
  (`mkimage.py --no-sign`). Bench boards run signed flight images too.
- **Simulator** (`build.py test --all`, and peers built by the network bay):
  `SEDS_FIRMWARE_SIM_TEST=1` builds trust a throwaway key that CMake creates in
  the build tree (`build/<subdir>/launchcore-test-key/`), and the image is
  signed with it, so qualification exercises the signing bootloader without
  the team passphrase. CMake refuses that key outside simulator builds.

`cmake/launchcore_signing.py` holds this logic (the same file in every board
repository).

## Flash layout

| Region | LaunchCore 2.x | LaunchCore 3.0 |
| --- | --- | --- |
| Bootloader | `0x08000000, 16 KiB` | `0x08000000, 24 KiB` |
| Slot A (header 0x200) | `0x08004000, 464 KiB` | `0x08006000, 456 KiB` |
| Vector table | `0x08004200` | `0x08006200` |
| Delta | `0x08078000, 24 KiB` | `unchanged` |
| Metadata 0/1 | `0x0807E000 / 0x0807E800` | `unchanged` |
| Persistent store | `0x0807F000, 4 KiB` | `unchanged` |

The region is 24 KiB, not the 32 KiB the other G4 boards use, to leave application flash for SEDSnet 9.0 link learning and radio FEC; the signing bootloader (20,240 B) fits with 4,336 B spare. 24 KiB is 12 of the STM32G491's 2 KiB pages (single bank), so it stays page-aligned for erase and for a WRP area (page granularity). Only the bootloader region and slot A changed; the delta region, metadata and persistent store kept their addresses. `Bootloader/board_config.h` is the source; the linker scripts, `VECT_TAB_OFFSET`, the CMake addresses, `sim/board.json` and `build.py` (which reads `board_config.h`) follow it, and `tests/test_launchcore_security.py` checks that they agree. The simulator layout gives the factory boot 1000 ms of virtual time (`factory_boot_ms`): verify-at-boot of a full slot does not fit the G4 default of 200 ms.

## Sizes (Release)

| | Before (LaunchCore 2.x, `a2f9369`) | After (3.0) |
| --- | --- | --- |
| Bootloader | 8,864 B of 16,384 (54.1 %) | 20,240 B of 24,576 (82.4 %, 4,336 B spare) |
| Application | 451,692 B of 474,624 (22,932 B free) | 449,872 B of 466,432 (16,560 B free, 96.4 %) |

The application keeps LaunchCore's software CRC-32 and is within a few bytes of its 2.x size. An application built with the CRC-unit backend (`crc32_stm32.c`, about +0.6 KB) failed the full-bay network simulation on Valve: the backend masks interrupts while it borrows the CRC unit that `Core/Src/board_crc32.c` uses for SEDSnet frames, and Valve then dropped CAN TX frames (14 rejections) and ThreadX's check of its data-acquisition thread stack failed in 4 of 5 runs. With the software CRC-32 in the application there were no rejections and that check failed in 1 of 8 runs (0 of 2 for the 2.x firmware); the remaining failure is a write into that stack array (the watermark stays at 2.9 KB free) and is an open item for the Valve firmware. The application only checks metadata and persistent records, so the software CRC costs nothing measurable; the bootloader, which checks the whole image on every boot, uses the CRC unit. With the 32 KiB bootloader region the same application left 8,368 B free in slot A; the 24 KiB region adds 8 KiB for SEDSnet 9.0 link learning and radio FEC. If the application needs more room, shrink the 24 KiB delta region (larger OTAs fall back to wired recovery). A future LaunchCore bootloader larger than 24 KiB would need another wired re-layout, or `BACKEND compact` for the verifier.

## Provisioning

This board's bootloader has no recovery link (LCRP), so it keeps no provisioning record: provisioning records are installed only over LCRP (LaunchCore `docs/provisioning.md`). SEDSnet cryptography is disabled in this firmware and no end-to-end key is compiled in today. Follow-up: if the board later gets an LCRP link (UART/USB) and SEDSnet cryptography, add a one-page provisioning region and move the E2E key into it.

## Factory flash, adoption and recovery (LaunchCore 3.0.0)

On 2026-11-30 a DAQ factory flash left the board in the bootloader: the factory
image's sequence-1 metadata record in metadata0 lost to a sequence-174 record
an older firmware had left in metadata1, which named the previous image, so
the bootloader rejected Slot A. Three changes, on every LaunchCore board:

- **A factory flash erases both metadata pages** (0x0807E000 and 0x0807E800,
  2 KiB pages 252-253) every time, and the persistent store (0x0807F000,
  4 KiB, 254-255) unless it is kept. `build.py` erases them with STM32_Programmer_CLI `-e <pages>` or `st-flash erase <addr> <size>` before writing; with DFU the store erase is a mass erase, and with `--keep-persist` the factory image's own coverage of both metadata pages clears them (dfu-util and the GDB methods erase every page they write). The factory image
  itself also covers both metadata pages, metadata1 as 0xFF
  (`mkfactory.py --metadata1-base/--metadata-size`), so any programmer that
  writes it clears a stale record. The erase ranges come from
  `Bootloader/board_config.h` through `cmake/launchcore_flash_layout.py`
  (LaunchCore's `tools/launchcore_flash_layout.py`, the same file in every
  board). An application-only flash (`--image firmware`) erases no metadata.
- **The bootloader adopts a newly flashed image.** If Slot A holds an image
  whose SHA-256 differs from the one the newest metadata record names (an SWD
  application-only flash, or a factory flash over an old record), and the
  image passes every boot check (header, slot, CRC-32, SHA-256, and the
  Ed25519 signature by the team key on a signing bootloader), the bootloader
  writes a new record that makes it the **pending** trial image. The
  application's confirm completes it as after an OTA; an image that never
  confirms is rejected after 3 boots and is not adopted again. Unsigned,
  foreign-key or corrupt images are never adopted: the slot is rejected and
  the board stays in the bootloader; re-flashing the previous signed image
  (or any other signed one) over SWD brings it back as a pending trial.
  Blank metadata is not adopted from.
- **The bootloader's `HAL_GetTick()` is a real millisecond clock** (DWT cycle
  counter). It advanced once per call before, so the HAL's 1 ms ICACHE wait
  timed out after two polls and its 1 s flash wait after about a thousand;
  a metadata commit could then report an erase failure after erasing the page.
  That is why the DAQ's metadata0 read back blank. Nothing was lost (the
  other page holds the previous record), but the bootloader could not commit.
- **Size:** the Release signing bootloader is 20,744 B of 24,576 (84.4 %; was 20,240 B).
- **Recovery:** when nothing can boot, it has no recovery link; it stays in the bootloader (it never returns from `main()`), feeds the watchdog, and blinks the blue status LED at 2 Hz with green off (`platform_recovery_idle()`). Reflash over SWD (or the ROM DFU loader with BOOT0).

## LaunchCore 4: one bootloader

LaunchCore 4.0.0 makes two bootloader copies behind a never-updated first
stage the default (`docs/two_bootloader_copies.md` in the LaunchCore
checkout). This board stays on one bootloader:
`Bootloader/board_launchcore_config.h` (`LAUNCHCORE_CONFIG_FILE`, compiled
into the bootloader and the application) sets
`LAUNCHCORE_BOOTLOADER_COPIES 0`.

- **No room.** The 24 KiB region holds the 20,816 B signing bootloader; slot A
  has 5,256 B free (Release, 2026-12-19). A first-stage page and two copies
  need about 26 KiB more, and taking it from the 24 KiB delta region would end
  delta OTA.
- **No over-the-air path for a bootloader.** The application has the delta
  receiver (`Core/Src/ota_stream.c`), which carries application images only;
  a new bootloader reaches this board over SWD.

With 4.0.0 the same file set `LAUNCHCORE_BOOTLOADER_VERSION 2u` (boards built
before LaunchCore 4 run the default, 1; 3 since 4.1.0, below). Raise it with
every bootloader release. LaunchCore 3.4/3.5 (G4 thermal driver, LCRP thermal
hold) are opt-in and not used here. Release sizes with 4.0.0: signing
bootloader 20,816 B of 24,576 (3,760 B spare), no-sign 9,984 B.

## LaunchCore 4.1.0: flash ECC in the bootloader, version 3

LaunchCore 4.1.0 (`ae6c7b2`) changes the bootloader only. A power loss while a
flash word is programmed (a metadata commit, which also holds the trial-boot
counter, or a staged image) can leave a word whose ECC fails. Reading it
raised an NMI, and the startup file's handler looped forever, so the board
hung on every boot (a DAQ, 2026-09-22, torn metadata page). The 4.1.0
bootloader reads every boot-flow word inside LaunchCore's read guard: a double
error makes that read damaged content (the other metadata page, the other
slot, a rejected staged image), and LaunchCore's `NMI_Handler` returns for it;
any other NMI resets. Metadata that the storage driver cannot read now means
recovery instead of a boot from an uninitialised record. LaunchCore picks the
STM32G4 (`FLASH_ECCR`) registers by part; the board sets nothing. The
bootloader uses the CubeMX startup file, whose `NMI_Handler` is weak, so
LaunchCore's handler is the one linked; the board defines no bootloader NMI
handler of its own (`LAUNCHCORE_BOARD_NMI_HANDLER` is not set). The
application's NMI handling is unchanged. LaunchCore's `docs/flash_ecc.md`
lists the limits.

`LAUNCHCORE_BOOTLOADER_VERSION` is 3 (4.0.0 builds report 2). The new
bootloader reaches a board through a wired factory flash only; the delta OTA
carries application images. Release sizes with 4.1.0: signing bootloader
21,256 B of 24,576 (3,320 B spare; 4.0.0: 20,816 B), application 463,480 B of
466,432.

## LaunchCore 4.2.0: persistent store only, bootloader unchanged

LaunchCore 4.2.0 (`543945e`) changes the application's persistent store. A
strict write (set, delete) checked the older bank's history with one
whole-store read per older record; it now scans each bank once (one write on
a nearly full bank, LaunchCore's figures: 0.86 MB -> 29 KB read with 2 KiB
banks, 13.7 MB -> 116 KB with 8 KiB banks). No RAM is added and the deepest stack of a write is unchanged. 4.2.0 also adds a
free-space query and compaction on demand (`launchcore_persist_space_strict`,
`launchcore_persist_reserve_strict`), which this board does not call. The
bootloader does not link the strict writers: the Release bootloader is
byte-identical to the 4.1.0 one and `LAUNCHCORE_BOOTLOADER_VERSION` stays 3,
so no factory flash is needed for it. Release application with 4.2.0:
463,912 B of 466,432 (+432 B), application RAM unchanged.

## Hardware checks before flight (HITL)

- [ ] Wired factory flash of the new layout (`./build.py flash --release --method stm32prog-cli`, factory image, persistent store erased): the bootloader region grew to 24 KiB and slot A moved to `0x08006000`, so a board running a 2.x image (or a bench board flashed with the interim 32 KiB layout, slot A at `0x08008000`) cannot be moved by OTA or an app-only flash.
- [ ] `strings` on the flashed bootloader binary shows `LAUNCHCORE-SIGNING-ED25519`.
- [ ] Signed boot: the team-key-signed factory image boots, the application confirms, ThreadX and CAN come up; boot is about 0.1-0.25 s slower (verify-at-boot of the whole image: CRC unit, software SHA-256, Monocypher).
- [ ] Unsigned image refused: an app-only flash of a `--no-sign` (or test-key) image at `0x08006000` does not run; the board stays in the bootloader. Re-flash the signed image afterwards.
- [ ] OTA: a delta `.seds` built from two signed images installs over the network and the new image boots and confirms.
- [ ] Rollback: an OTA image that never confirms is rejected after the boot attempts and the previous signed image runs again.
- [ ] Watchdog: with the IWDG option bytes in software mode the bootloader's verify time cannot trip the watchdog; confirm the option bytes (IWDG_SW) on one board.
- [ ] Bench boards: a `--no-sign` bootloader runs the signed release image.
- [ ] Factory flash over stale metadata: on a board that has run an older image (both metadata pages valid), `./build.py flash --release --method stm32prog-cli` erases 0x0807E000-0x0807FFFF (both metadata pages and the store) as printed, and the new image boots and confirms. Read back: metadata0 holds a sequence-1 record with the new image's hash and Slot A CONFIRMED; metadata1 is blank (`tools/metadata_decode.py` in the LaunchCore checkout, or `STM32_Programmer_CLI -r32 0x0807E000 0x40`). The same with `--keep-persist` (metadata still erased, store kept).
- [ ] Adoption: with the board running a confirmed signed image, write a *different* team-signed packaged image to Slot A only (`STM32_Programmer_CLI -c port=SWD -w <Board>.launchcore.img 0x08008000 -v -rst`, no erase of the metadata). It boots; metadata shows Slot A PENDING with the new hash and boot_attempts 1, then CONFIRMED once the application confirms. Repeat with an unsigned (`--no-sign`) image: it does not run, Slot A is marked BAD, the board stays in the bootloader; re-flash the signed image and it is adopted again (PENDING, then CONFIRMED).
- [ ] Recovery hold: with no valid image (e.g. the unsigned image above), the board stays in the bootloader for minutes without resetting and the blue LED blinks at 2 Hz; the metadata sequence does not climb across power cycles.
- [ ] LaunchCore 4.1.0 bootloader (version 3): after the wired factory flash the board boots and confirms the signed image. On a spare board only (never a flight board), a torn metadata word (power cut during a metadata commit, or a word program stopped halfway over SWD) does not hang the bootloader: it boots the image the other metadata page names (LaunchCore `docs/flash_ecc.md`, bench check).
