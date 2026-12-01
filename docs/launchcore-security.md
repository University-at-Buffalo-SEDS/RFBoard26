# LaunchCore 3.0 security model

RFBoard26 runs the SEDS LaunchCore 3.0 security model (LaunchCore
`4d11fbd`, pinned in `cmake/launchcore_stm32.cmake`): the bootloader checks an Ed25519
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

## Hardware checks before flight (HITL)

- [ ] Wired factory flash of the new layout (`./build.py flash --release --method stm32prog-cli`, factory image, persistent store erased): the bootloader region grew to 24 KiB and slot A moved to `0x08006000`, so a board running a 2.x image (or a bench board flashed with the interim 32 KiB layout, slot A at `0x08008000`) cannot be moved by OTA or an app-only flash.
- [ ] `strings` on the flashed bootloader binary shows `LAUNCHCORE-SIGNING-ED25519`.
- [ ] Signed boot: the team-key-signed factory image boots, the application confirms, ThreadX and CAN come up; boot is about 0.1-0.25 s slower (verify-at-boot of the whole image: CRC unit, software SHA-256, Monocypher).
- [ ] Unsigned image refused: an app-only flash of a `--no-sign` (or test-key) image at `0x08006000` does not run; the board stays in the bootloader. Re-flash the signed image afterwards.
- [ ] OTA: a delta `.seds` built from two signed images installs over the network and the new image boots and confirms.
- [ ] Rollback: an OTA image that never confirms is rejected after the boot attempts and the previous signed image runs again.
- [ ] Watchdog: with the IWDG option bytes in software mode the bootloader's verify time cannot trip the watchdog; confirm the option bytes (IWDG_SW) on one board.
- [ ] Bench boards: a `--no-sign` bootloader runs the signed release image.
