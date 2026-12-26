#pragma once

/*
 * LaunchCore configuration for RFBoard26 (LAUNCHCORE_CONFIG_FILE, included
 * first by launchcore/config.h). The bootloader and the application are both
 * built with it, so they agree on every value here.
 */

/* Bootloader version. Raise it with every bootloader release so a bundle
 * carrying the new bootloader is installed (LaunchCore compares it with the
 * running one). Boards built before LaunchCore 4 ran the default, 1. */
/* 2 was LaunchCore 4.0.0; 3 is 4.1.0 (flash ECC handling in the bootloader). */
#define LAUNCHCORE_BOOTLOADER_VERSION 3u

/* One bootloader, no first stage (LaunchCore 4 makes two copies the default,
 * docs/two_bootloader_copies.md there). The STM32G491 has no room for them:
 * the 24 KiB bootloader region holds a ~20.7 KB signing bootloader, and two
 * copies plus the first-stage page would need about 26 KiB more flash, more
 * than slot A has free; taking it from the 24 KiB delta region would end
 * delta OTA. See docs/launchcore-security.md. */
#define LAUNCHCORE_BOOTLOADER_COPIES 0
