#ifndef RF_STDIO_H
#define RF_STDIO_H

#include <stdio.h>

/*
 * Board diagnostics printed to stdout.
 *
 * Only debug builds have the USB CDC console (RF_USB_DEBUG_ENABLED=1). In a
 * release image main.c's _write discards stdout, so a printf there formats
 * text nobody can read. rf_printf compiles to nothing in release builds; its
 * arguments are still evaluated and format-checked. That keeps newlib's stdio
 * (printf, puts, FILE buffers) out of the flight image. Debug and host builds
 * print exactly as before.
 */
#if defined(RF_USB_DEBUG_ENABLED) && !RF_USB_DEBUG_ENABLED
#define RF_STDIO_ENABLED 0
#else
#define RF_STDIO_ENABLED 1
#endif

#if RF_STDIO_ENABLED
#define rf_printf(...) ((void)printf(__VA_ARGS__))
#else
static inline __attribute__((format(printf, 1, 2), always_inline)) void
rf_printf_discard(const char *fmt, ...)
{
    (void)fmt;
}
#define rf_printf(...) rf_printf_discard(__VA_ARGS__)
#endif

#endif /* RF_STDIO_H */
