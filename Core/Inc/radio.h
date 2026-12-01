#pragma once

#include <stddef.h>
#include <stdint.h>
#include "stm32g4xx_hal.h"
#include "tx_api.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef RADIO_BAUD_RATE
#define RADIO_BAUD_RATE 115200U
#endif

typedef void (*radio_rx_cb_t)(const uint8_t *data, size_t len, void *user);
/* Returns 1 when a queued SEDSnet frame no longer needs sending. */
typedef uint8_t (*radio_frame_obsolete_cb_t)(const uint8_t *frame, size_t len);

typedef struct {
  uint32_t rx_irq_events;
  uint32_t rx_isr_chunks;
  uint32_t rx_isr_bytes;
  uint32_t rx_isr_drops;
  uint32_t rx_frames_ok;
  uint32_t rx_sync_loss;
  uint32_t rx_bad_len;
  uint32_t rx_errors;
  uint32_t rx_restart_errors;
  uint32_t tx_ok;
  uint32_t tx_errors;
  uint32_t tx_busy;
  uint32_t tx_enqueued;
  uint32_t tx_queue_count;
  uint32_t tx_drops;
  uint32_t tx_drop_oldest;
  uint32_t tx_drop_same_flow;
  uint32_t tx_drop_stale;
  uint32_t tx_budget_misses;
  uint32_t aux_busy_count;
  uint32_t tx_dma_started;
  uint32_t tx_dma_complete;
  uint32_t tx_dma_recoveries;
  uint32_t tx_startup_drops;
  uint32_t usart_isr;
  uint32_t usart_cr1;
  uint32_t usart_cr3;
  uint32_t dma_rx_remaining;
  uint32_t tx_quiet_remaining_ms;
  uint8_t aux_high;
  uint8_t e22_mode0_pins_configured;
  uint32_t rx_pin_samples_high;
  uint32_t rx_pin_samples_low;
  uint32_t rx_pin_edges;
  uint8_t tx_pin_high;
  uint8_t rx_pin_high;
  uint16_t last_rx_len;
  uint8_t last_rx_preview_len;
  uint8_t last_rx_preview[16];
  uint16_t last_frame_payload_len;
  uint8_t last_frame_kind;
  uint8_t last_frame_preview_len;
  uint8_t last_frame_preview[16];
} radio_uart_stats_t;

/* Provide the UART handle used for the radio (e.g. &huart1). */
void radio_uart_init(UART_HandleTypeDef *huart);
UINT radio_uart_init_tx_queue(TX_BYTE_POOL *byte_pool);

/* Start ReceiveToIdle interrupt-driven RX. Call once after init, and it will re-arm itself. */
HAL_StatusTypeDef radio_uart_start_rx(void);

/* Queue serialized data bytes for the radio UART. */
HAL_StatusTypeDef radio_uart_send_bytes(const uint8_t *bytes, size_t len);
HAL_StatusTypeDef radio_uart_send_bytes_priority(const uint8_t *bytes, size_t len,
                                                 uint8_t priority);
HAL_StatusTypeDef radio_uart_send_plaintext(const uint8_t *bytes, size_t len);
HAL_StatusTypeDef radio_uart_send_command_frame(const uint8_t *bytes, size_t len);
/* Consumes read-only profile control without SDK routing or RX interruption. */
uint8_t radio_uart_handle_profile_request(const uint8_t *bytes, size_t len, uint8_t command);
uint8_t radio_uart_tx_ready(void);
uint8_t radio_uart_tx_busy(void);
uint8_t radio_uart_air_busy(void);
uint32_t radio_uart_tx_queue_count(void);
radio_uart_stats_t radio_uart_stats_snapshot(void);
uint32_t radio_uart_process_tx(void);
uint32_t radio_uart_process_tx_with_budget(uint32_t budget_ms);
uint8_t radio_uart_current_rx_is_command_frame(void);
/* Time sync stamps (board_now_us): the last UART RX event, and the TX-complete
 * of a watched frame (radio_uart_watch_frame) once its DMA finished. */
uint64_t radio_uart_last_rx_us(void);
/* Drop queued ordinary frames the check reports obsolete (relayed reliable
 * copies every destination already acknowledged). Thread context only;
 * returns the number dropped. */
void radio_uart_set_obsolete_check(radio_frame_obsolete_cb_t cb);
uint32_t radio_uart_drop_obsolete(void);
void radio_uart_watch_frame(const uint8_t *bytes, size_t len);
/* Returns 1 and the watched frame with its TX-complete tick once, else 0. */
uint8_t radio_uart_take_watched_sent(const uint8_t **bytes, size_t *len, uint64_t *sent_us);

/* Subscribe a callback that is invoked from radio_uart_process_rx() in thread context. */
HAL_StatusTypeDef radio_uart_subscribe_rx(radio_rx_cb_t cb, void *user);
void radio_uart_process_rx(void);
/* 1 once the radio side carries SEDSnet compact bundles (telemetry init). */
void radio_uart_set_compact_bundle(uint8_t active);
/* Radio packet FEC (radio_fec.h): the telemetry router's per-frame protect
 * (frame != NULL) or end-of-turn flush (frame == NULL, closes only an
 * overdue block) of the radio side; `emit` receives each repair. */
#if defined(TELEMETRY_ENABLED) && defined(SEDS_ENABLE_FEC) && SEDS_ENABLE_FEC
#include "sedsnet_config.h"
typedef SedsResult (*radio_uart_fec_fn)(const uint8_t *frame, size_t len, SedsTransmitFn emit,
                                        void *user);
void radio_uart_set_fec(radio_uart_fec_fn fec);
#endif
/* Air turns on the network-time grid (thread context, every loop pass):
 * locked, and network time % turn period now. Unlocked: traffic turns. */
void radio_uart_set_turn_grid(uint8_t locked, uint32_t net_phase_ms);
/* One small command frame (<= 8 B payload), never evicting queued work. */
HAL_StatusTypeDef radio_uart_queue_command_frame(const uint8_t *bytes, uint8_t len);
/* Startup modem check: hold frame TX/RX so the check owns the modem UART.
 * Returns 0 if a TX DMA is in flight. Read/write return < 0 unless held. */
uint8_t radio_uart_set_modem_hold(uint8_t on);
int radio_uart_modem_write(const uint8_t *bytes, size_t len);
int radio_uart_modem_read(uint8_t *buf, size_t cap);
/* Optional unsubscribe. */
HAL_StatusTypeDef radio_uart_unsubscribe_rx(radio_rx_cb_t cb, void *user);

#ifdef __cplusplus
}
#endif
