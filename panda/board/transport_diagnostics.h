#pragma once

#include <stdbool.h>
#include <stdint.h>

// Optional v1 tail on the SPI health response. The legacy health packet and
// its version are unchanged. Only the SPI transport consumes this opt-in.
#define PANDA_DIAGNOSTICS_PARAM 0x5350U
#define PANDA_DIAGNOSTICS_VERSION 1U

typedef struct {
  uint32_t version;
  uint32_t headers;
  uint32_t data_packets;
  uint32_t header_sync_failures;
  uint32_t header_checksum_failures;
  uint32_t data_checksum_failures;
  uint32_t header_nacks;
  uint32_t data_nacks;
  uint32_t can_backpressure_nacks;
  uint32_t version_queries;
  uint32_t unexpected_rx_states;
  uint32_t unexpected_tx_states;
  uint32_t spi_status;
  uint32_t dma_error_flags;
} spi_firmware_diagnostics_t;

typedef struct {
  uint32_t version;
  uint32_t bus_off_entries;
  uint32_t bus_off_exits;
  uint32_t passive_entries;
  uint32_t passive_exits;
  uint32_t warning_entries;
  uint32_t warning_exits;
  uint32_t last_bus_off_transition_us;
  uint32_t last_passive_transition_us;
  uint32_t ack_resets;
  uint32_t bus_off_resets;
  uint32_t requested_resets;
  uint32_t last_reset_us;
  uint32_t last_reset_interrupts;
  uint32_t last_reset_psr;
  uint32_t last_reset_ecr;
  uint32_t arbitration_error_codes[7];
  uint32_t data_error_codes[7];
} can_firmware_diagnostics_t;

enum {
  CAN_RESET_REQUESTED = 0U,
  CAN_RESET_ACK_ERROR = 1U,
  CAN_RESET_BUS_OFF = 2U,
};


// Count observed edges once even when the same hardware state is polled again.
static inline bool record_can_state_transition(uint32_t *entries, uint32_t *exits, bool was_active, bool active) {
  if (was_active != active) {
    if (active) {
      (*entries)++;
    } else {
      (*exits)++;
    }
  }
  return was_active != active;
}
