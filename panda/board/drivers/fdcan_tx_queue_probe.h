#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  FDCAN_PROBE_IDLE,
  FDCAN_PROBE_PENDING,
  FDCAN_PROBE_CANCELLING,
  FDCAN_PROBE_SENT,
  FDCAN_PROBE_CANCELLED,
  FDCAN_PROBE_UNCONFIRMED,
} fdcan_probe_state;

typedef struct {
  fdcan_probe_state state;
  uint32_t expires_at_us;
  uint32_t max_wait_us;
  bool permit_lost;
} fdcan_tx_queue_probe;

#define FDCAN_PROBE_HALF_CLOCK_RANGE (UINT32_C(1) << 31)

// Initialize with zero. On success the caller owns the buffer until the test ends
// and must add the request before handing register snapshots to poll().
static inline bool fdcan_tx_queue_probe_arm(fdcan_tx_queue_probe *probe, uint32_t now_us, uint32_t max_wait_us,
                                            bool permitted, bool hardware_busy) {
  if (probe->state != FDCAN_PROBE_IDLE || !permitted || hardware_busy ||
      max_wait_us == 0U || max_wait_us >= FDCAN_PROBE_HALF_CLOCK_RANGE) {
    return false;
  }

  probe->state = FDCAN_PROBE_PENDING;
  probe->expires_at_us = now_us + max_wait_us;
  probe->max_wait_us = max_wait_us;
  probe->permit_lost = false;
  return true;
}

// Read TXBRP before the outcome registers and keep the buffer exclusive so a
// new TXBAR cannot clear this request's TXBTO or TXBCF. Return true once to
// request a TXBCR write for the owned, observed-pending buffer.
static inline bool fdcan_tx_queue_probe_poll(fdcan_tx_queue_probe *probe, uint32_t now_us, bool permitted,
                                             bool request_pending, bool transmitted, bool cancellation_finished) {
  if (probe->state != FDCAN_PROBE_PENDING && probe->state != FDCAN_PROBE_CANCELLING) {
    return false;
  }

  bool expired = (now_us - probe->expires_at_us) < FDCAN_PROBE_HALF_CLOCK_RANGE;
  if (!request_pending && transmitted) {
    // Transmission can succeed while cancellation is pending, setting both bits.
    probe->state = FDCAN_PROBE_SENT;
  } else if (!request_pending && cancellation_finished && probe->state == FDCAN_PROBE_CANCELLING) {
    probe->state = FDCAN_PROBE_CANCELLED;
  } else if (probe->state == FDCAN_PROBE_PENDING) {
    probe->permit_lost = probe->permit_lost || !permitted;
    if (request_pending && (probe->permit_lost || expired)) {
      probe->state = FDCAN_PROBE_CANCELLING;
      probe->expires_at_us = now_us + probe->max_wait_us;
      return true;
    }
    if (expired) {
      probe->state = FDCAN_PROBE_UNCONFIRMED;
    }
  } else if (expired) {
    probe->state = FDCAN_PROBE_UNCONFIRMED;
  }
  return false;
}
