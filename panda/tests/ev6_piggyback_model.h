#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Offline host-only model: produces evidence, never CAN packets or permission
 * to transmit. Do not include in production Panda firmware. */
typedef enum {
  MODEL_IDLE, MODEL_WAIT, MODEL_OBSERVED, MODEL_STOPPED
} ModelState;

typedef struct {
  bool topology_verified;
  bool physical_rx;
  bool correct_path;
  bool integrity_ok;
  bool driver_neutral;
  bool park_verified;
  bool healthy;
} ModelEvidence;

typedef struct {
  ModelState state;
  uint32_t last_request;
  uint32_t start_us;
  bool seen_request;
} PiggybackModel;

static inline bool model_ok(ModelEvidence e) {
  return e.topology_verified && e.physical_rx && e.correct_path && e.integrity_ok &&
         e.driver_neutral && e.park_verified && e.healthy;
}

static inline void model_cancel(PiggybackModel *m) {
  m->state = MODEL_STOPPED;
}

/* The timeout is supplied by the offline experiment; not a vehicle setting. */
static inline bool model_arm(PiggybackModel *m, uint32_t request, uint32_t now,
                             ModelEvidence e) {
  if (m->seen_request && request <= m->last_request) {
    model_cancel(m);
    return false;
  }
  m->seen_request = true;
  m->last_request = request;
  if (m->state == MODEL_WAIT || !model_ok(e)) {
    model_cancel(m);
    return false;
  }
  m->start_us = now;
  m->state = MODEL_WAIT;
  return true;
}

static inline bool model_observe(PiggybackModel *m, uint32_t now,
                                 uint32_t timeout_us, ModelEvidence e) {
  if (m->state != MODEL_WAIT) return false;
  if (!model_ok(e) || timeout_us == 0U || timeout_us >= UINT32_MAX / 2U ||
      (uint32_t)(now - m->start_us) >= timeout_us) {
    model_cancel(m);
    return false;
  }
  m->state = MODEL_OBSERVED;
  return true;
}
