#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
  EV6_APRK_PARK_FRESH_US = 50000U,
  EV6_APRK_PARK_MIN_SAMPLES = 10U,
  EV6_APRK_PARK_STREAMS = 3U,
};

typedef struct {
  uint32_t timestamp_us;
  uint8_t counter;
  uint8_t samples;
} Ev6AprkParkStream;

typedef struct {
  Ev6AprkParkStream streams[EV6_APRK_PARK_STREAMS];
  uint32_t generation;
} Ev6AprkParkGuard;

typedef struct {
  const Ev6AprkParkGuard *owner;
  uint32_t generation;
  uint32_t issued_at_us;
} Ev6AprkParkLease;

// Start with a zero-initialized guard. Invalidate outstanding leases on reset.
static inline void ev6_aprk_park_guard_reset(Ev6AprkParkGuard *guard) {
  *guard = (Ev6AprkParkGuard){.generation = guard->generation + 1U};
}

static inline void ev6_aprk_park_guard_invalidate(Ev6AprkParkGuard *guard, Ev6AprkParkStream *stream) {
  if (stream->samples != 0U) {
    stream->samples = 0U;
    guard->generation++;
  }
}

static inline bool ev6_aprk_park_guard_ready(Ev6AprkParkGuard *guard, uint32_t now_us) {
  bool ready = true;
  for (size_t i = 0U; i < EV6_APRK_PARK_STREAMS; i++) {
    Ev6AprkParkStream *stream = &guard->streams[i];
    if ((uint32_t)(now_us - stream->timestamp_us) >= EV6_APRK_PARK_FRESH_US) {
      ev6_aprk_park_guard_invalidate(guard, stream);
    }
    ready = ready && (stream->samples >= EV6_APRK_PARK_MIN_SAMPLES);
  }
  return ready;
}

static inline bool ev6_aprk_park_wheels_stopped(const uint8_t *data) {
  uint8_t speeds = 0U;
  for (size_t i = 8U; i < 16U; i++) {
    speeds |= data[i];
  }
  return speeds == 0U;
}

// The caller supplies physical RX and computes CRC on the complete raw frame
// at ingress, before forwarding. All timestamps use the same microsecond clock.
static inline void ev6_aprk_park_guard_observe(Ev6AprkParkGuard *guard, uint32_t now_us, uint8_t bus,
                                             uint32_t address, const uint8_t *data, size_t length, bool crc_valid) {
  if (bus != 0U) {
    return;
  }

  size_t index;
  bool safe = false;
  bool valid_data = (data != NULL) && crc_valid;
  switch (address) {
    case 0x35U:
      index = 0U;
      safe = valid_data && (length == 32U) && ((data[24] & 7U) == 0U) && (data[5] == 0U);
      break;
    case 0xA0U:
      index = 1U;
      safe = valid_data && (length == 24U) && ev6_aprk_park_wheels_stopped(data);
      break;
    case 0x130U:
      index = 2U;
      safe = valid_data && (length == 16U) && ((data[8] & 7U) == 1U);
      break;
    default:
      return;
  }

  // Expire older evidence before accepting a new sample into the streak.
  (void)ev6_aprk_park_guard_ready(guard, now_us);
  Ev6AprkParkStream *stream = &guard->streams[index];
  if (!safe || ((stream->samples != 0U) && (data[2] != (uint8_t)(stream->counter + 1U)))) {
    ev6_aprk_park_guard_invalidate(guard, stream);
    return;
  }

  stream->timestamp_us = now_us;
  stream->counter = data[2];
  if (stream->samples < EV6_APRK_PARK_MIN_SAMPLES) {
    stream->samples++;
  }
}

// A lease identifies a short Park evidence window, independent of send state.
// Check it while pending, even without RX, and reset the guard on mode changes.
static inline bool ev6_aprk_park_guard_acquire(Ev6AprkParkGuard *guard, uint32_t now_us, Ev6AprkParkLease *lease) {
  bool ready = ev6_aprk_park_guard_ready(guard, now_us);
  *lease = (Ev6AprkParkLease){.owner = ready ? guard : NULL, .generation = guard->generation, .issued_at_us = now_us};
  return ready;
}

static inline bool ev6_aprk_park_guard_lease_valid(Ev6AprkParkGuard *guard, const Ev6AprkParkLease *lease, uint32_t now_us) {
  bool ready = ev6_aprk_park_guard_ready(guard, now_us);
  return ready && (lease->owner == guard) && (lease->generation == guard->generation) &&
         ((uint32_t)(now_us - lease->issued_at_us) < EV6_APRK_PARK_FRESH_US);
}
