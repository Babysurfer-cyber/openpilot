#include <assert.h>

#include "../board/drivers/ev6_aprk_park_guard.h"
#include "../board/drivers/fdcan_tx_queue_probe.h"

static void observe_parked(Ev6AprkParkGuard *guard, uint32_t now_us, uint8_t counter) {
  uint8_t accelerator[32] = {[2] = counter};
  uint8_t wheels[24] = {[2] = counter};
  uint8_t gear[16] = {[2] = counter, [8] = 1U};
  ev6_aprk_park_guard_observe(guard, now_us, 0U, 0x35U, accelerator, sizeof(accelerator), true);
  ev6_aprk_park_guard_observe(guard, now_us, 0U, 0xA0U, wheels, sizeof(wheels), true);
  ev6_aprk_park_guard_observe(guard, now_us, 0U, 0x130U, gear, sizeof(gear), true);
}

static void prime(Ev6AprkParkGuard *guard, uint32_t start_us, uint8_t first_counter) {
  for (uint8_t i = 0U; i < EV6_APRK_PARK_MIN_SAMPLES; i++) {
    observe_parked(guard, start_us + (10000U * i), (uint8_t)(first_counter + i));
    assert(ev6_aprk_park_guard_ready(guard, start_us + (10000U * i)) == (i == EV6_APRK_PARK_MIN_SAMPLES - 1U));
  }
}

static void test_all_streams_and_timer_wrap(void) {
  Ev6AprkParkGuard guard = {0};
  Ev6AprkParkLease lease;
  uint32_t start_us = UINT32_MAX - 100000U;
  assert(!ev6_aprk_park_guard_ready(&guard, start_us));
  assert(!ev6_aprk_park_guard_acquire(&guard, start_us, &lease));

  // The packet sequence wraps during priming. The clock wraps during the lease.
  prime(&guard, start_us, 251U);
  uint32_t last_sample = start_us + 90000U;
  assert(!ev6_aprk_park_guard_lease_valid(&guard, &lease, last_sample));
  assert(ev6_aprk_park_guard_acquire(&guard, last_sample, &lease));
  assert(ev6_aprk_park_guard_lease_valid(&guard, &lease, last_sample + EV6_APRK_PARK_FRESH_US - 1U));
  assert(!ev6_aprk_park_guard_ready(&guard, last_sample + EV6_APRK_PARK_FRESH_US));
  assert(!ev6_aprk_park_guard_lease_valid(&guard, &lease, last_sample + EV6_APRK_PARK_FRESH_US));
}

static void test_activity_invalidates_each_source(void) {
  struct {
    uint32_t address;
    size_t length;
    size_t byte;
    uint8_t value;
  } cases[] = {
    {0x35U, 32U, 24U, 5U},
    {0x35U, 32U, 5U, 1U},
    {0x130U, 16U, 8U, 3U},
    {0xA0U, 24U, 8U, 1U},
    {0xA0U, 24U, 10U, 1U},
    {0xA0U, 24U, 12U, 1U},
    {0xA0U, 24U, 14U, 1U},
    {0xA0U, 24U, 15U, 0x80U},
  };

  for (size_t i = 0U; i < (sizeof(cases) / sizeof(cases[0])); i++) {
    Ev6AprkParkGuard guard = {0};
    Ev6AprkParkLease lease;
    prime(&guard, 0U, 0U);
    assert(ev6_aprk_park_guard_acquire(&guard, 90000U, &lease));

    uint8_t changed[32] = {[2] = 10U};
    changed[cases[i].byte] = cases[i].value;
    ev6_aprk_park_guard_observe(&guard, 100000U, 0U, cases[i].address, changed, cases[i].length, true);
    assert(!ev6_aprk_park_guard_ready(&guard, 100000U));
    assert(!ev6_aprk_park_guard_lease_valid(&guard, &lease, 100000U));
  }
}

static void test_malformed_duplicate_and_skipped_samples(void) {
  struct {
    uint8_t counter;
    size_t length;
    bool crc_valid;
  } cases[] = {
    {10U, 32U, false},
    {10U, 31U, true},
    {9U, 32U, true},
    {11U, 32U, true},
  };

  for (size_t i = 0U; i < (sizeof(cases) / sizeof(cases[0])); i++) {
    Ev6AprkParkGuard guard = {0};
    Ev6AprkParkLease lease;
    prime(&guard, 0U, 0U);
    assert(ev6_aprk_park_guard_acquire(&guard, 90000U, &lease));
    uint8_t accelerator[32] = {[2] = cases[i].counter};
    ev6_aprk_park_guard_observe(&guard, 100000U, 0U, 0x35U, accelerator, cases[i].length, cases[i].crc_valid);
    assert(!ev6_aprk_park_guard_lease_valid(&guard, &lease, 100000U));

    // New contiguous evidence can reacquire the gate, with the old lease revoked.
    for (uint8_t j = 0U; j < EV6_APRK_PARK_MIN_SAMPLES; j++) {
      uint32_t now_us = 101000U + (1000U * j);
      observe_parked(&guard, now_us, (uint8_t)(10U + j));
      assert(ev6_aprk_park_guard_ready(&guard, now_us) == (j == EV6_APRK_PARK_MIN_SAMPLES - 1U));
      assert(!ev6_aprk_park_guard_lease_valid(&guard, &lease, now_us));
    }
    assert(ev6_aprk_park_guard_acquire(&guard, 110000U, &lease));
  }
}

static void test_wrong_bus_and_address_do_not_refresh(void) {
  Ev6AprkParkGuard guard = {0};
  prime(&guard, 0U, 0U);
  uint8_t accelerator[32] = {[2] = 10U};
  ev6_aprk_park_guard_observe(&guard, 120000U, 2U, 0x35U, accelerator, sizeof(accelerator), true);
  ev6_aprk_park_guard_observe(&guard, 120000U, 0U, 0x36U, accelerator, sizeof(accelerator), true);
  uint8_t wheels[24] = {[2] = 10U};
  uint8_t gear[16] = {[2] = 10U, [8] = 1U};
  ev6_aprk_park_guard_observe(&guard, 120000U, 0U, 0xA0U, wheels, sizeof(wheels), true);
  ev6_aprk_park_guard_observe(&guard, 120000U, 0U, 0x130U, gear, sizeof(gear), true);
  assert(ev6_aprk_park_guard_ready(&guard, 139999U));
  assert(!ev6_aprk_park_guard_ready(&guard, 140000U));
}

static void test_expired_and_reset_leases_stay_invalid(void) {
  Ev6AprkParkGuard guard = {0};
  Ev6AprkParkLease lease;
  prime(&guard, 0U, 0U);
  assert(ev6_aprk_park_guard_acquire(&guard, 90000U, &lease));
  for (uint8_t i = 10U; i <= 14U; i++) {
    observe_parked(&guard, 10000U * i, i);
  }
  assert(ev6_aprk_park_guard_ready(&guard, 140000U));
  assert(!ev6_aprk_park_guard_lease_valid(&guard, &lease, 140000U));

  // Reacquire quickly enough to distinguish a reset from lease expiration.
  assert(ev6_aprk_park_guard_acquire(&guard, 140000U, &lease));
  ev6_aprk_park_guard_reset(&guard);
  assert(!ev6_aprk_park_guard_lease_valid(&guard, &lease, 140000U));
  for (uint8_t i = 0U; i < EV6_APRK_PARK_MIN_SAMPLES; i++) {
    observe_parked(&guard, 141000U + (1000U * i), i);
  }
  assert(ev6_aprk_park_guard_ready(&guard, 150000U));
  assert(!ev6_aprk_park_guard_lease_valid(&guard, &lease, 150000U));
}

static void test_lost_park_permit_cancels_only_once(void) {
  Ev6AprkParkGuard guard = {0};
  Ev6AprkParkLease lease;
  fdcan_tx_queue_probe probe = {0};
  prime(&guard, 0U, 0U);
  assert(ev6_aprk_park_guard_acquire(&guard, 90000U, &lease));
  assert(fdcan_tx_queue_probe_arm(&probe, 90000U, 50000U, ev6_aprk_park_guard_lease_valid(&guard, &lease, 90000U), false));
  assert(!fdcan_tx_queue_probe_poll(&probe, 91000U, true, true, false, false));

  uint8_t gear[16] = {[2] = 10U, [8] = 4U};  // D
  ev6_aprk_park_guard_observe(&guard, 100000U, 0U, 0x130U, gear, sizeof(gear), true);
  assert(fdcan_tx_queue_probe_poll(&probe, 100000U, ev6_aprk_park_guard_lease_valid(&guard, &lease, 100000U), true, false, false));
  for (uint8_t i = 0U; i < EV6_APRK_PARK_MIN_SAMPLES; i++) {
    observe_parked(&guard, 101000U + (1000U * i), (uint8_t)(10U + i));
  }

  assert(ev6_aprk_park_guard_ready(&guard, 110000U));
  assert(!ev6_aprk_park_guard_lease_valid(&guard, &lease, 110000U));
  assert(!fdcan_tx_queue_probe_poll(&probe, 110000U, true, true, false, false));
  assert(!fdcan_tx_queue_probe_poll(&probe, 110001U, true, false, false, true));
  assert(probe.state == FDCAN_PROBE_CANCELLED);
  assert(!fdcan_tx_queue_probe_arm(&probe, 110002U, 50000U, true, false));
}

int main(void) {
  test_all_streams_and_timer_wrap();
  test_activity_invalidates_each_source();
  test_malformed_duplicate_and_skipped_samples();
  test_wrong_bus_and_address_do_not_refresh();
  test_expired_and_reset_leases_stay_invalid();
  test_lost_park_permit_cancels_only_once();
  return 0;
}
