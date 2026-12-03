#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

#include "../board/drivers/fdcan_tx_queue_probe.h"

#define PROBE_BUFFER (UINT32_C(1) << 0)
#define ORDINARY_BUFFER (UINT32_C(1) << 1)

typedef struct {
  uint32_t txbrp;
  uint32_t txbto;
  uint32_t txbcf;
  uint32_t last_txbcr;
  unsigned int cancellation_requests;
} fake_tx_registers;

static void add_request(fake_tx_registers *registers) {
  registers->txbrp |= PROBE_BUFFER;
  registers->txbto &= ~PROBE_BUFFER;
  registers->txbcf &= ~PROBE_BUFFER;
}

static bool poll(fdcan_tx_queue_probe *probe, fake_tx_registers *registers, uint32_t now, bool permitted) {
  bool pending = (registers->txbrp & PROBE_BUFFER) != 0U;
  bool transmitted = (registers->txbto & PROBE_BUFFER) != 0U;
  bool cancellation_finished = (registers->txbcf & PROBE_BUFFER) != 0U;
  bool cancel = fdcan_tx_queue_probe_poll(probe, now, permitted, pending, transmitted, cancellation_finished);
  if (cancel) {
    registers->last_txbcr = PROBE_BUFFER;
    registers->cancellation_requests++;
  }
  return cancel;
}

static void test_denied_or_owned_buffer(void) {
  fdcan_tx_queue_probe probe = {0};
  assert(!fdcan_tx_queue_probe_arm(&probe, 100U, 20U, false, false));
  assert(!fdcan_tx_queue_probe_arm(&probe, 100U, 20U, true, true));
  assert(!fdcan_tx_queue_probe_arm(&probe, 100U, 0U, true, false));
  assert(!fdcan_tx_queue_probe_arm(&probe, 100U, UINT32_C(1) << 31, true, false));
  assert(probe.state == FDCAN_PROBE_IDLE);
  assert(fdcan_tx_queue_probe_arm(&probe, 100U, 20U, true, false));
  assert(!fdcan_tx_queue_probe_arm(&probe, 101U, 20U, true, false));
  assert(probe.state == FDCAN_PROBE_PENDING);
  assert(probe.expires_at_us == 120U);
}

static void test_transmitted_within_deadline(void) {
  fdcan_tx_queue_probe probe = {0};
  fake_tx_registers registers = {.txbto = PROBE_BUFFER, .txbcf = PROBE_BUFFER};
  assert(fdcan_tx_queue_probe_arm(&probe, 100U, 20U, true, false));
  add_request(&registers);
  assert(registers.txbto == 0U && registers.txbcf == 0U);
  assert(!poll(&probe, &registers, 101U, true));
  registers.txbrp &= ~PROBE_BUFFER;
  registers.txbto |= PROBE_BUFFER;
  assert(!poll(&probe, &registers, 102U, false));
  assert(probe.state == FDCAN_PROBE_SENT);
  assert(registers.cancellation_requests == 0U);
  assert(!fdcan_tx_queue_probe_arm(&probe, 103U, 20U, true, false));
}

static void test_cancel_pending_without_affecting_ordinary_buffer(void) {
  fdcan_tx_queue_probe probe = {0};
  fake_tx_registers registers = {.txbrp = ORDINARY_BUFFER, .last_txbcr = ORDINARY_BUFFER};
  assert(fdcan_tx_queue_probe_arm(&probe, 100U, 20U, true, false));
  add_request(&registers);
  assert(poll(&probe, &registers, 103U, false));
  assert(probe.state == FDCAN_PROBE_CANCELLING);
  assert(probe.expires_at_us == 123U);
  assert(registers.last_txbcr == PROBE_BUFFER);
  assert(registers.txbrp == (PROBE_BUFFER | ORDINARY_BUFFER));
  assert(!poll(&probe, &registers, 104U, false));
  registers.txbrp &= ~PROBE_BUFFER;
  registers.txbcf |= PROBE_BUFFER;
  assert(!poll(&probe, &registers, 105U, false));
  assert(probe.state == FDCAN_PROBE_CANCELLED);
  assert(registers.cancellation_requests == 1U);
  assert(registers.txbrp == ORDINARY_BUFFER);
  assert(!fdcan_tx_queue_probe_arm(&probe, 106U, 20U, true, false));
}

static void test_transmission_during_cancellation_is_reported_as_sent(void) {
  fdcan_tx_queue_probe probe = {0};
  fake_tx_registers registers = {0};
  assert(fdcan_tx_queue_probe_arm(&probe, 100U, 20U, true, false));
  add_request(&registers);
  assert(poll(&probe, &registers, 120U, true));
  registers.txbrp &= ~PROBE_BUFFER;
  registers.txbto |= PROBE_BUFFER;
  registers.txbcf |= PROBE_BUFFER;
  assert(!poll(&probe, &registers, 121U, false));
  assert(probe.state == FDCAN_PROBE_SENT);
  assert(registers.cancellation_requests == 1U);
}

static void test_stale_or_inconsistent_outcome_cannot_complete_current_request(void) {
  fdcan_tx_queue_probe probe = {0};
  fake_tx_registers registers = {.txbcf = PROBE_BUFFER, .txbto = ORDINARY_BUFFER};
  assert(fdcan_tx_queue_probe_arm(&probe, 100U, 20U, true, false));
  assert(!poll(&probe, &registers, 101U, true));
  assert(probe.state == FDCAN_PROBE_PENDING);

  add_request(&registers);
  registers.txbto |= PROBE_BUFFER;
  registers.txbcf |= PROBE_BUFFER;
  assert(!poll(&probe, &registers, 102U, true));
  assert(probe.state == FDCAN_PROBE_PENDING);
  assert(registers.cancellation_requests == 0U);
}

static void test_permit_loss_in_flag_gap_latches_until_pending_is_visible(void) {
  fdcan_tx_queue_probe probe = {0};
  fake_tx_registers registers = {0};
  assert(fdcan_tx_queue_probe_arm(&probe, 100U, 20U, true, false));
  assert(!poll(&probe, &registers, 101U, false));
  assert(probe.permit_lost);
  assert(!poll(&probe, &registers, 102U, true));
  add_request(&registers);
  assert(poll(&probe, &registers, 103U, true));
  assert(probe.state == FDCAN_PROBE_CANCELLING);
  assert(registers.cancellation_requests == 1U);
}

static void test_silence_or_core_reset_cannot_claim_cancellation(void) {
  fdcan_tx_queue_probe probe = {0};
  fake_tx_registers registers = {0};
  assert(fdcan_tx_queue_probe_arm(&probe, 100U, 20U, true, false));
  assert(!poll(&probe, &registers, 119U, true));
  assert(probe.state == FDCAN_PROBE_PENDING);
  assert(!poll(&probe, &registers, 120U, true));
  assert(probe.state == FDCAN_PROBE_UNCONFIRMED);
  assert(registers.cancellation_requests == 0U);

  fdcan_tx_queue_probe second_probe = {0};
  assert(fdcan_tx_queue_probe_arm(&second_probe, 200U, 20U, true, false));
  add_request(&registers);
  assert(poll(&second_probe, &registers, 220U, true));
  registers.txbrp = 0U;
  registers.txbto = 0U;
  registers.txbcf = 0U;
  assert(!poll(&second_probe, &registers, 239U, true));
  assert(second_probe.state == FDCAN_PROBE_CANCELLING);
  assert(!poll(&second_probe, &registers, 240U, true));
  assert(second_probe.state == FDCAN_PROBE_UNCONFIRMED);
  assert(!fdcan_tx_queue_probe_arm(&second_probe, 241U, 20U, true, false));
}

static void test_pending_deadlines_survive_clock_wrap(void) {
  fdcan_tx_queue_probe probe = {0};
  fake_tx_registers registers = {0};
  assert(fdcan_tx_queue_probe_arm(&probe, UINT32_MAX - 5U, 10U, true, false));
  add_request(&registers);
  assert(probe.expires_at_us == 4U);
  assert(!poll(&probe, &registers, UINT32_MAX, true));
  assert(!poll(&probe, &registers, 3U, true));
  assert(poll(&probe, &registers, 4U, true));
  assert(probe.expires_at_us == 14U);
  assert(!poll(&probe, &registers, 13U, false));
  assert(probe.state == FDCAN_PROBE_CANCELLING);
  assert(!poll(&probe, &registers, 14U, true));
  assert(probe.state == FDCAN_PROBE_UNCONFIRMED);
  registers.txbrp &= ~PROBE_BUFFER;
  registers.txbto |= PROBE_BUFFER;
  assert(!poll(&probe, &registers, 15U, true));
  assert(probe.state == FDCAN_PROBE_UNCONFIRMED);
  assert(registers.cancellation_requests == 1U);
}

int main(void) {
  test_denied_or_owned_buffer();
  test_transmitted_within_deadline();
  test_cancel_pending_without_affecting_ordinary_buffer();
  test_transmission_during_cancellation_is_reported_as_sent();
  test_stale_or_inconsistent_outcome_cannot_complete_current_request();
  test_permit_loss_in_flag_gap_latches_until_pending_is_visible();
  test_silence_or_core_reset_cannot_claim_cancellation();
  test_pending_deadlines_survive_clock_wrap();
  return 0;
}
