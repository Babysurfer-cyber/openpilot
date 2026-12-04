#pragma once

#include "../drivers/fdcan_tx_queue_probe.h"

#define APRK_QUEUE_SELFTEST_WAIT_US 100000U
#define APRK_QUEUE_SELFTEST_SLOT 1U
#define APRK_QUEUE_SELFTEST_FRAME_ID 0x5A5U
#define APRK_QUEUE_SELFTEST_DATA 0xA55A3CC3U
#define APRK_QUEUE_SELFTEST_MODE_MASK (FDCAN_CCCR_ASM | FDCAN_CCCR_MON | FDCAN_CCCR_TEST)

static uint32_t aprk_queue_selftest_mode_bits(bool loopback) {
  return loopback ? (FDCAN_CCCR_MON | FDCAN_CCCR_TEST) : FDCAN_CCCR_ASM;
}

static bool aprk_queue_selftest_mode_matches(const FDCAN_GlobalTypeDef *can, bool loopback) {
  return (can->CCCR & (APRK_QUEUE_SELFTEST_MODE_MASK | FDCAN_CCCR_INIT)) == aprk_queue_selftest_mode_bits(loopback) &&
         (!loopback || (can->TEST & FDCAN_TEST_LBCK) != 0U);
}

static bool aprk_queue_selftest_wait(const volatile uint32_t *reg, uint32_t mask, uint32_t expected) {
  const uint32_t start = microsecond_timer_get();
  do {
    if ((*reg & mask) == expected) {
      return true;
    }
  } while (get_ts_elapsed(microsecond_timer_get(), start) < APRK_QUEUE_SELFTEST_WAIT_US);
  return false;
}

static bool aprk_queue_selftest_mode(bool loopback) {
  FDCAN_GlobalTypeDef *can = FDCAN1;
  if (!fdcan_request_init(can)) {
    return false;
  }
  can->CCCR |= FDCAN_CCCR_CCE;
  can->CCCR = (can->CCCR & ~APRK_QUEUE_SELFTEST_MODE_MASK) | aprk_queue_selftest_mode_bits(loopback);
  if (loopback) {
    can->TEST |= FDCAN_TEST_LBCK;
  }
  can->TXBC |= FDCAN_TXBC_TFQM;
  can->IE = 0U;
  can->ILE = 0U;
  can->TXBTIE = APRK_QUEUE_SELFTEST_SLOT;
  can->TXBCIE = APRK_QUEUE_SELFTEST_SLOT;
  can->IR = FDCAN_IR_TC | FDCAN_IR_TCF | FDCAN_IR_RF0N;

  const uint32_t queue_config = FDCAN_TXBC_TFQM | (1U << FDCAN_TXBC_TFQS_Pos);
  const uint32_t queue_mask = FDCAN_TXBC_TFQM | FDCAN_TXBC_TFQS | FDCAN_TXBC_NDTB;
  return (can->TXBC & queue_mask) == queue_config &&
         (can->CCCR & APRK_QUEUE_SELFTEST_MODE_MASK) == aprk_queue_selftest_mode_bits(loopback) &&
         (!loopback || (can->TEST & FDCAN_TEST_LBCK) != 0U) &&
         fdcan_exit_init(can) && aprk_queue_selftest_mode_matches(can, loopback);
}

static bool aprk_queue_selftest_submit(bool loopback) {
  FDCAN_GlobalTypeDef *can = FDCAN1;
  if (!aprk_queue_selftest_mode_matches(can, loopback) ||
      (can->TXFQS & (FDCAN_TXFQS_TFQF | FDCAN_TXFQS_TFQPI)) != 0U ||
      (can->TXBRP & APRK_QUEUE_SELFTEST_SLOT) != 0U) {
    return false;
  }
  const uintptr_t address = FDCAN_START_ADDRESS + FDCAN_RX_FIFO_0_EL_CNT * FDCAN_RX_FIFO_0_EL_SIZE;
  volatile canfd_fifo *tx = (volatile canfd_fifo *)address;
  tx->header[0] = APRK_QUEUE_SELFTEST_FRAME_ID << 18;
  tx->header[1] = 4U << 16;  // Standard, classic CAN data frame with four bytes.
  tx->data_word[0] = APRK_QUEUE_SELFTEST_DATA;
  __DMB();
  if (!aprk_queue_selftest_mode_matches(can, loopback)) {
    return false;
  }
  can->TXBAR = APRK_QUEUE_SELFTEST_SLOT;
  return true;
}

static bool aprk_queue_selftest_cancel(void) {
  FDCAN_GlobalTypeDef *can = FDCAN1;
  fdcan_tx_queue_probe probe = {0};
  const bool busy = (can->TXBRP & APRK_QUEUE_SELFTEST_SLOT) != 0U;
  if (!fdcan_tx_queue_probe_arm(&probe, microsecond_timer_get(), APRK_QUEUE_SELFTEST_WAIT_US, true, busy) ||
      !aprk_queue_selftest_submit(false) ||
      !aprk_queue_selftest_wait(&can->TXBRP, APRK_QUEUE_SELFTEST_SLOT, APRK_QUEUE_SELFTEST_SLOT)) {
    return false;
  }

  bool cancel_requested = false;
  const uint32_t start = microsecond_timer_get();
  do {
    const bool pending = (can->TXBRP & APRK_QUEUE_SELFTEST_SLOT) != 0U;
    const bool sent = (can->TXBTO & APRK_QUEUE_SELFTEST_SLOT) != 0U;
    const bool cancelled = (can->TXBCF & APRK_QUEUE_SELFTEST_SLOT) != 0U;
    if (fdcan_tx_queue_probe_poll(&probe, microsecond_timer_get(), false, pending, sent, cancelled)) {
      can->TXBCR = APRK_QUEUE_SELFTEST_SLOT;
      cancel_requested = true;
    }
    if (probe.state == FDCAN_PROBE_CANCELLED) {
      return cancel_requested && !pending && !sent && cancelled;
    }
    if ((probe.state != FDCAN_PROBE_PENDING) && (probe.state != FDCAN_PROBE_CANCELLING)) {
      return false;
    }
  } while (get_ts_elapsed(microsecond_timer_get(), start) < APRK_QUEUE_SELFTEST_WAIT_US);
  return false;
}

static bool aprk_queue_selftest_loopback(void) {
  FDCAN_GlobalTypeDef *can = FDCAN1;
  if (!aprk_queue_selftest_submit(true) ||
      !aprk_queue_selftest_wait(&can->TXBTO, APRK_QUEUE_SELFTEST_SLOT, APRK_QUEUE_SELFTEST_SLOT) ||
      !aprk_queue_selftest_wait(&can->RXF0S, FDCAN_RXF0S_F0FL, 1U)) {
    return false;
  }
  if ((can->TXBRP & APRK_QUEUE_SELFTEST_SLOT) != 0U || (can->TXBCF & APRK_QUEUE_SELFTEST_SLOT) != 0U) {
    return false;
  }

  const uint32_t index = (can->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
  if (index >= FDCAN_RX_FIFO_0_EL_CNT) {
    return false;
  }
  const uintptr_t address = FDCAN_START_ADDRESS + index * FDCAN_RX_FIFO_0_EL_SIZE;
  const volatile canfd_fifo *rx = (const volatile canfd_fifo *)address;
  const bool matched = (rx->header[0] & 0x7FFFFFFFU) == (APRK_QUEUE_SELFTEST_FRAME_ID << 18) &&
                       (rx->header[1] & 0x3F0000U) == (4U << 16) &&
                       rx->data_word[0] == APRK_QUEUE_SELFTEST_DATA;
  can->RXF0A = index;
  can->IR = FDCAN_IR_RF0N;
  return matched;
}

// The bench image disables physical CAN transceivers and interrupts before calling.
static bool aprk_queue_selftest(void) {
  FDCAN_GlobalTypeDef *can = FDCAN1;
  can->CCCR &= ~FDCAN_CCCR_CSR;
  const char *result = "APRK_QUEUE_SELFTEST FAIL setup\n";
  bool passed = false;
  if (aprk_queue_selftest_wait(&can->CCCR, FDCAN_CCCR_CSA, 0U) &&
      llcan_set_speed(can, 5000U, 20000U, false, false, true) && llcan_init(can)) {
    llcan_irq_disable(can);
    // MON alone holds TXBRP in reset. ASM prevents data transmission while the
    // externally disabled transceivers also prevent ACK or signal propagation.
    const bool cancelled = aprk_queue_selftest_mode(false) && aprk_queue_selftest_cancel();
    print(cancelled ? "APRK_QUEUE_SELFTEST cancel confirmed\n" : "APRK_QUEUE_SELFTEST cancel unconfirmed\n");
    const bool can_reuse_slot = (can->TXBRP & APRK_QUEUE_SELFTEST_SLOT) == 0U;
    const bool looped_back = can_reuse_slot && aprk_queue_selftest_mode(true) && aprk_queue_selftest_loopback();
    if (can_reuse_slot) {
      print(looped_back ? "APRK_QUEUE_SELFTEST loopback confirmed\n" : "APRK_QUEUE_SELFTEST loopback unconfirmed\n");
    } else {
      print("APRK_QUEUE_SELFTEST loopback blocked by pending slot\n");
    }
    passed = cancelled && looped_back;
    result = passed ? "APRK_QUEUE_SELFTEST PASS\n" : "APRK_QUEUE_SELFTEST FAIL\n";
  }
  can->CCCR |= FDCAN_CCCR_INIT;
  if (!aprk_queue_selftest_wait(&can->CCCR, FDCAN_CCCR_INIT, FDCAN_CCCR_INIT)) {
    result = "APRK_QUEUE_SELFTEST FAIL shutdown\n";
    passed = false;
  }
  print(result);
  return passed;
}
