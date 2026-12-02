#include <stdbool.h>
#include <string.h>

#include "fake_stm.h"
#include "can.h"

// Stand-ins for the firmware's UART logger and CAN driver state.
static void putui(uint32_t value) {
  printf("%u", (unsigned int)value);
}

bool safety_tx_buffered_for_fwd = false;

//int safety_tx_hook(CANPacket_t *to_send) { return 1; }

#include "faults.h"
#include "safety.h"
#include "drivers/can_common.h"

// libsafety stuff
#include "safety_helpers.h"
