#include <stdbool.h>
#include <string.h>  // Host libc declaration for the existing CAN-FD packet copy.

#include "fake_stm.h"
#include "can.h"

//int safety_tx_hook(CANPacket_t *to_send) { return 1; }

#include "faults.h"
// Host-only storage for the forwarding flag defined by the hardware CAN driver.
// Keep the production safety hook unchanged.
bool safety_tx_buffered_for_fwd = false;
#include "safety.h"
#include "drivers/can_common.h"

// libsafety stuff
#include "safety_helpers.h"
