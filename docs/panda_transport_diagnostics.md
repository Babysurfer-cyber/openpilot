# EV6 Panda transport diagnostics

## Recorded route

The supplied ZIP contained twelve consecutive segments. Drive SHA-256 matched the downloaded file. All twelve init records named `20b15181b3161982c6fc473552814d1b33741f16`, including a partially written last segment. The camera SCC EV6 logged a flipped harness, `tizi` device type, `tres` Panda, Hyundai CAN-FD safety, and 500/2000 kbit/s ISO CAN-FD with BRS. Use the recorded hardware identifiers to select the matching bench target.

| Signal | First | Last | Observed during this recording |
| --- | ---: | ---: | --- |
| SPI legacy checksum counter | 529 | 6,869 | +6,340 in 715 s, about 8.87/s. No reset or saturation. |
| Bus 1 error interrupt counter | 3,910 | 3,910 | +0. Last stored arbitration error was Form; stored data-phase error was ACK. |
| Bus 1 Bus Off counter | 33 | 33 | +0. Bus Off flag false at every health sample. |
| Bus 1 core reset / TX loss / RX loss | 11 / 7 / 1 | 11 / 7 / 1 | +0 for all three. |
| Bus 1 TEC | 148 | 133 | Error Warning and Error Passive stayed active. REC was 0. |
| Card empty receive counter | 0 | 8 | All recorded CarState samples stayed CAN-valid. The longest CAN publisher gap was 40.7 ms. |

Bus 1 received over 1.6 million genuine frames, led by 0x51, 0x50 and 0x185. This matches the activity expected on the CAN network indexed as ACAN for this camera-SCC configuration. The flipped harness remaps buses 0 and 2 while retaining Bus 1. Its physical wiring and termination require vehicle-side confirmation. All 15 recorded Bus 1 transmit requests were 0x7B1, with no Bus 1 forwarding. On each group of these transmit requests, the recorded TEC dropped by exactly the number of frames enqueued and the error count remained constant. This is consistent with successful transmission during the recorded drive. Panda's returned-frame echo is generated when queued to FDCAN and cannot itself establish wire ACK.

The two stored error codes, resets, losses, and elevated TEC predate the first health sample, when the Panda was already at 67 seconds uptime. The route does not observe which stimulus originally caused them. Legacy FDCAN increments `busOffCnt` per status update while Bus Off is asserted, so the historical value of 33 cannot establish 33 independent incidents. The existing reset logic can run for Bus Off interrupts, high-TEC ACK errors, and a separate ELM327 safety-mode switch. Those protections and their rate limit are unchanged.

## SPI evidence

Host logs recorded 1,499 header NACKs and 1,038 data NACKs. 2,535 could be paired with the immediately following host log containing the attempt number and endpoint. Attempts 27,216 through 339,490 span 312,275 attempts, of which about 0.81% have a paired NACK in the available log. This is a logged attempt failure rate for that window; there was no true-CRC-only counter in this recording.

| Host SPI endpoint | Header NACK | Data NACK |
| --- | ---: | ---: |
| 0x81 CAN read | 694 | 392 |
| 0x03 CAN write | 509 | 238 |
| 0x00 control | 296 | 406 |

The SPI recovery sequence uses NACK probes and re-establishes framing before retry. A typical 100 ms Panda snapshot with an increment of five matched two host NACKs. Normal version replies and unexpected RX states also increment the legacy counter. Invalid header sync may increment it when the same bytes fail XOR. CAN transmit backpressure itself issues a Data NACK with a valid data checksum; a following resynchronization can still raise the legacy count. The read and control endpoint failures establish that transmit backpressure alone cannot account for the trace. Actual electrical corruption, early data clocks or DMA/ISR readiness require separate reproduction to identify the initiating cause.

There were no host response-checksum, ACK-timeout or final failed-transfer messages in this capture. The logs alone cannot establish that no genuine checksum or DMA error occurred. The recorded Panda interrupt load was 29.86–38.06% (median 36.81%), and logged Panda faults stayed empty. The mean host CPU correlation with the one-second SPI increment was 0.071. The increment had a stronger but limited correlation with the maximum CAN publisher gap in that second (0.351), and several empty CAN receives had no same-second SPI increment.

ATC automatic lamp request seconds averaged 11.18 legacy increments/s versus 8.53 without a request. Seconds containing a Bus 0 SPAS2 send request averaged 11.20/s versus 8.54 without. These are overlapping route states, and the legacy counter also rose outside ATC activity. Bus 1 CAN error counts stayed flat across both conditions. This trace does not isolate Piggyback, Blinkhold or SPAS Kick as the initiating cause. The telemetry and controller source show Bus 0 carrying SPAS2 traffic and Bus 1 carrying only the sparse diagnostic requests.

## Source comparison and compatibility

The recorded revision and target base `73d43e70163e99e0f7c4d9a83d658822f9418792` have identical firmware transport and pandad source. Comparing the pre-SPAS change (`a0e60be^`) with the recording shows identical SPI firmware, H7 DMA, Python SPI and host C++ SPI drivers. In FDCAN the relevant addition is the existing post-RX Safety-gated Piggyback send hook. Upstream Panda's comparable pre-simple-SPI revision `09d742cdf2b415ca6218cee2c5f58238069337fb` has the same FDCAN counter and ACK/Bus Off reset policy. Upstream `835e4c3` is a separate SPI redesign and is not a matched-protocol bench result.

The diagnostic fields are versioned, optional tails on the existing Panda and FDCAN health responses. The C++ SPI host opts in at 1 Hz using the existing reads. Old host requests, the legacy firmware responses, USB, the SPI protocol version, and existing Cap'n Proto ordinals are preserved. The full response adds 416 firmware payload bytes per second per supported Panda. It does not add a transfer. Unsupported firmware returns its original health packets without the new data.

- Firmware SPI fields distinguish header sync, header XOR, data XOR, stage NACKs, CAN backpressure, normal version queries and unexpected RX/TX states. The SPI status and DMA error bits are raw sampled flags from the existing RX/TX streams. They do not represent an exhaustive error census, and an underrun can be expected in some protocol phases.
- Host SPI fields record attempts, successful attempts, stage NACKs and timeouts, response checksum and ioctl failures, retries and final outcomes, recovery polls, and attempted wire bytes. Counts reset on the host connection or Panda restart as applicable. New counters wrap at 32 bits, while the old 16-bit counter still saturates.
- FDCAN fields record observed Bus Off, Error Passive and Warning entries and exits, and the last Bus Off and Passive transition timestamps. Arbitration and data error arrays are indexed by LEC values 1 through 6, recorded when the corresponding interrupt and decoded error are observed. The last reset preserves the triggering IRQ, PSR, ECR and MCU microsecond timestamp already available in that path. An explicit requested reset leaves those register values unavailable rather than reading a status register with side effects. Rapid unobserved hardware transitions can still occur between samples.

## Verification boundary

The native firmware harness runs actual SPI state-machine code with mock DMA and CAN handlers. It checks valid transfers, version detection, framing and checksum faults, queue backpressure, unexpected callbacks, recovery and legacy saturation. It checks that repeated reads in an asserted FDCAN state count one observed entry and that exit and re-entry count independently. The synthetic harness does not exercise physical STM32 DMA or a CAN transceiver.

Run it in a separate build directory.

```sh
cc -std=gnu11 -Wall -Wextra -Werror -I panda/board \
  panda/tests/transport/test_transport_diagnostics.c -o /tmp/panda-transport-test
/tmp/panda-transport-test
```

The completed software diagnostics do not establish the requested zero-error bench or vehicle targets. Compare a matched host and firmware on the same device on an isolated bench across stock, the pre-Piggyback revision, the recorded revision, and this diagnostic revision. Measure per-endpoint transfer sizes and CRC failures, retry outcomes, empty receives, host scheduling and Panda interrupt load with matched CAN traffic, then separately reproduce ACK loss and Bus Off recovery. For a physical follow-up inspect harness and connector contact, termination and signal quality, the Panda transceiver, device power and the internal SPI path using the manufacturer's procedures. A recorded supply range of 13.66–14.44 V cannot exclude a brief transient.
