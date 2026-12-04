# EV6 SPAS Piggyback — Mode 1 review

Requested behavior: keep the factory parking ECU running if communication
control is refused, issue a single initial indicator request through an
independently verified transport, then release the kick and use the existing
lamp hold. This is a review document, not a live implementation.

## Verified donor references

- [EV6 negative-response fallback commit](https://github.com/bin9208/openpilot-rust/commit/2e1c2ac0a29a3491939a334c27c5ef23575324a3)
- [Combined Rust kick state machine](https://github.com/ajouatom/openpilot/blob/bin9208/carrot-rust-dev/rust/crates/card/src/brands/hyundai/kick.rs)
- [Donor Hyundai CAN-FD safety implementation](https://github.com/ajouatom/openpilot/blob/bin9208/carrot-rust-dev/opendbc_repo/opendbc/safety/safety/safety_hyundai_canfd.h)
- [Donor Panda FDCAN implementation](https://github.com/ajouatom/openpilot/blob/bin9208/carrot-rust-dev/panda/board/drivers/fdcan.h)

The donor distinguishes an acknowledged, quiet ECU from a refusing or
unresponsive ECU. Mode 1 relies on additional firmware-side handling, not
just a host-side sender. The donor safety source reports error frames in
78 of 111 earlier random-timing kicks and bus-off in 33. The source is
not evidence that the current target harness is compatible or error-free.

## Target findings

The target ms-xy-radar3 safety_hyundai_canfd.h and fdcan.h do not contain
the donor piggyback-specific implementation. Prior target PRs #101 and
#102 record direct transmission denial and unresolved physical stock-source
attribution on the installed M17/M18-S topology. The source-side firmware,
safety hooks, receive paths and actual wiring must be considered together.
Do not copy the host fallback alone or enable independent duplicate-ID
transmission on the target.

## Acceptance gates (not yet passed)

- Reproduce the ECU rejection in an isolated bench or recorded replay.
- Verify the stock source, physical destination and exclusive transport
  ownership on the actual harness, distinguishing forwarded copies.
- Verify safety policy, error counters, arbitration behavior, watchdog and
  clean release under timing faults, stale inputs and restart.
- Verify an independent driver override and that a rejected or expired
  request cannot re-arm without a new event.
- Demonstrate physical lamp acknowledgement, bounded kick release and
  the existing hold handoff on an isolated setup.
- Validate Park-only left/right test and existing manual indication,
  steering and longitudinal regressions before any driving integration.

No production sender, safety allowlist, Panda firmware, UI or ATC integration
has been changed by this review. PR #109 remains a draft offline-only policy.

## Firmware comparison and offline C validation

The donor adds a receive-to-transmit callback to the shared safety hook ABI,
then connects the callback to its FDCAN driver and Hyundai safety model.
The target has no equivalent callback or Piggyback state. This is a
cross-layer change, not an isolated Python port. The donor source reports
historical bus-off during unsynchronized attempts; compatibility with the
installed target harness is not established.

Added `panda/tests/ev6_piggyback_model.h` and
`panda/tests/test_ev6_piggyback_model.c`: a host-only evidence model with
one observation per fresh request, cancellation, timeout, unsigned timer
wrap, and seven invalid-input cases. No physical CAN packets or output
permissions are generated. The model is deliberately disconnected from the
production safety hooks and cannot certify a real transport.

Local host validation:

```sh
cc -std=c11 -Wall -Wextra -Werror -pedantic -fsanitize=undefined \
  panda/tests/test_ev6_piggyback_model.c -o /tmp/ev6_model
/tmp/ev6_model
```

Result: PASS: 4 groups (including 7 fault inputs). Full firmware build,
Panda safety regression, physical CAN and vehicle test not run. The local
runtime cannot resolve github.com for a full checkout. The production
firmware remains unchanged; the requested actual transmission path is not
ported or enabled.
