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


## Stage 2 — common safety interface compatibility audit

Compared the donor `bin9208/carrot-rust-dev` and target PR #109.
The donor extends the common callback structure; the target has init, RX,
TX, forwarding and four message integrity callbacks. This extension affects
the common safety interface rather than only one Hyundai vehicle. The target
registry contains 22 entries when both CANFD and ALLOW_DEBUG are compiled,
including silent/no-output and other manufacturers' policies.

Verified the following target file blob IDs are identical between
`ms-xy-radar3` and PR head `1bf3d7187b007cad28a5a0bd2cdaac4377132f88`:

| Path | Git blob SHA |
| --- | --- |
| panda/board/drivers/fdcan.h | 85e68388756642786bbeed8fea44384b93a43798 |
| opendbc_repo/opendbc/safety/safety.h | a77e99063e5372b70ee3280ab29adb1e5a99dc20 |
| opendbc_repo/opendbc/safety/safety_declarations.h | f89edc491c5ff0503635d4fcc1543aa298d94dab |
| opendbc_repo/opendbc/safety/safety/safety_hyundai_canfd.h | 0aa81093700bdd1b58a0e08dfa5f306f53b7d621 |

These are source comparisons, not runtime test results.

Required regression evidence before a shared safety interface change can be
approved:

- Silent and no-output modes remain incapable of physical output.
- Unrelated vehicle policies retain the same RX validity, TX rejection,
  forwarding and integrity-check behavior.
- Invalid or stale input, mode changes, reset, bus-off and driver override
  cannot leave an outstanding request or unexpected output.
- Existing steering, longitudinal, relay malfunction and watchdog tests
  pass with the production build configuration.
- Compile the firmware and the safety test library and run the full safety
  suite; separately validate hardware behavior on an isolated bench.

Stage 2 source audit complete. No common safety ABI change, production hook,
allowlist or physical output was added. The listed runtime gates remain
unverified. At the time of review the stage 1 docs CI passed and selfdrive
CI was still in progress (run 47472436789).


## Stage 3 — Hyundai EV6 vehicle-policy compatibility audit

Reviewed donor and target Hyundai CAN-FD safety, interface and platform
definitions. The EV6 2022–24 HDA II platform documentation and vehicle
specifications match in both branches, but those definitions do not identify
the installed vehicle's actual firmware or bus topology.

| Source | Donor blob | Target blob |
| --- | --- | --- |
| safety_hyundai_canfd.h | 09cb4abc92fa536668c1a592e61b963887192b3d | 0aa81093700bdd1b58a0e08dfa5f306f53b7d621 |
| safety_hyundai_spas.h | a7b63451d1d5daf55e672a48990ea074c0fd9bd6 | absent |
| interface.py | ae5c4201bc4fc735aa6b42ddde26f840863077ef | b548caf42161ef1f02b00c6db07ad432370feb64 |
| values.py | 113ad191733adf0c3e1572c4b3f157c2b76794be | f9c83d25bc574c88388155f041d6ff2b2edfbc05 |

Both CAN-FD safety implementations contain steering torque checks,
longitudinal acceleration checks and conditional cruise-button handling.
Both interfaces select HDA II steering safety configuration and longitudinal
control configuration. Presence of these checks is not evidence that their
runtime behavior is identical. The donor adds substantial SPAS-specific
state; the target lacks its standalone SPAS header.

Vehicle-specific regression acceptance:
- Verify actual CarParams fingerprint, safety mode and configuration against
  recorded vehicle data rather than inferring HDA II from the model name.
- Preserve steering and longitudinal limits, checks, and cancellation.
- Preserve normal driver indication and hazard priority, including when
  an experimental request expires or communication is lost.
- Verify no-output and relay-malfunction behavior and clean mode reset.
- Review physical-bus health and OEM operation in an isolated bench.

Stage 3 source audit complete; no production Hyundai safety changes.
No firmware build, vehicle test, or new runtime safety test was performed
in this stage. Actual SPAS transmission remains unimplemented in PR #109.
