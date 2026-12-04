# EV6 one-shot Kick + Blink Hold: offline port preparation

Base: ms-xy-radar3. Target: 2022 EV6, comma3. Not a live feature.
No production files, safety rules, firmware, CAN allowlists or settings changed.

## Source references

- [Donor kick.rs (combined branch)](https://github.com/ajouatom/openpilot/blob/bin9208/carrot-rust-dev/rust/crates/card/src/brands/hyundai/kick.rs)
- [EV6 HDA2 negative ECU reply fallback](https://github.com/bin9208/openpilot-rust/commit/2e1c2ac0a29a3491939a334c27c5ef23575324a3)
- [Donor Park test](https://github.com/bin9208/openpilot-rust/commit/350d156132a0cd42637a2e4d3315f66407ae990f)
- [Prior target offline preview](https://github.com/Babysurfer-cyber/openpilot/pull/101)
- [Prior target topology verification](https://github.com/Babysurfer-cyber/openpilot/pull/102)

The donor implementation includes firmware-side transport handling and a stock
stream fallback. The target PRs document direct host transmission being denied
and unresolved stock-source attribution with the installed harness. Do not
copy only the Rust packer, assume identical routing, or relax safety policy.
A donor lamp illumination report is not proof of error-free or compatible
delivery on this vehicle.

## Intended integration, after transport validation

- Source ATC direction from the existing desire_helper ATC maneuver policy,
  not speed control, camera deceleration, or traffic congestion.
- Preserve driver's manual lever priority and existing blocked lane change
  behavior. Never let self-commanded lamp feedback become a new driver request.
- One fresh request generation produces one abstract kick intent. Confirm
  fresh physical lamp onset and transport release before issuing a hold intent.
- Existing hyundaicanfd.py LEFT_BLINK_HOLD / RIGHT_BLINK_HOLD path is distinct
  from the stock physical-tap-only BlockedLaneChangeBlinker. Do not fake
  stalk counters or use the blocked-tap state to arm automatic turns.
- Proposed settings UI: ATC auto indicator off by default, Park test 0/1/2
  (idle/left/right), request auto-cleared, stationary Park and cruise
  disengaged only. Both test and ATC must use the same verified output path.
  The test UI and production wiring are deliberately not implemented here.
- Cancel on driver override, opposing indication/hazard, gear change,
  invalid/stale feedback, lost request or transport failure. Do not re-kick
  an expired request.

The new Python module models only the abstract request lifecycle. Timing
defaults are synthetic simulation values, not vehicle-approved parameters.
No physical output is generated. Before live integration, validate the
actual harness, stock transmitter ownership, noncompeting output and release,
Panda safety regressions, raw lamp feedback and independent manual priority on
a controlled bench. Only then enable a Park-only test, followed by separate
review of driving integration.

Run offline policy tests:
`python -m pytest -q tools/lib/tests/test_ev6_kick_hold_policy.py`
