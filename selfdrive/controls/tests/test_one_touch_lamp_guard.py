"""Fail-closed raw EV6 turn-lamp phase tests for pending physical one-touch requests."""
import pytest

from openpilot.selfdrive.controls.lib.desire_lib.one_touch_lamp_guard import OneTouchLampGuard


def tick(g, lamp, *, valid=True, frames=1, other=False):
  for _ in range(frames):
    g.update(.05, feedback_valid=valid, left_on=lamp, right_on=other)


def tap(g):
  g.begin(1, monitor_available=True)
  tick(g, True)
  assert g.rises == 1 and g.start_allowed


def flash(g):
  tick(g, False, frames=7)
  tick(g, True, frames=7)


def test_no_raw_monitor_preserves_legacy_non_ev6_lane_change_behavior():
  g = OneTouchLampGuard()
  g.begin(1, monitor_available=False)
  tick(g, False, valid=False, frames=20)
  assert g.start_allowed and not g.expired


def test_third_stock_fall_must_see_fourth_real_on_before_start():
  g = OneTouchLampGuard()
  tap(g)
  for _ in range(2):
    flash(g)
  tick(g, False)
  assert (g.rises, g.falls) == (3, 3)
  assert g.waiting_for_fourth_flash and not g.start_allowed
  tick(g, False, frames=6)
  assert not g.expired and not g.start_allowed
  tick(g, True)
  assert g.rises == 4 and g.start_allowed


def test_three_stock_flashes_then_no_fourth_expires_and_never_rearms():
  g = OneTouchLampGuard()
  tap(g)
  flash(g)
  flash(g)
  tick(g, False)
  assert g.waiting_for_fourth_flash
  tick(g, False, frames=11)
  assert g.expired and not g.start_allowed
  tick(g, True, frames=10)
  assert g.expired and not g.start_allowed


def test_fifth_falling_edge_expires_even_with_live_feedback():
  g = OneTouchLampGuard()
  tap(g)
  for _ in range(4):
    flash(g)
  tick(g, False)
  assert (g.rises, g.falls) == (5, 5)
  assert g.expired and not g.start_allowed


@pytest.mark.parametrize("fault", ("missing", "opposite", "hazard"))
def test_freshness_or_wrong_direction_fails_closed(fault):
  g = OneTouchLampGuard()
  tap(g)
  if fault == "missing":
    tick(g, True, valid=False, frames=6)
  elif fault == "opposite":
    tick(g, False, other=True)
  else:
    tick(g, True, other=True)
  assert g.expired and not g.start_allowed


def test_raw_lamp_never_lights_on_session_and_does_not_allow_start():
  g = OneTouchLampGuard()
  g.begin(1, monitor_available=True)
  tick(g, False, frames=12)
  assert g.expired and not g.start_allowed


def test_new_physical_tap_is_the_only_way_to_rearm():
  g = OneTouchLampGuard()
  tap(g)
  tick(g, False, valid=False, frames=6)
  assert g.expired
  g.begin(1, monitor_available=True)
  tick(g, True)
  assert g.rises == 1 and g.start_allowed


def test_model_update_gap_and_long_steady_lamp_fail_closed():
  g = OneTouchLampGuard()
  tap(g)
  g.update(.30, feedback_valid=True, left_on=True, right_on=False)
  assert g.expired
  g.begin(1, monitor_available=True)
  tick(g, True, frames=26)
  assert g.expired


@pytest.mark.parametrize("side", (1, 2))
@pytest.mark.parametrize("dt,frames", ((.05, 11), (.025, 22), (.01, 55)))
def test_fourth_flash_deadline_exact_boundary_both_directions(side, dt, frames):
  g = OneTouchLampGuard()
  g.begin(side, monitor_available=True)

  def step(on, duration=.05):
    g.update(duration, feedback_valid=True, left_on=on and side == 1, right_on=on and side == 2)

  for _ in range(3):
    step(True)
    step(False)
  assert g.waiting_for_fourth_flash and not g.start_allowed
  for _ in range(frames - 1):
    step(False, dt)
  assert not g.expired and not g.start_allowed
  step(False, dt)
  assert g.expired and not g.start_allowed
  step(True)
  assert g.expired and not g.start_allowed


@pytest.mark.parametrize("side", (1, 2))
@pytest.mark.parametrize("feedback_valid", (False, True))
@pytest.mark.parametrize("seen_on", (False, True))
def test_both_lamps_expire_immediately_and_cannot_rearm(side, feedback_valid, seen_on):
  g = OneTouchLampGuard()
  g.begin(side, monitor_available=True)
  if seen_on:
    g.update(.05, feedback_valid=True, left_on=side == 1, right_on=side == 2)
    assert g.start_allowed
  g.update(.05, feedback_valid=feedback_valid, left_on=True, right_on=True)
  assert g.expired and not g.start_allowed
  g.update(.05, feedback_valid=True, left_on=side == 1, right_on=side == 2)
  assert g.expired and not g.start_allowed


@pytest.mark.parametrize("side", (1, 2))
def test_single_missing_feedback_retains_existing_grace_period(side):
  g = OneTouchLampGuard()
  g.begin(side, monitor_available=True)
  g.update(.05, feedback_valid=True, left_on=side == 1, right_on=side == 2)
  for _ in range(4):
    g.update(.05, feedback_valid=False, left_on=False, right_on=False)
  assert not g.expired
  g.update(.05, feedback_valid=False, left_on=False, right_on=False)
  assert g.expired and not g.start_allowed
