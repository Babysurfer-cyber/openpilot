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


@pytest.mark.parametrize("direction", (1, 2))
def test_valid_hazard_immediately_expires_both_directions(direction):
  g = OneTouchLampGuard()
  g.begin(direction, monitor_available=True)
  g.update(.05, feedback_valid=True, left_on=direction == 1, right_on=direction == 2)
  assert g.start_allowed
  g.update(.05, feedback_valid=True, left_on=True, right_on=True)
  assert g.expired and not g.start_allowed


def test_fourth_flash_timeout_boundary():
  g = OneTouchLampGuard()
  tap(g)
  flash(g)
  flash(g)
  tick(g, False)
  tick(g, False, frames=10)
  assert not g.expired and not g.start_allowed
  tick(g, False)
  assert g.expired and not g.start_allowed


@pytest.mark.parametrize("direction", (1, 2))
@pytest.mark.parametrize("fourth_seen", (False, True))
def test_pending_fourth_flash_direction_symmetry(direction, fourth_seen):
  g = OneTouchLampGuard()
  g.begin(direction, monitor_available=True)

  def sample(on, frames=1):
    for _ in range(frames):
      g.update(.05, feedback_valid=True,
               left_on=on and direction == 1, right_on=on and direction == 2)

  sample(True)
  for _ in range(2):
    sample(False, 7)
    sample(True, 7)
  sample(False)
  assert g.waiting_for_fourth_flash and not g.start_allowed
  sample(False, 10)
  assert not g.expired and not g.start_allowed
  if fourth_seen:
    sample(True)
    assert g.rises == 4 and g.start_allowed
  else:
    sample(False)
    assert g.expired and not g.start_allowed
    sample(True)
    assert g.expired and not g.start_allowed


@pytest.mark.parametrize("direction", (1, 2))
def test_valid_hazard_cancels_pending_fourth_flash(direction):
  g = OneTouchLampGuard()
  g.begin(direction, monitor_available=True)
  for _ in range(3):
    g.update(.05, feedback_valid=True, left_on=direction == 1, right_on=direction == 2)
    g.update(.05, feedback_valid=True, left_on=False, right_on=False)
  assert g.waiting_for_fourth_flash and not g.start_allowed
  g.update(.05, feedback_valid=True, left_on=True, right_on=True)
  assert g.expired and not g.start_allowed
  g.update(.05, feedback_valid=True, left_on=direction == 1, right_on=direction == 2)
  assert g.expired and not g.start_allowed
