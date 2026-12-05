from dataclasses import replace

import pytest

from openpilot.tools.lib.ev6_park_menu_preview import ParkMenuPreview, ParkSample


def sample(t, **kwargs):
  return replace(ParkSample(t), **kwargs)


@pytest.mark.parametrize("side", [1, 2])
def test_timeout_and_zero_required(side):
  menu = ParkMenuPreview()
  assert menu.update(0, sample(0)).status == "idle"
  assert menu.update(side, sample(1)).status == "preview_started"
  assert menu.update(side, sample(3.9)).display_value == side
  assert menu.update(side, sample(4)).status == "timeout"
  assert menu.update(side, sample(5)).status == "await_zero"
  assert menu.update(0, sample(6)).display_value == 0
  assert menu.update(side, sample(7)).status == "preview_started"


@pytest.mark.parametrize("side", [1, 2])
def test_startup_nonzero_does_not_start(side):
  assert ParkMenuPreview().update(side, sample(0)).display_value == 0


@pytest.mark.parametrize("fault", [dict(parked=False), dict(stationary=False), dict(engaged=True),
                                  dict(driver_override=True), dict(hazards=True), dict(valid=False)])
def test_fault_cancels_and_does_not_restart(fault):
  menu = ParkMenuPreview()
  menu.update(0, sample(0))
  menu.update(1, sample(1))
  assert menu.update(1, sample(2, **fault)).status == "not_ready"
  assert menu.update(1, sample(3)).status == "await_zero"


@pytest.mark.parametrize("fault", [dict(parked=False), dict(stationary=False), dict(engaged=True)])
def test_cannot_start_outside_park(fault):
  menu = ParkMenuPreview()
  menu.update(0, sample(0))
  assert menu.update(2, sample(1, **fault)).display_value == 0
  assert menu.update(2, sample(2)).status == "await_zero"


def test_direction_change_requires_reset():
  menu = ParkMenuPreview()
  menu.update(0, sample(0))
  menu.update(1, sample(1))
  assert menu.update(2, sample(2)).status == "direction_changed"
  assert menu.update(2, sample(3)).status == "await_zero"


def test_manual_cancel():
  menu = ParkMenuPreview()
  menu.update(0, sample(0))
  menu.update(1, sample(1))
  assert menu.update(0, sample(2)).status == "cancelled"
  assert menu.update(2, sample(3)).status == "preview_started"


@pytest.mark.parametrize("selection", [-1, 3, True, 1.0, "1"])
def test_invalid_selection(selection):
  menu = ParkMenuPreview()
  menu.update(0, sample(0))
  assert menu.update(selection, sample(1)).status == "invalid_selection"
  assert menu.update(1, sample(2)).status == "await_zero"


@pytest.mark.parametrize("now", [1, 0, float("nan"), float("inf")])
def test_invalid_time(now):
  menu = ParkMenuPreview()
  menu.update(0, sample(0))
  menu.update(1, sample(1))
  assert menu.update(1, sample(now)).status == "invalid_time"
  assert menu.update(1, sample(2)).status == "await_zero"
