from types import SimpleNamespace
from unittest.mock import patch

import pytest

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from openpilot.selfdrive.carrot.cruise_gap import selected_gap_cycle


def initialize(settings, car=CAR.KIA_EV6, long_control=True):
  cp = SimpleNamespace(carFingerprint=car, openpilotLongitudinalControl=long_control, flags=HyundaiFlags.CANFD_CAMERA_SCC)
  with patch("opendbc.car.hyundai.interface.Params") as factory:
    params = factory.return_value
    params.get_int.side_effect = lambda key: settings.get(key, 0)
    params.get_bool.side_effect = lambda key: settings.get(key, False)
    params.put_int.side_effect = params.put_bool.side_effect = settings.__setitem__
    CarInterface.init(cp, None, None)
  return [personality + 1 for personality in selected_gap_cycle(params)]


@pytest.mark.parametrize("stored", (2, 3, 4))
def test_three_gaps_once_then_later_choices(stored):
  settings = {"CruiseGapLevels": stored, "LongitudinalPersonality": 2, "Ev6GapCycleMigrated": True}
  assert initialize(settings) == [4, 3, 2]
  assert settings["LongitudinalPersonality"] == 2
  for chosen, gaps in ((4, [4, 3, 2, 1]), (2, [2, 1])):
    settings["CruiseGapLevels"] = chosen
    assert initialize(settings) == gaps
    assert settings["CruiseGapLevels"] == chosen


def test_skip_other_cars_and_stock_cruise():
  settings = {"CruiseGapLevels": 4}
  initialize(settings, car=CAR.KIA_EV6_PE)
  initialize(settings, long_control=False)
  assert settings["CruiseGapLevels"] == 4
  assert "Ev6ThreeGapsMigrated" not in settings
  assert initialize(settings) == [4, 3, 2]
