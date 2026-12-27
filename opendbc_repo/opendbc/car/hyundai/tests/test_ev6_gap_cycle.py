from types import SimpleNamespace
from unittest.mock import patch

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from openpilot.selfdrive.carrot.cruise_gap import cruise_gap_levels, next_gap_personality


def initialize(settings, car=CAR.KIA_EV6, long_control=True):
  cp = SimpleNamespace(carFingerprint=car, openpilotLongitudinalControl=long_control, flags=HyundaiFlags.CANFD_CAMERA_SCC)
  with patch("opendbc.car.hyundai.interface.Params") as factory:
    params = factory.return_value
    params.get_int.side_effect = lambda key: settings.get(key, 0)
    params.get_bool.side_effect = lambda key: settings.get(key, False)
    params.put_int.side_effect = params.put_bool.side_effect = settings.__setitem__
    CarInterface.init(cp, None, None)


def test_restore_four_gaps_once():
  settings = {"CruiseGapLevels": 3, "LongitudinalPersonality": 2}
  initialize(settings)
  assert settings["LongitudinalPersonality"] == 2
  levels = cruise_gap_levels(settings["CruiseGapLevels"], settings["LongitudinalPersonalityMax"])
  assert [next_gap_personality(i, levels) + 1 for i in (0, 3, 2, 1)] == [4, 3, 2, 1]
  settings["CruiseGapLevels"] = 3
  initialize(settings)
  assert settings["CruiseGapLevels"] == 3


def test_preserve_other_cycles_and_later_choices():
  for initial in (2, 4):
    settings = {"CruiseGapLevels": initial}
    initialize(settings)
    assert settings["CruiseGapLevels"] == initial
    settings["CruiseGapLevels"] = 3
    initialize(settings)
    assert settings["CruiseGapLevels"] == 3


def test_skip_other_cars_and_stock_cruise():
  settings = {"CruiseGapLevels": 3}
  initialize(settings, car=CAR.KIA_EV6_PE)
  initialize(settings, long_control=False)
  assert settings["CruiseGapLevels"] == 3
  assert "Ev6GapCycleMigrated" not in settings
  initialize(settings)
  assert settings["CruiseGapLevels"] == 4
