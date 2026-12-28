import pytest

from openpilot.selfdrive.carrot.cruise_gap import gap_cycle, next_gap_personality, set_start_gap

GAP, LEVELS, VEHICLE_MAX = "LongitudinalPersonality", "CruiseGapLevels", "LongitudinalPersonalityMax"


class FakeParams(dict):
  def __init__(self, **values):
    super().__init__({VEHICLE_MAX: 4, LEVELS: 3, GAP: 1, **values})

  def get_int(self, key):
    return int(self.get(key, 0))

  put_int = dict.__setitem__


@pytest.mark.parametrize("levels,vehicle_max,gaps", [
  (4, 4, [4, 3, 2, 1]), (3, 4, [4, 3, 2]), (2, 4, [2, 1]), (3, 3, [3, 2, 1]), (2, 3, [2, 1]),
])
def test_button_cycle(levels, vehicle_max, gaps):
  assert [personality + 1 for personality in gap_cycle(levels, vehicle_max)] == gaps
  for now, following in zip(gaps, gaps[1:] + gaps[:1], strict=True):
    assert next_gap_personality(now - 1, levels, vehicle_max) + 1 == following
  for outside in set(range(1, 5)) - set(gaps):
    assert next_gap_personality(outside - 1, levels, vehicle_max) + 1 == gaps[0]


@pytest.mark.parametrize("last", range(4))
@pytest.mark.parametrize("levels", (0, 3, 4))
def test_the_device_starts_with_gap_3(last, levels):
  params = FakeParams(**{GAP: last, LEVELS: levels})
  set_start_gap(params)
  assert params[GAP] == 2


def test_two_levels_keep_their_last_gap():
  params = FakeParams(**{GAP: 1, LEVELS: 2})
  set_start_gap(params)
  assert params[GAP] == 1
