"""The driver-selected gap-button cycle and the gap at start-up.

A personality value is the gap minus one (gap 1..4 = 0..3).
"""

START_PERSONALITY = 2  # gap 3


def supported_gap_levels(value: int) -> int:
  return value if value in (3, 4) else 3


def cruise_gap_levels(requested: int, vehicle_max: int) -> int:
  maximum = supported_gap_levels(vehicle_max)
  return min(maximum, max(2, requested)) if requested > 0 else maximum


def gap_cycle(levels: int, vehicle_max: int) -> range:
  """Personalities of the gap button in press order. Three of four gaps are 4, 3 and 2: gap 1 is not used."""
  top = vehicle_max if levels == 3 else levels
  return range(top - 1, top - 1 - levels, -1)


def next_gap_personality(current: int, levels: int, vehicle_max: int) -> int:
  # A reduced cycle takes effect on the next press, without skipping its top gap.
  cycle = gap_cycle(levels, vehicle_max)
  return current - 1 if current in cycle[:-1] else cycle[0]


def selected_gap_cycle(params) -> range:
  vehicle_max = supported_gap_levels(params.get_int("LongitudinalPersonalityMax"))
  return gap_cycle(cruise_gap_levels(params.get_int("CruiseGapLevels"), vehicle_max), vehicle_max)


def set_start_gap(params) -> None:
  """The device starts with gap 3. A cycle without gap 3 (two levels) keeps the last gap."""
  if START_PERSONALITY in selected_gap_cycle(params):
    params.put_int("LongitudinalPersonality", START_PERSONALITY)
