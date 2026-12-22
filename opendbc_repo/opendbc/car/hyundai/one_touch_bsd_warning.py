"""EV6 cluster, display only: the lane beside a one-touch lane change in amber while its blind spot is occupied.

The factory warns by itself only for a car in its own zone. In 29 logged factory warnings the sound starts 0.2 s after
the lamp and lasts 1.75 s (BLINDSPOTS_REAR_CORNERS WARNING_SOUND_*; the microphone rises 15 dB with that bit and not at
all without it). Every other blind spot detection is silent: a car beside the front corner, one the rear corner radar
reports outside the factory's zone, one within its hold, or a mirror light that repeats without sound. The amber lane
covers those, so it is hidden only while the factory really sounds.
"""

# A lit mirror light becomes a sounding warning 0.2 s after the lamp. Wait that long before the first amber frame.
STOCK_SOUND_WAIT_NS = 300_000_000


class OneTouchBsdWarning:
  def __init__(self):
    self.shown = 0
    self.stock_lit_ns = 0

  def update(self, cs, lat_active):
    """0 none, 1 left lane, 2 right lane."""
    direction = _requested(cs) if lat_active else 0
    lit = bool(direction and cs.stock_bsd[direction - 1])
    if not lit:
      self.stock_lit_ns = 0
    elif self.stock_lit_ns == 0:
      self.stock_lit_ns = cs.bsd_reference_ns
    waiting = lit and self.shown != direction and cs.bsd_reference_ns - self.stock_lit_ns < STOCK_SOUND_WAIT_NS
    self.shown = 0 if not direction or waiting or cs.stock_bsd_sound[direction - 1] else direction
    return self.shown


def _requested(cs):
  """Direction of the driver's one-touch with BSD on that side, as DesireHelper sees it (one_touch_bsd.py)."""
  car = cs.out
  if not cs.MD_valid or not car.canValid or car.gearShifter != "drive" or car.blinkerLever == 2:
    return 0
  direction = int(getattr(cs.MD.meta, "oneTouchObstacleDirection", 0))
  if direction not in (1, 2) or (car.leftBlinker, car.rightBlinker) != (direction == 1, direction == 2):
    return 0
  return direction


def lfa_warning_fields(direction):
  if direction == 1:
    return {"LKA_WARNING_LEFT_CANDIDATE": 1}
  if direction == 2:
    return {"LKA_WARNING": 1}
  return {}
