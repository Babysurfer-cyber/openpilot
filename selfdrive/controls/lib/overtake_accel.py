"""Automatic overtake: allow up to 1.5 times the configured speed-band acceleration while overtaking.

CruiseMaxVals0..6 (x0.01 m/s^2 at 0/10/40/60/80/110/140 km/h) cap the cruise acceleration in 'acc' mode. While the
automatic overtake is overtaking, that cap may rise to OVERTAKE_ACCEL_GAIN x the configured value:
- overtaking = modelV2.meta.autoOvertakeState 2 (left signal, left lane change, passing in lane 1) or 4 (mode 2's left
  torque request). The return (3, 5), mode 2's return check in lane 1 (0) and ARMED (1) keep the configured values.
- only the upper limit rises. The MPC still follows the lead and keeps its distance; the turn, coast and cut-in limits
  and every lower limit apply unchanged on top of it.
- never above ACCEL_MAX (opendbc's longitudinal limit, which panda safety also enforces): no limit is bypassed.
- the Eco / Safe drive-mode factor (< 1) still reduces it (1.5 x configured x factor); the High mode factor (1.2)
  does not stack above 1.5 x configured. The limit is never below the normal one.
- the gain ramps in (GAIN_UP_PER_S) and out (GAIN_DOWN_PER_S), so the limit never steps when the overtake starts, is
  cancelled or ends.
- a modelV2 that is not alive or not valid counts as not overtaking.
"""
from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.realtime import DT_MDL

OVERTAKE_STATES = (2, 4)
OVERTAKE_ACCEL_GAIN = 1.5
GAIN_UP_PER_S = 0.5     # 1x -> 1.5x in 1 s
GAIN_DOWN_PER_S = 0.25  # 1.5x -> 1x in 2 s


def _state(value) -> int:
  try:
    return int(getattr(value, "raw", value))
  except (TypeError, ValueError):
    return 0


class OvertakeAccelBoost:
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.gain = 1.0
    self.overtaking = False

  def update(self, model_ok: bool, overtake_state) -> float:
    """Called every planner cycle. Returns the current gain (1.0 .. OVERTAKE_ACCEL_GAIN)."""
    self.overtaking = bool(model_ok) and _state(overtake_state) in OVERTAKE_STATES
    if self.overtaking:
      self.gain = min(OVERTAKE_ACCEL_GAIN, self.gain + GAIN_UP_PER_S * self.dt)
    else:
      self.gain = max(1.0, self.gain - GAIN_DOWN_PER_S * self.dt)
    return self.gain


def overtake_accel_limit(configured: float, drive_factor: float, gain: float, accel_max: float = ACCEL_MAX) -> float:
  """Upper acceleration limit: configured x drive_factor normally, up to configured x gain while overtaking."""
  normal = configured * drive_factor
  if gain <= 1.0:
    return normal
  boosted = min(configured * gain * min(drive_factor, 1.0), accel_max)
  return max(normal, boosted)
