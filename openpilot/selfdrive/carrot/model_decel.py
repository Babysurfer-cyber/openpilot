"""Indirect use of the model longitudinal action through Carrot speed arbitration."""
import math

# The planner closes a gap to a speed cap slowly, so the cap has to look further ahead than the deceleration it should
# cause: with 1.5 s the car did about half of what the model asked for, with 2.5 s about as much (planner simulation).
PROJECTION_S = 2.5
MAX_AGE_S = 0.25
# The request hovers around 0 while cruising. Without this band the cap switched on and off about every second.
ON_ACCEL = -0.3
OFF_ACCEL = -0.1
# In the last metres of a stop the request fades to about 0 while the model still reports the stop.
STOP_MAX_KPH = 10.


# ScarabDecel: an answer is 0.2 s old when it comes out and is replaced 0.2 s later (scarabd.py).
SCARAB_MAX_AGE_S = 0.6


def _long_active(sm):
  # A cap below the current speed would otherwise switch the cruise on by itself (AutoCruiseControl).
  return sm.alive['carState'] and sm.valid['carState'] and sm.alive['carControl'] and sm['carControl'].longActive


def model_request(sm, now):
  """(desiredAcceleration, shouldStop) of a current frame of the steering model, or None."""
  if not (sm.alive['modelV2'] and sm.valid['modelV2'] and 0 <= now - sm.recv_time['modelV2'] <= MAX_AGE_S):
    return None
  model = sm['modelV2']
  if not model.timestampEof or not 0 <= now - model.timestampEof * 1e-9 <= MAX_AGE_S:
    return None
  # desiredVelocity is the maximum of the plan in this fork. Use the
  # longitudinal action, never the lateral/turn speed or a cruise setpoint.
  accel = model.action.desiredAcceleration
  return (accel, model.action.shouldStop) if math.isfinite(accel) else None


def scarab_request(sm, now):
  """The same from Scarab running next to the steering model (ScarabDecel 2 and 3), or None."""
  if not (sm.alive['scarabDecel'] and sm.valid['scarabDecel']):
    return None
  scarab = sm['scarabDecel']
  if not scarab.timestampEof or not 0 <= now - scarab.timestampEof * 1e-9 <= SCARAB_MAX_AGE_S:
    return None
  return (scarab.desiredAcceleration, scarab.shouldStop) if math.isfinite(scarab.desiredAcceleration) else None


def steering_is_scarab():
  """Scarab itself steers: scarabd.py does not run (process_config.scarab_decel) and modelV2 is Scarab's request."""
  from openpilot.common import big_model_catalog as catalog
  return catalog.internal_id() == 'scarab'


class ModelDecel:
  """Deceleration-only speed candidate in cluster km/h, the unit of carrot_serv's other speed sources.

  hold_stop: for a request that can end by itself while the car drives on (scarabd.py pauses). A stop it asked for then
  stays until it answers again, the driver presses the gas or a lead shows up; the car must not start on its own.
  """

  def __init__(self, request=model_request, *, hold_stop=False):
    self.request, self.hold_stop = request, hold_stop
    self.active = False
    self.holding = False

  @staticmethod
  def _waiting(sm):
    car_state = sm['carState']
    return car_state.vEgo * 3.6 < STOP_MAX_KPH and not car_state.gasPressed and not sm['radarState'].leadOne.status

  def update(self, sm, now, percent):
    usable = 0 < percent <= 200 and _long_active(sm)
    request = self.request(sm, now) if usable else None
    if request is None:
      self.active = False
      self.holding = usable and self.holding and self._waiting(sm)
      return 0. if self.holding else None
    self.holding = False
    accel, should_stop = request
    car_state = sm['carState']
    ego_kph = car_state.vEgo * 3.6
    if not (math.isfinite(ego_kph) and ego_kph >= 0):
      self.active = False
      return None

    # The only zero cap: the model reports a stop at walking pace. It holds until the model wants to go again. A stop
    # behind a lead stays with the radar, which also decides when to follow the lead away.
    if should_stop and ego_kph < STOP_MAX_KPH and not sm['radarState'].leadOne.status:
      self.active = True
      self.holding = self.hold_stop
      return 0.

    if accel <= ON_ACCEL:
      self.active = True
    elif accel >= OFF_ACCEL:
      self.active = False
    target = max(0., ego_kph + accel * PROJECTION_S * 3.6) * percent / 100.
    if not self.active or target >= ego_kph:
      return None
    # The planner multiplies the cruise speed by vCluRatio (vEgo / cluster speed); undo it as it applies it.
    ratio = car_state.vCluRatio
    target = max(1., target / ratio if ratio > 0.5 else target)
    return target if target < 200. else None
