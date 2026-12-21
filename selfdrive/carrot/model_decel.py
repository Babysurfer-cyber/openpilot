"""Indirect use of the model longitudinal action through Carrot speed arbitration."""
import math

PROJECTION_S = 1.5  # Same conversion interval as the planner's cut-in speed target.
MAX_AGE_S = 0.25


def model_decel_target(sm, now, ego_kph, percent):
  """Return a deceleration-only speed candidate in km/h, or None."""
  if not (0 < percent <= 200 and math.isfinite(ego_kph) and ego_kph > 0):
    return None
  if not (sm.alive['modelV2'] and sm.valid['modelV2'] and 0 <= now - sm.recv_time['modelV2'] <= MAX_AGE_S):
    return None
  model = sm['modelV2']
  if not model.timestampEof or not 0 <= now - model.timestampEof * 1e-9 <= MAX_AGE_S:
    return None

  # desiredVelocity is the maximum of the plan in this fork. Use the
  # longitudinal action, never the lateral/turn speed or a cruise setpoint.
  accel = model.action.desiredAcceleration
  if not math.isfinite(accel) or accel >= 0:
    return None
  projected = max(0., ego_kph + accel * PROJECTION_S * 3.6)
  target = projected * percent / 100.
  # Only a confirmed stop can produce a zero speed cap. Never turn a stop
  # prediction alone into an immediate zero-speed demand at cruising speed.
  if model.action.shouldStop and projected < 1.:
    target = 0
  else:
    target = max(1, round(target))
  return target if target < min(ego_kph, 200.) else None
