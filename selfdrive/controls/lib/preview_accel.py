"""Mode 3. Estimate useful coasting time after a short acceleration, in SI units.

These are comfort heuristics, never brake requests or replacements for MPC obstacles.
"""
import math

PULSE_S = 2.0
# Seconds of useful travel after the pulse and before the transition to braking.
ALLOWANCE = ((2., 0.), (3., .25), (5., .50), (7., .75), (10., 1.))


def fraction(seconds):
  if seconds <= ALLOWANCE[0][0]:
    return 0.
  for (lo, a), (hi, b) in zip(ALLOWANCE, ALLOWANCE[1:]):
    if seconds <= hi:
      return a + (b - a) * (seconds - lo) / (hi - lo)
  return 1.


def preview_cap(v, ceiling, distance, target, decel, *, lead=False, follow=0., stop=0., accel=0.):
  """Distance is to the desired speed point, before the event's own buffer if any."""
  if not all(map(math.isfinite, (v, ceiling, distance, target, decel, follow, stop, accel))):
    return ceiling
  if min(v, ceiling, distance, decel) <= 0 or target < 0:
    return ceiling
  # Use a bounded reference pulse so a large cruise limit doesn't itself prevent a low-speed start.
  peak = v + min(1., ceiling) * PULSE_S
  if peak <= target:
    return ceiling
  moving = target if lead else 0.
  closing = peak - moving
  travel = ((v + peak) * .5 - moving) * PULSE_S
  # For a moving lead use the relative frame throughout, including braking.
  brake = (closing ** 2 - (target - moving) ** 2) / (2. * decel)
  transition = .5 + max(0., min(accel, 2.)) / 2.
  spare = distance - stop - peak * follow - travel - brake - closing * transition
  allowed = ceiling * fraction(spare / closing)
  # A bend just above our speed shouldn't lock us below its entry speed.
  return min(ceiling, max(allowed, (target - v) / PULSE_S))


def road_targets(sm, carrot, v):
  """Ignore stale packets and old schemas. A new empty list clears previous guidance."""
  if sm.alive['carrotMan'] and sm.valid['carrotMan']:
    age = (sm.logMonoTime['modelV2'] - sm.logMonoTime['carrotMan']) * 1e-9
    if -.2 <= age <= .5:
      for item in getattr(sm['carrotMan'], 'accelPreview', ()):
        if 0 < item.speedKph < 200 and 0 < item.distance <= 1000 and 0 < item.decel <= 10:
          yield item.source, max(.01, item.distance - max(age, 0.) * v), item.speedKph / 3.6, item.decel
  # Reuse a confirmed red stop owned by the planner. No inference from a light housing.
  if (getattr(getattr(carrot, 'trafficState', None), 'name', '') == 'red'
      and getattr(getattr(carrot, 'xState', None), 'name', '') == 'e2eStop'
      and getattr(carrot, 'user_stop_distance', -1) < 0 and 0 < carrot.stop_dist < 300):
    yield 'red', carrot.stop_dist, 0., carrot.comfort_brake


class PreviewLimiter:
  def __init__(self):
    self.cap = math.inf
    self.source = ''
    self.lead_cap = math.inf

  def update(self, x, ceiling, lead_active, roads, dt):
    if not x.engaged:
      self.cap = self.lead_cap = math.inf
      self.source = ''
      return ceiling
    if not lead_active:
      self.lead_cap = math.inf
    elif x.lead.status:
      self.lead_cap = preview_cap(x.v_ego, ceiling, x.lead.dRel, max(0., x.lead.vLead), x.comfort_brake,
                                  lead=True, follow=x.t_follow, stop=x.stop_distance, accel=x.a_ego)
    # A short lead dropout retains only that lead's previous cap, never stale road data.
    target, source = (self.lead_cap, 'lead') if self.lead_cap < ceiling else (ceiling, '')
    for name, distance, speed, decel in roads:
      if speed >= max(x.v_cruise, x.v_ego):
        continue
      candidate = preview_cap(x.v_ego, ceiling, distance, speed, decel, accel=x.a_ego)
      if candidate < target:
        target, source = candidate, name
    self.source = source
    if not math.isfinite(self.cap):
      if not source:
        return ceiling
      self.cap = max(target, x.a_desired, x.a_target)
    # Keep a negative input limit entirely under the caller's control.
    self.cap = max(0., self.cap + max(-.5 * dt, min(dt, target - self.cap)))
    if not source and self.cap >= ceiling:
      self.cap = math.inf
    return min(ceiling, self.cap)
