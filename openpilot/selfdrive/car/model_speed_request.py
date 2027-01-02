"""ApplyModelSpeed asks before it raises the set speed (owner request 2027-01-02, as sunnypilot does for a speed limit).

Outside Auto Mode the driving model may offer a higher set speed for a few seconds. One short RES + takes it, an
unanswered offer goes away and the set speed stays. Lowering needs no approval and Auto Mode never comes here.
"""
from openpilot.common.realtime import DT_CTRL

STEP_KPH = 5.0  # offers are round numbers, and only worth a question when this far above the set speed
HOLD_S = 1.0  # the model has to want it this long
OFFER_S = 5.0  # how long the driver may answer
SEEN_S = 0.3  # a press that began earlier than this was not an answer
WITHDRAW_KPH = 3.0  # the model no longer wants the offered speed
QUIET_S = 30.0  # after an offer that was not taken
TAKEN_QUIET_S = 5.0  # after one that was: the model speed follows the car up


class ModelSpeedRequest:
  def __init__(self, dt: float = DT_CTRL):
    self.dt = dt
    self.offer_kph = 0.0  # shown to the driver, 0 without an offer
    self._set_kph = 0.0
    self._shown = 0.0
    self._held = 0.0
    self._quiet = 0.0

  def update(self, wanted_kph: float, set_kph: float, button_held: bool) -> bool:
    """wanted_kph: what the model may offer now, 0 while nothing may be offered. True in the cycle an offer begins."""
    self._quiet = max(0.0, self._quiet - self.dt)
    if self.offer_kph:
      if wanted_kph < self.offer_kph - WITHDRAW_KPH or abs(set_kph - self._set_kph) >= 0.5 or self._shown >= OFFER_S:
        self._end(QUIET_S)
      elif not button_held:  # a press that has begun may still become the answer
        self._shown += self.dt
      return False

    offer = wanted_kph // STEP_KPH * STEP_KPH
    if offer < set_kph + STEP_KPH or button_held or self._quiet > 0.0:
      self._held = 0.0
      return False
    self._held += self.dt
    if self._held < HOLD_S:
      return False
    self.offer_kph, self._set_kph, self._shown, self._held = offer, set_kph, 0.0, 0.0
    return True

  def take(self) -> float:
    """The driver pressed RES +: the offered speed, or 0 when there was none to answer."""
    if self._shown < SEEN_S:
      return 0.0
    offer = self.offer_kph
    if offer:
      self._end(TAKEN_QUIET_S)
    return offer

  def _end(self, quiet: float) -> None:
    self.offer_kph, self._shown, self._quiet = 0.0, 0.0, quiet
