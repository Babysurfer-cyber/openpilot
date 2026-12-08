"""Physical turn-signal confirmation before an ATC lane change starts.

The ATC lamp request (modelV2.meta.atcBlinker, CanfdBlinkerKick) is only a request: the car may not light it
(CAN limits, ECU protection, a driver input in between). Without a check, an ATC change could start before or
without a visible turn signal, and the one-frame start triggers (solid -> dashed edge, BSD release, the next lane
appearing) also skipped LaneChangeDelay.

On cars that report raw lamp feedback (carState.blinkerLampMonitorAvailable):
- an ATC change starts only after the requested lamp was seen lit (left/rightBlinkerLampRaw, with fresh
  blinkerLampFeedbackValid) and has been signaling for at least LaneChangeDelay;
- the normal OFF phase of the flash does not count as a failure; a lamp off for longer than LAMP_LOST_S, lost
  feedback or the opposite lamp (also the hazard) restart the confirmation, so a new start waits for the lamp again.

On every car, all ATC start paths wait for LaneChangeDelay after the request.

No fixed minimum signal time is added: the driver's LaneChangeDelay is the only wait after the lamp is seen. A
change that already started keeps the existing policy (a lamp ending mid-change does not cancel it).
"""
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_NONE, BLINKER_RIGHT
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import LAMP_LOST_S


class AtcLampConfirm:
  def __init__(self):
    self.direction = BLINKER_NONE
    self.reason = ""
    self._restart()

  def _restart(self, reason=""):
    self.confirmed = False
    self.on_timer = 0.0
    self.off_timer = 0.0
    self.reason = reason

  def update(self, carstate, direction: int):
    if direction not in (BLINKER_LEFT, BLINKER_RIGHT):
      self.direction = BLINKER_NONE
      self._restart()
      return
    if direction != self.direction:
      self.direction = direction
      self._restart()
    if not getattr(carstate, "blinkerLampMonitorAvailable", False):
      self.reason = ""
      return
    if not carstate.blinkerLampFeedbackValid:
      self._restart("lamp feedback unavailable")
      return
    left, right = bool(carstate.leftBlinkerLampRaw), bool(carstate.rightBlinkerLampRaw)
    own, opposite = (left, right) if direction == BLINKER_LEFT else (right, left)
    if opposite:
      self._restart("opposite lamp")
      return
    if own:
      if not self.confirmed:
        self.confirmed = True
        self.on_timer = 0.0
      self.off_timer = 0.0
      self.reason = ""
    else:
      self.off_timer += DT_MDL
    if self.confirmed:
      self.on_timer += DT_MDL
      if self.off_timer > LAMP_LOST_S:
        self._restart("lamp stopped")
    elif not self.reason:
      self.reason = "lamp not lit yet"

  def ready(self, carstate, lane_change_delay: float) -> bool:
    if not getattr(carstate, "blinkerLampMonitorAvailable", False):
      return True
    return bool(carstate.blinkerLampFeedbackValid and self.confirmed and self.on_timer >= lane_change_delay - 1e-9)
