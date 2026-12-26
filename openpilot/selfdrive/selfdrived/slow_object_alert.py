"""One alert per slow moving object that radard reports in our lane and that is not a lead yet (radarState.slowObject)."""
import math
from typing import Any


class SlowObjectAlert:
  MIN_INTERVAL_S = 10.0

  def __init__(self) -> None:
    self.alerted_id = 0
    self.last_alert_s = -math.inf

  def update(self, cs: Any, sm: Any, enabled: bool) -> bool:
    """True once for a new object. An object first seen while the driver uses a pedal, or within MIN_INTERVAL_S of
    the previous alert, may still alert afterwards while it is reported."""
    if not enabled or not sm.updated["radarState"] or not sm.valid["radarState"]:
      return False
    obj = sm["radarState"].slowObject
    if not obj.status or obj.objectId in (0, self.alerted_id):
      return False
    if not sm["carControl"].longActive or cs.brakePressed or cs.gasPressed or sm["longitudinalPlan"].fcw:
      return False
    now = sm.logMonoTime["radarState"] * 1e-9
    if now - self.last_alert_s < self.MIN_INTERVAL_S:
      return False
    self.alerted_id = int(obj.objectId)
    self.last_alert_s = now
    return True
