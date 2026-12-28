"""When a device value at fault is shown although the driver hid the column (owner request 2026-12-28).

Tapping the CPU / DISK / MEM / VOLT column hides it (ShowDeviceState 0). A CPU or MEM value that turns red still comes up
for the first NOTICE_S. After that the choice of the driver stands again. Used by both driving screens.
"""

NOTICE_S = 10.0
# A value moving around its limit is one problem: it has to be normal this long before it counts as a new one.
REARM_S = 60.0


class DeviceNotice:
  def __init__(self):
    self._since: dict[str, float] = {}
    self._last_bad: dict[str, float] = {}

  def update(self, name: str, bad: bool, now: float) -> bool:
    """Call it on every frame. True for the first NOTICE_S of a problem, also if the value is normal again by then."""
    if bad:
      if name not in self._last_bad or now - self._last_bad[name] > REARM_S:
        self._since[name] = now
      self._last_bad[name] = now
    return name in self._since and now - self._since[name] < NOTICE_S
