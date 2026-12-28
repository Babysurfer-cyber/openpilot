"""The device column of both driving screens: which values are at fault (red), and when a hidden one is shown.

Tapping the CPU / DISK / MEM / VOLT column hides it (ShowDeviceState 0). A value that turns red still comes up for the
first NOTICE_S. After that the choice of the driver stands again (owner request 2026-12-28).
"""

CPU_LIMIT_C = 80.0      # average of the cores
MEMORY_LIMIT = 85       # % used
DISK_FREE_LIMIT = 15.0  # % free. The log deleter keeps 30 % free; below 7 % driving is not allowed (outOfSpace)
VOLTAGE_LIMIT = 11.8    # V, also the limit at which the device switches itself off with the ignition off
# 11.2 logged hours were below the voltage limit only in the first second of a log, for 0.5 s at most.
VOLTAGE_HOLD_S = 5.0

NOTICE_S = 10.0
# A value moving around its limit is one problem: it has to be normal this long before it counts as a new one.
REARM_S = 60.0


class LowVoltage:
  """At fault once the voltage has been below its limit for VOLTAGE_HOLD_S without a break. 0 is not a reading."""

  def __init__(self):
    self._since: float | None = None

  def update(self, voltage: float, now: float) -> bool:
    if not 0.0 < voltage < VOLTAGE_LIMIT:
      self._since = None
      return False
    if self._since is None:
      self._since = now
    return now - self._since >= VOLTAGE_HOLD_S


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
