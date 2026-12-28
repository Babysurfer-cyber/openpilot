"""Corner radar cars that the front radar sees too. For the screen only, never for control.

RadarD keeps such a car as one corner track. The driving screen marks it as seen by both radars
(ShowRadarInfo 0), so the pairing RadarD already makes is kept for a moment when it breaks:
without that the colour of the mark would flicker.
"""
from __future__ import annotations

from collections.abc import Iterable

HOLD_S = 0.5

Identity = tuple[str, int]


class FrontRadarSeen:
  def __init__(self) -> None:
    self._until: dict[Identity, float] = {}

  def update(self, time_s: float, paired: Iterable[Identity]) -> None:
    """`paired`: the corner tracks that have a front radar track now."""
    until = time_s + HOLD_S
    self._until = {identity: t for identity, t in self._until.items() if time_s <= t <= until}
    self._until.update(dict.fromkeys(paired, until))

  def __contains__(self, identity: object) -> bool:
    return identity in self._until
