"""A car beyond the lead that drives much slower than the lead (ms-xy1.0, owner's request).

carrot-wip's stationary shadow (lead_selection.py) takes only a stopped object, and only while the lead leaves.
A moving return is a real vehicle, not a sign or a guardrail, so here the front radar alone is enough and the lead
may stay in the lane. Objects up to 3 m/s stay with the stationary shadow and its corner radar check.
"""
from __future__ import annotations

from collections.abc import Iterable
from dataclasses import replace
from typing import Any

from openpilot.selfdrive.carrot.radar_motion.lead_selection import (
  DPathLeadCandidate,
  DPathStationaryShadowTracker,
  STATIONARY_SHADOW_CONFIRMATION_S,
  STATIONARY_SHADOW_EQUIVALENCE_BRAKE_MPS2,
  STATIONARY_SHADOW_MAX_DPATH_M,
  STATIONARY_SHADOW_MAX_DREL_M,
  STATIONARY_SHADOW_MIN_PRIMARY_GAP_M,
)
from openpilot.selfdrive.carrot.radar_motion.primary import RadarPointSnapshot

# Owner's number, for every car beyond the lead, stopped or slower. Only a new one needs it: a car we already slow
# for stays when that slowing takes us below this speed.
SECOND_LEAD_MIN_CLUSTER_KPH = 60.0
SLOWER_LEAD_MIN_SPEED_DELTA_MPS = 20.0 / 3.6  # owner's number
SLOWER_LEAD_MIN_VLEAD_MPS = 3.0  # the corner radar limit of the stationary shadow
SLOWER_LEAD_RELEASE_DPATH_M = 1.25


def second_lead_speed_reached(v_ego: float, v_ego_cluster: float) -> bool:
  """The speed the driver reads on the instrument cluster, about 4 km/h above vEgo here; vEgo while there is none."""
  speed = v_ego_cluster if v_ego_cluster > 0.0 else v_ego
  return speed * 3.6 >= SECOND_LEAD_MIN_CLUSTER_KPH - 0.01  # whole km/h that went through a float32


def _stopping_point(d_rel: float, speed: float) -> float:
  return d_rel + speed * speed / (2.0 * STATIONARY_SHADOW_EQUIVALENCE_BRAKE_MPS2)


def is_slower_second_lead(point: RadarPointSnapshot, d_path: float, primary: dict[str, Any] | None) -> bool:
  """In the lane, beyond the lead, much slower, and asking for more slowing than the lead does."""
  if primary is None or not primary.get("status") or not point.measured or point.radar_track_state == 1:
    return False
  lead_d_rel, lead_speed = float(primary["dRel"]), float(primary["vLead"])
  return (
    point.v_lead > SLOWER_LEAD_MIN_VLEAD_MPS
    and lead_speed - point.v_lead >= SLOWER_LEAD_MIN_SPEED_DELTA_MPS
    and abs(d_path) <= STATIONARY_SHADOW_MAX_DPATH_M
    and lead_d_rel + STATIONARY_SHADOW_MIN_PRIMARY_GAP_M <= point.d_rel <= STATIONARY_SHADOW_MAX_DREL_M
    and _stopping_point(point.d_rel, point.v_lead) < _stopping_point(lead_d_rel, lead_speed)
  )


def second_lead_released(point: RadarPointSnapshot, d_path: float, primary: dict[str, Any] | None) -> bool:
  """A moving car held beyond the lead left the lane, or the lead is as slow as it is by now."""
  return point.v_lead > SLOWER_LEAD_MIN_VLEAD_MPS and (
    abs(d_path) > SLOWER_LEAD_RELEASE_DPATH_M
    or (primary is not None and bool(primary.get("status")) and point.v_lead >= float(primary["vLead"]))
  )


class SlowerSecondLeadTracker(DPathStationaryShadowTracker):
  """The nearest slower car, once the same track has stayed one for the whole confirmation time."""

  def update(self, time_s: float, candidates: Iterable[DPathLeadCandidate]) -> DPathLeadCandidate | None:
    values = tuple(candidates)
    active = next((value for value in values if value.identity == self._identity and self._continuous(time_s, value)), None)
    if active is None:
      active = min(values, key=lambda value: float(value.lead["dRel"]), default=None)
      if active is None:
        self.reset()
        return None
      self._identity, self._since_s = active.identity, time_s
    self._last_candidate, self._last_time_s = active, time_s
    if time_s - self._since_s < STATIONARY_SHADOW_CONFIRMATION_S:
      return None
    return replace(active, confirmed_stationary_shadow=True)
