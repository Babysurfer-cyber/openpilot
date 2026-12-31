#!/usr/bin/env python3
"""Independent RadarD using vision primary matching and physical dPath leadTwo."""

from __future__ import annotations

import math
from collections.abc import Iterable
from typing import Any

from openpilot.cereal import car, log, messaging
from openpilot.common.params import Params
from opendbc.car.hyundai.values import HyundaiExtFlags, HyundaiFlags
from openpilot.selfdrive.carrot.radar import effective_radar_track_mode
from openpilot.selfdrive.carrot.radar_motion.coordinates import device_yaw_to_radar
from openpilot.selfdrive.carrot.radar_motion.timing import front_radar_distance_delay_s
from openpilot.selfdrive.carrot.radar_motion.nose_in import (
  LowSpeedNoseInDetector,
  NoseInHoldChange,
  lane_line_offsets,
  lead_positions,
  merge_cutin_risk,
  merge_lead_two,
  points_from_live_tracks,
)
from openpilot.selfdrive.carrot.radar_motion import slow_object
from openpilot.selfdrive.carrot.radar_motion.line_object import LineObjectDetector, LineSide
from openpilot.selfdrive.carrot.radar_motion.primary import vision_lead_from_model
from openpilot.selfdrive.carrot.radar_motion import (
  DPathRadarController,
  RADAR_MOTION_MAX_TIME_SKEW_S,
)


CORNER_RADAR_FLAGS = int(
  HyundaiExtFlags.CORNER_RADAR_OBJECTS_235
  | HyundaiExtFlags.CORNER_RADAR_OBJECTS_180
)
PRODUCTION_CUT_IN_SENSITIVITY = 3
NOSE_IN_PARAM = "LowSpeedNoseIn"  # 0 off, 1 shadow (log only), 2 apply (leadTwo), 3 also ease off before the nose is in
NOSE_IN_APPLY = 2
NOSE_IN_PREVIEW = 3
SLOW_OBJECT_PARAM = "SlowObjectAhead"  # 0 off, 1 alert, screen mark and log, 2 also leadTwo
SLOW_OBJECT_APPLY = 2
CENTERING_PARAM = "LanelessCentering"  # above 0: watch the lane lines for controlsd
CENTERING_READ_FRAMES = 20
MAX_POSE_AGE_S = 0.20
MAX_POSE_FUTURE_S = 0.05
EMPTY_LEAD = {
  "dRel": 0.0,
  "yRel": 0.0,
  "vRel": 0.0,
  "aRel": 0.0,
  "vLead": 0.0,
  "aLead": 0.0,
  "dPath": 0.0,
  "vLat": 0.0,
  "vLeadK": 0.0,
  "aLeadK": 0.0,
  "fcw": False,
  "status": False,
  "aLeadTau": 0.0,
  "modelProb": 0.0,
  "radar": False,
  "radarTrackId": -1,
  "jLead": 0.0,
  "score": 0.0,
  "cutOutTime": 0.0,
  "cutOutConfidence": 0.0,
}


def empty_lead() -> dict[str, Any]:
  return EMPTY_LEAD.copy()


def corner_radar_enabled(CP: car.CarParams, enable_corner_radar: int) -> bool:
  return (
    CP.brand == "hyundai"
    and bool(int(CP.flags) & int(HyundaiFlags.CANFD))
    and enable_corner_radar > 0
    and bool(int(CP.extFlags) & CORNER_RADAR_FLAGS)
  )


def _yaw_rate(live_pose: Any) -> float | None:
  angular_velocity = getattr(live_pose, "angularVelocityDevice", None)
  if (
    angular_velocity is not None
    and bool(getattr(angular_velocity, "valid", False))
    and bool(getattr(live_pose, "inputsOK", False))
    and bool(getattr(live_pose, "sensorsOK", False))
  ):
    value = float(getattr(angular_velocity, "z", 0.0))
    if math.isfinite(value):
      return device_yaw_to_radar(value)
  return None


def _model_measurement_time_s(sm: messaging.SubMaster) -> float:
  """Use the camera exposure time, not model publication time."""
  timestamp_eof_ns = int(getattr(sm["modelV2"], "timestampEof", 0))
  model_log_ns = int(sm.logMonoTime["modelV2"])
  return float(timestamp_eof_ns if timestamp_eof_ns > 0 else model_log_ns) * 1e-9


def _param_int(params: Params, key: str, default: int = 0) -> int:
  try:
    return int(params.get_int(key))
  except Exception:
    return default


def _line_object(side: LineSide) -> dict[str, Any]:
  return {"valid": side.valid, "status": side.status, "moving": side.moving, "dRel": side.d_rel, "outside": side.outside}


def _log_nose_in(fields: dict[str, Any]) -> None:
  from openpilot.common.swaglog import cloudlog
  cloudlog.event("nose_in_shadow", **fields)


def _log_slow_object(fields: dict[str, Any]) -> None:
  from openpilot.common.swaglog import cloudlog
  cloudlog.event("slow_object_ahead", **fields)


def _log_nose_in_apply(fields: dict[str, Any]) -> None:
  from openpilot.common.swaglog import cloudlog
  cloudlog.event("nose_in_apply", **fields)


class DPathRadarD:
  """Own and publish radarState without importing controls.radard."""

  def __init__(self, CP: car.CarParams) -> None:
    params = self._params = Params()
    enable_radar_tracks = effective_radar_track_mode(
      CP.brand,
      CP.radarUnavailable,
      params.get_int("EnableRadarTracks"),
    )
    self._controller_config = dict(
      prefer_corner_radar=corner_radar_enabled(
        CP,
        params.get_int("EnableCornerRadar"),
      ),
      enable_radar_tracks=enable_radar_tracks,
      cut_in_sensitivity=PRODUCTION_CUT_IN_SENSITIVITY,
      front_radar_measurement_delay_s=front_radar_distance_delay_s(CP),
      production_live_tracks=True,
    )
    self.controller = DPathRadarController(**self._controller_config)
    self._inputs_ready = True
    self.radar_state = log.RadarState.new_message()
    self.radar_state_valid = False
    nose_in_mode = _param_int(params, NOSE_IN_PARAM)
    self.nose_in = LowSpeedNoseInDetector(
      apply=nose_in_mode >= NOSE_IN_APPLY, preview=nose_in_mode >= NOSE_IN_PREVIEW,
    ) if nose_in_mode >= 1 else None
    self.nose_in_log = _log_nose_in
    self.nose_in_apply_log = _log_nose_in_apply
    slow_object_mode = _param_int(params, SLOW_OBJECT_PARAM)
    self.slow_object = slow_object.SlowObjectDetector() if slow_object_mode >= 1 else None
    self.slow_object_apply = slow_object_mode >= SLOW_OBJECT_APPLY
    self.slow_object_log = _log_slow_object
    self.line_object = LineObjectDetector()
    self.line_object_failed = False
    self._frame = 0
    self._centering = False

  def update(self, sm: messaging.SubMaster, rr: car.RadarData) -> None:
    self.radar_state_valid = sm.all_checks()
    # Cap'n Proto arenas cannot reclaim replaced lists/structs. Keeping this
    # builder across frames retains old allocations for the whole drive, even
    # though publish() copies only the currently reachable data.
    self.radar_state = log.RadarState.new_message()
    self.radar_state.mdMonoTime = sm.logMonoTime["modelV2"]
    self.radar_state.carStateMonoTime = sm.logMonoTime["carState"]
    self.radar_state.radarErrors = rr.errors

    model_time_s = _model_measurement_time_s(sm)
    radar_time_s = float(sm.logMonoTime["liveTracks"]) * 1e-9
    model_publication_s = float(sm.logMonoTime["modelV2"]) * 1e-9
    pose_time_s = float(sm.logMonoTime["livePose"]) * 1e-9
    yaw_rate = _yaw_rate(sm["livePose"])
    v_ego = float(sm["carState"].vEgo)
    # Unknown yaw must not look like a straight road. Discard the old motion
    # history on feed loss, so a reconnect cannot complete a stale maneuver.
    self.radar_state_valid = bool(
      self.radar_state_valid
      and yaw_rate is not None
      and math.isfinite(v_ego)
      and model_time_s > 0.0
      and radar_time_s > 0.0
      and pose_time_s > 0.0
      and -MAX_POSE_FUTURE_S <= model_publication_s - pose_time_s <= MAX_POSE_AGE_S
      and abs(model_time_s - radar_time_s) <= RADAR_MOTION_MAX_TIME_SKEW_S
    )
    if not self.radar_state_valid:
      if self._inputs_ready:
        self.controller = DPathRadarController(**self._controller_config)
        if self.nose_in is not None:
          self._log_nose_in_changes([self.nose_in.reset()])
        if self.slow_object is not None:
          for record in self.slow_object.reset():
            self.slow_object_log(record.log_fields())
      self._inputs_ready = False
      return
    self._inputs_ready = True
    time_s = (
      model_time_s
      if model_time_s > 0.0
      else 1e-9 * max(sm.logMonoTime.values())
    )
    output = self.controller.update(
      time_s=time_s,
      v_ego=v_ego,
      radar_points=rr.points,
      model=sm["modelV2"],
      yaw_rate_rad_s=yaw_rate,
      radar_to_model_time_s=model_time_s - radar_time_s,
      v_ego_cluster=float(sm["carState"].vEgoCluster),
    )
    sources = {int(point.trackId): str(point.radarSource) for point in rr.points}

    def with_source(lead):
      value = dict(lead) if lead else empty_lead()
      if value.get("radar"):
        value.setdefault("radarSource", sources.get(int(value.get("radarTrackId", -1)), "frontRadar"))
      return value

    self.radar_state.leadOne = with_source(output.lead_one)
    self.radar_state.leadTwo = with_source(output.lead_two)
    self.radar_state.leadLeft = with_source(output.lead_left)
    self.radar_state.leadRight = with_source(output.lead_right)
    self.radar_state.leadsLeft = [with_source(lead) for lead in output.leads_left]
    self.radar_state.leadsCenter = [with_source(lead) for lead in output.leads_center]
    self.radar_state.leadsRight = [with_source(lead) for lead in output.leads_right]
    self.radar_state.leadsCutIn = [with_source(lead) for lead in output.leads_cutin]
    self.radar_state.leadCutInRisk = with_source(output.lead_cutin_risk)
    self.radar_state.leadsLeft2 = [with_source(lead) for lead in output.leads_left2]
    self.radar_state.leadsRight2 = [with_source(lead) for lead in output.leads_right2]
    self._update_nose_in(time_s, v_ego, sm, rr, output)
    self._update_slow_object(time_s, v_ego, sm, rr, output)
    self._update_line_objects(time_s, v_ego, sm, rr)

  def _update_nose_in(self, time_s: float, v_ego: float, sm: messaging.SubMaster, rr: car.RadarData, output: Any) -> None:
    """Log low-speed nose-ins; in apply mode publish a held nose as leadTwo, in preview mode one about to come in as a risk."""
    if self.nose_in is None:
      return
    try:
      lead_one = output.lead_one if output.lead_one and output.lead_one.get("status", True) else None
      car_state, preview = sm["carState"], {}
      if self.nose_in.preview:
        preview = {
          "lane_lines": lane_line_offsets(sm["modelV2"]),
          "blinkers": (bool(car_state.leftBlinker), bool(car_state.rightBlinker)),
        }
      events = self.nose_in.update(
        time_s=time_s,
        v_ego=v_ego,
        steering_deg=float(car_state.steeringAngleDeg),
        points=points_from_live_tracks(rr.points),
        lead_one_d=float(lead_one["dRel"]) if lead_one is not None else None,
        recognised_positions=lead_positions((output.lead_one, output.lead_two, *output.leads_cutin)),
        vision=vision_lead_from_model(sm["modelV2"]),
        **preview,
      )
      for event in events:
        self.nose_in_log(event.log_fields())
      self._log_nose_in_changes(self.nose_in.hold_changes)
      lead_two = merge_lead_two(self.nose_in.lead, output.lead_one, output.lead_two)
      if self.nose_in.apply and lead_two is not None and lead_two is self.nose_in.lead:
        self.radar_state.leadTwo = {**empty_lead(), **lead_two}
      risk = merge_cutin_risk(self.nose_in.preview_lead, output.lead_cutin_risk)
      if risk is not None and risk is self.nose_in.preview_lead:
        self.radar_state.leadCutInRisk = {**empty_lead(), **risk}
    except Exception:
      # The detector must never interrupt the radar: drop it and keep the controller's leads.
      self.nose_in = None
      try:
        from openpilot.common.swaglog import cloudlog
        cloudlog.exception("nose_in_shadow disabled")
      except Exception:
        pass

  def _update_slow_object(self, time_s: float, v_ego: float, sm: messaging.SubMaster, rr: car.RadarData, output: Any) -> None:
    """Publish and log a slow moving object in our lane that only the radars see; in apply mode also as leadTwo."""
    if self.slow_object is None:
      return
    try:
      car_state, model = sm["carState"], sm["modelV2"]
      records = self.slow_object.update(
        time_s=time_s,
        v_ego=v_ego,
        steering_deg=float(car_state.steeringAngleDeg),
        blinker=bool(car_state.leftBlinker or car_state.rightBlinker),
        points=slow_object.points_from_live_tracks(rr.points),
        lane=lambda: slow_object.lane_geometry_from_model(model),
        leads=(output.lead_one, output.lead_two),
        stock_accel=float(car_state.stockSccAccel) if car_state.stockSccAccelValid else None,
        driver_brake=bool(car_state.brakePressed),
      )
      lead = self.slow_object.lead() if self.slow_object_apply else None
      if lead is not None:
        current = self.radar_state.leadTwo
        lead_two = current.to_dict() if current.status else None
        lead = slow_object.merge_lead_two(lead, output.lead_one, lead_two)
        lead = None if lead is lead_two else lead
      obj = self.slow_object.object
      for record in records:
        self.slow_object_log({**record.log_fields(), "apply": self.slow_object_apply})
      if obj is not None:
        self.radar_state.slowObject = {
          "status": True, "objectId": obj.object_id, "dRel": obj.point.d_rel, "yRel": obj.point.y_rel,
          "vLead": obj.point.v_object, "knownLead": obj.known_lead, "applied": lead is not None,
          "radarTrackId": obj.point.track_id,
        }
      if lead is not None:
        self.radar_state.leadTwo = {**empty_lead(), **lead}
    except Exception:
      # The detector must never interrupt the radar: drop it and keep the controller's leads.
      self.slow_object = None
      try:
        from openpilot.common.swaglog import cloudlog
        cloudlog.exception("slow_object_ahead disabled")
      except Exception:
        pass

  def _update_line_objects(self, time_s: float, v_ego: float, sm: messaging.SubMaster, rr: car.RadarData) -> None:
    """Publish what is on the lines of our lane; not valid (the default) keeps LanelessCentering from pulling."""
    if self._frame % CENTERING_READ_FRAMES == 0:
      self._centering = _param_int(self._params, CENTERING_PARAM) > 0
      if not self._centering:
        self.line_object.reset()
    self._frame += 1
    if not self._centering or self.line_object_failed:
      return
    try:
      car_state = sm["carState"]
      left, right = self.line_object.update(
        time_s=time_s,
        v_ego=v_ego,
        points=slow_object.points_from_live_tracks(rr.points),
        model=sm["modelV2"],
        blindspot=(bool(car_state.leftBlindspot), bool(car_state.rightBlindspot)),
      )
      self.radar_state.lineObjectLeft = _line_object(left)
      self.radar_state.lineObjectRight = _line_object(right)
    except Exception:
      # Never interrupt the radar. Without the detector LanelessCentering stays released.
      self.line_object_failed = True
      try:
        from openpilot.common.swaglog import cloudlog
        cloudlog.exception("line_object disabled")
      except Exception:
        pass

  def _log_nose_in_changes(self, changes: Iterable[NoseInHoldChange | None]) -> None:
    for change in changes:
      if change is not None:
        self.nose_in_apply_log(change.log_fields())

  def publish(self, pm: messaging.PubMaster) -> None:
    radar_msg = messaging.new_message("radarState")
    radar_msg.valid = self.radar_state_valid
    radar_msg.radarState = self.radar_state
    pm.send("radarState", radar_msg)
