"""Compare existing and experimental lane estimates using local rlogs.

Run with python -m openpilot.tools.replay.lane_fusion_replay rlog.zst [rlog.zst ...].
Pass consecutive segments in order to preserve confirmation history.
"""
import argparse
from collections import Counter
from copy import copy
import json
import math
from pathlib import Path
from zipfile import ZipFile

import zstandard

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import AtcPhase, AutoOvertake, atc_phase, overtake_mode
from openpilot.selfdrive.controls.lib.desire_lib.bus_lane_schedule import BusOperation
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT, LaneChangeState
from openpilot.selfdrive.controls.lib.desire_lib.lane_number import LaneContext
from openpilot.selfdrive.controls.lib.desire_lib.lane_position import _sample_y
from openpilot.selfdrive.controls.lib.desire_lib.side_state import side_bsd_data_valid
from openpilot.tools.replay.lane_fusion import LaneFusion, SideEvidence, numbering_gate

NS = 1_000_000_000
INPUT_AGE_NS = {"carState": int(0.1 * NS), "carControl": int(0.1 * NS),
                "radarState": int(10 * DT_MDL * NS), "carrotMan": int(10 * DT_MDL * NS)}
REPORT_PERIOD_S = 1.0


def _finite(value: float) -> float | None:
  return round(value, 3) if math.isfinite(value) else None


def _side_json(side: SideEvidence) -> dict:
  return {"shape": side.shape, "reason": side.reason, "width": _finite(side.width_m) if side.width_m is not None else None,
          "shoulder": _finite(side.shoulder_m) if side.shoulder_m is not None else None}


def _numbering(lanes) -> dict:
  return {"physical": lanes.physical_lane, "general": lanes.general_lane, "source": lanes.physical_lane_source,
          "bus": lanes.bus_lane.name, "bus_operation": lanes.bus_operation.name,
          "confidence": lanes.confidence.name, "conflict": lanes.mismatch,
          "stable_s": _finite(lanes._stable_timer) if lanes.physical_lane else 0.0, "crossings": lanes.crossings}


def _selected_side(atc_type: str) -> int:
  parts = atc_type.split()
  return BLINKER_LEFT if "left" in parts else BLINKER_RIGHT if "right" in parts else 0


def _fresh(event, now: int, name: str) -> bool:
  return bool(event is not None and event.valid and 0 <= now - event.logMonoTime < INPUT_AGE_NS[name])


class LaneReplay:
  def __init__(self) -> None:
    self.settings: dict[str, bytes] = {}
    self.latest: dict = {}
    self.context = LaneContext()
    self.fusion = LaneFusion()
    self.overtake = AutoOvertake()
    self.prev_state, self.prev_direction = LaneChangeState.off, None
    self.last_model_ns = 0

  def update(self, event) -> dict | None:
    which = event.which()
    if which == "initData":
      self.settings = {x.key: bytes(x.value) for x in event.initData.params.entries}
    if which in INPUT_AGE_NS:
      self.latest[which] = event
    if which != "modelV2":
      return None

    now = event.logMonoTime
    if 0 < self.last_model_ns and now - self.last_model_ns > 2 * DT_MDL * NS:
      self.context.reset()
      self.fusion = LaneFusion()
      self.overtake = AutoOvertake()
      self.prev_state, self.prev_direction = LaneChangeState.off, None
    if now <= self.last_model_ns:
      return None
    self.last_model_ns = now
    input_valid = {name: _fresh(self.latest.get(name), now, name) for name in INPUT_AGE_NS}
    if not event.valid or not input_valid["carState"]:
      self.context.reset()
      self.fusion = LaneFusion()
      self.overtake = AutoOvertake()
      self.prev_state, self.prev_direction = LaneChangeState.off, None
      return {"unavailable": "model or carState unavailable", "fresh": input_valid}

    md, car = event.modelV2, self.latest["carState"].carState
    state, direction = self.prev_state, self.prev_direction
    self.prev_state, self.prev_direction = md.meta.laneChangeState, md.meta.laneChangeDirection
    apply_schedule = self.settings.get("BusLaneSchedule") == b"1"
    # No jurisdiction/schedule assumptions are made for a log with a blue line.
    bus_operation = BusOperation.UNKNOWN
    self.context.update(md, car, state, direction, bus_operation=bus_operation, apply_schedule=apply_schedule)
    position, baseline = self.context.lane, self.context.lanes
    topology, reason = self.fusion.update(position, md, car, state, direction, model_ns=now,
                                           bus_operation=bus_operation, apply_schedule=apply_schedule)

    guidance = self.latest["carrotMan"].carrotMan if input_valid["carrotMan"] else None
    atc_type = str(guidance.atcType) if guidance is not None else ""
    phase = atc_phase(atc_type)
    side = _selected_side(atc_type)
    active_request = side and phase == AtcPhase.ACTIVE and atc_type in ("atc left", "atc right", "turn left", "turn right")
    baseline_gate, candidate_gate = (self.context.atc_lane_gate(side), numbering_gate(self.fusion.lanes, side)) if side else (None, None)
    atc = {
      "type": atc_type, "phase": phase.name, "side": side,
      "dist_m": guidance.xDistToTurn if guidance is not None else None,
      "navi": ("vehicle" if guidance.vehicleNaviAtcActive else "carrot") if guidance is not None else None,
      "active_request_type": bool(active_request), "baseline_gate": baseline_gate, "candidate_gate": candidate_gate,
      "published_blinker": md.meta.atcBlinker, "published_desire": str(md.meta.desire),
      "published_block": md.meta.laneChangeBlocked, "published_wait": str(md.meta.laneChangeWaitReason),
      "published_log": str(md.meta.desireLog),
    }
    overtake = self._overtake(car, md, state, direction, input_valid, apply_schedule, bus_operation)
    w = [_sample_y(line) for line in md.laneLines]
    return {
      "road": {"link": car.navLinkClass, "nav_valid": car.navDataValid,
               "map_count": car.vehicleNaviMapLaneCount, "map_valid": car.vehicleNaviMapLaneCountValid},
      "oem": {"left": car.leftLaneLine, "right": car.rightLaneLine, "valid": car.laneLineInfoValid},
      "vision": {
        "line_probability": [_finite(x) for x in md.laneLineProbs],
        "line_std": [_finite(x) for x in md.laneLineStds], "edge_std": [_finite(x) for x in md.roadEdgeStds],
        "edges_m": [_finite(_sample_y(edge)) for edge in md.roadEdges],
        "road_width_m": _finite(topology.road_width_m) if topology.road_width_m is not None else None,
        "left_raw_m": _finite(w[1] - w[0]) if len(w) == 4 else None,
        "right_raw_m": _finite(w[3] - w[2]) if len(w) == 4 else None,
        "left_avg_m": _finite(position.left_lane_width), "right_avg_m": _finite(position.right_lane_width),
        "width_min_m": position.min_width, "left_width_pass": position.left_lane_exists, "right_width_pass": position.right_lane_exists,
        "left": _side_json(topology.left), "right": _side_json(topology.right),
      },
      "baseline": _numbering(baseline), "candidate": _numbering(self.fusion.lanes), "fusion_reason": reason,
      "atc": atc, "overtake": overtake, "fresh": input_valid,
    }

  def _overtake(self, car, model, state, direction, fresh, schedule, bus_operation) -> dict:
    ovt = self.overtake
    mode = overtake_mode(self.settings.get("AutoOvertake", b"0"))
    configured = mode > 0
    master = self.settings.get("AutoTurnControlEnabled") == b"1"
    need_torque = int(self.settings.get("LaneChangeNeedTorque", b"0"))
    lateral = fresh["carControl"] and self.latest["carControl"].carControl.latActive
    radar = self.latest["radarState"].radarState if fresh["radarState"] else None
    guidance = self.latest["carrotMan"].carrotMan if fresh["carrotMan"] else None
    errors = getattr(radar, "radarErrors", None)
    radar_valid = radar is not None and not any(getattr(errors, name, False) for name in
                                               ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary"))
    enabled = configured and master and all(fresh.values())
    link = car.navLinkClass == 1 and car.navDataValid
    cruise = ovt._v_cruise_kph(car)
    radar_lead = radar.leadOne if radar is not None else None
    left = [[_finite(x.dRel), _finite(x.vLead * 3.6)] for x in radar.leadsLeft if x.status] if radar is not None else []
    driver_lever = car.blinkerLever != 0
    result = {
      "configured": configured, "mode": mode, "master": master, "runtime_inputs_valid": enabled and radar_valid and car.canValid,
      "highway": link, "lateral": lateral, "published_state": model.meta.autoOvertakeState,
      "v_ego_kph": _finite(car.vEgo * 3.6), "cruise_kph": _finite(cruise),
      "lead_dist_m": _finite(radar_lead.dRel) if radar_lead is not None and radar_lead.status else None,
      "lead_kph": _finite(radar_lead.vLead * 3.6) if radar_lead is not None and radar_lead.status else None,
      "lead_radar": bool(radar_lead is not None and radar_lead.status and radar_lead.radar),
      "left_leads": left, "left_bsd": car.leftBlindspot, "right_bsd": car.rightBlindspot,
      "bsd_inputs": [side_bsd_data_valid(car, "left"), side_bsd_data_valid(car, "right")],
      "route_guard": ovt._route_blocks(guidance) if guidance is not None else None,
      "decel_guard": ovt._decel_control_active(guidance, cruise) if guidance is not None else None,
    }
    ovt.update(carstate=car, modeldata=model, radarState=radar, carrotMan=guidance, lateral_active=lateral,
               enabled=enabled, need_torque=need_torque, lane_change_delay=0.0, driver_lever=driver_lever,
               fsm_state=state, fsm_direction=direction, bus_operation=bus_operation, apply_schedule=schedule,
               mode=mode)
    if enabled and link and need_torque >= 0 and car.canValid and radar_valid:
      result["baseline_start"] = self._trigger_summary(ovt, car, radar, guidance, lateral, driver_lever, state)
      shadow = copy(ovt)
      shadow.lanes = self.fusion.lanes
      result["candidate_start"] = self._trigger_summary(shadow, car, radar, guidance, lateral, driver_lever, state)
    result.update({"fsm": ovt.state.name, "reason": ovt.reason, "event": ovt.log_event, "trigger_s": _finite(ovt.trigger_timer),
                   "side_clear_s": _finite(ovt.clear_timer), "return_session": ovt.session.summary if ovt.session is not None else None,
                   "passed": ovt.passed, "right_rear_radar_valid": car.rightRearRadarValid})
    if enabled and link and radar_valid and car.canValid and need_torque >= 0:
      # Check the original target space even when the shadow number says lane 2.
      result["left_space_check"] = ovt._side_safe(car, radar, BLINKER_LEFT)
      result["right_space_check"] = ovt._side_safe(car, radar, BLINKER_RIGHT)
    return result

  @staticmethod
  def _trigger_summary(ovt: AutoOvertake, car, radar, guidance, lateral, driver_lever, state):
    eligible, reason = ovt._trigger(car, radar, guidance, state)
    return (eligible, reason) if lateral and not driver_lever else (False, "driver or lateral off")


def _read(stream):
  with zstandard.ZstdDecompressor().stream_reader(stream) as decoded:
    return sorted(log.Event.read_multiple_bytes(decoded.read()), key=lambda event: event.logMonoTime)


def _segment(name: str) -> str:
  return Path(name).parent.name.rsplit("--", 1)[-1]


def _rows(paths: list[Path]):
  for path in paths:
    if path.suffix == ".zip":
      with ZipFile(path) as archive:
        names = [name for name in archive.namelist() if Path(name).name == "rlog.zst"]
        for name in sorted(names, key=lambda name: (len(_segment(name)), _segment(name))):
          with archive.open(name) as stream:
            yield name, _read(stream)
    else:
      with path.open("rb") as stream:
        yield path.name, _read(stream)


def _emit(obj: dict) -> None:
  print(json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(",", ":")))


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("paths", type=Path, nargs="+")
  parser.add_argument("--start", type=float, default=0.0, help="first second to report in each segment")
  parser.add_argument("--end", type=float, default=math.inf, help="last second to report in each segment")
  parser.add_argument("--all-frames", action="store_true", help="report each frame for detailed offline comparisons")
  args = parser.parse_args()
  replay = LaneReplay()
  for index, (name, events) in enumerate(_rows(args.paths)):
    start_ns, last_sec = None, -math.inf
    counts: Counter[tuple] = Counter()
    for event in events:
      row = replay.update(event)
      if row is None:
        continue
      if start_ns is None:
        start_ns = event.logMonoTime
      sec = (event.logMonoTime - start_ns) / NS
      if not args.start <= sec <= args.end:
        continue
      if "candidate" in row:
        key = (row["atc"]["type"], row["baseline"]["physical"], row["candidate"]["physical"],
               row["candidate"]["confidence"], row["fusion_reason"], row["overtake"]["published_state"])
        counts[key] += 1
      if args.all_frames or sec - last_sec >= REPORT_PERIOD_S:
        _emit({"segment": index, "name": _segment(name) or Path(name).name, "sec": _finite(sec), **row})
        last_sec = sec
    _emit({"segment": index, "counts": [[*key, count] for key, count in counts.most_common()]})


if __name__ == "__main__":
  main()
