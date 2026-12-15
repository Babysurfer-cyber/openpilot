"""Shadow-only low-speed nose-in detector (radar_motion/nose_in.py) and its DPathRadarD hook."""

from types import SimpleNamespace as NS

import pytest

from cereal import car, log
from opendbc.car.hyundai.values import HyundaiExtFlags, HyundaiFlags
from openpilot.selfdrive.carrot.radar import radard_dpath as runtime
from openpilot.selfdrive.carrot.radar_motion import nose_in as N
from openpilot.selfdrive.carrot.radar_motion.nose_in import (
  BAND_FIRE,
  BAND_REFERENCE,
  CORNER,
  FRONT,
  LowSpeedNoseInDetector,
  NoseInPoint,
  lead_positions,
  points_from_live_tracks,
)
from openpilot.selfdrive.carrot.radar_motion.primary import VisionLead

DT = 0.05
KPH = 1 / 3.6


def nose_scene(
  *, v_ego=5 * KPH, nose_speed=1.0, stop_after_s=None, y_start=1.9, y_end=1.2, d_start=5.0,
  body=True, lead_d=8.0, steering=0.0, duration_s=2.0, track_id=39, corner_y=2.4,
):
  """A front nose track born inside |y| 2.1 m, moving in, with the body side seen by the corner radar.

  Yields (time, kwargs) for LowSpeedNoseInDetector.update. Positions are ego-relative.
  """
  frames = int(round(duration_s / DT)) + 1
  for k in range(frames):
    t = 100.0 + k * DT
    frac = k / (frames - 1)
    speed = 0.0 if stop_after_s is not None and k * DT >= stop_after_s else nose_speed
    d = d_start - frac * 0.5
    y = y_start + (y_end - y_start) * frac
    points = [NoseInPoint(FRONT, track_id, d, y, speed - v_ego)]
    if body:
      points.append(NoseInPoint(CORNER, 5924, d - 2.0, corner_y, speed - v_ego))
    yield t, dict(v_ego=v_ego, steering_deg=steering, points=tuple(points), lead_one_d=lead_d)


def run(scene, detector=None, **update_kwargs):
  detector = detector or LowSpeedNoseInDetector()
  events = []
  for t, kwargs in scene:
    kwargs.update(update_kwargs)
    events += [(t, e) for e in detector.update(t, **kwargs)]
  return events


def test_nose_born_inside_the_lane_fires_once_in_the_low_speed_band():
  events = run(nose_scene())
  assert len(events) == 1
  t, event = events[0]
  assert event.band == BAND_FIRE and event.track_id == 39
  assert event.body and not event.recognised and not event.vision
  assert event.age_s >= N.MIN_TRACK_AGE_S
  assert abs(event.y_rel) <= N.NOSE_MAX_ABS_Y_M
  assert event.inward and event.inward_m >= N.INWARD_MIN_M
  fields = event.log_fields()
  assert fields["band"] == "fire" and fields["track_id"] == 39
  assert all(not isinstance(v, float) or round(v, 2) == v for v in fields.values())


def test_a_car_that_stopped_after_creeping_still_counts():
  events = run(nose_scene(stop_after_s=0.6, duration_s=2.5))
  assert len(events) == 1
  assert events[0][1].v_object == pytest.approx(0.0)
  assert events[0][1].moving_speed >= N.MIN_MOVING_SPEED_MPS


def test_an_object_that_never_moved_is_left_out():
  assert run(nose_scene(nose_speed=0.3)) == []


def test_body_side_evidence_is_required():
  assert run(nose_scene(body=False)) == []
  # A return on the other side, or too far out, is no body side of this car.
  assert run(nose_scene(corner_y=-2.4)) == []
  assert run(nose_scene(corner_y=3.4)) == []


def test_objects_we_pass_quickly_are_left_out():
  # A walking-speed object 5 m ahead while we do 15 km/h: reached in about 1.6 s.
  assert run(nose_scene(v_ego=15 * KPH, nose_speed=1.0)) == []
  # The same car moving along at 12 km/h is reached slowly enough.
  assert len(run(nose_scene(v_ego=15 * KPH, nose_speed=12 * KPH))) == 1


def test_object_coming_towards_us_is_left_out():
  assert run(nose_scene(v_ego=0.0, nose_speed=-1.0)) == []


@pytest.mark.parametrize("v_kph, band", ((0.0, BAND_FIRE), (20.0, BAND_FIRE), (25.0, BAND_REFERENCE), (30.0, BAND_REFERENCE)))
def test_speed_bands(v_kph, band):
  events = run(nose_scene(v_ego=v_kph * KPH, nose_speed=v_kph * KPH + 0.6))
  assert [e.band for _, e in events] == [band]


def test_above_30_kph_nothing_is_reported():
  assert run(nose_scene(v_ego=31 * KPH, nose_speed=31 * KPH + 0.6)) == []


def test_large_steering_angle_is_left_out():
  assert run(nose_scene(steering=45.0)) == []
  assert len(run(nose_scene(steering=-35.0))) == 1


@pytest.mark.parametrize("y_end, fires", ((1.45, True), (1.6, False)))
def test_lateral_limit(y_end, fires):
  assert bool(run(nose_scene(y_start=1.9, y_end=y_end))) == fires


@pytest.mark.parametrize("lead_d, fires", ((None, True), (20.0, True), (6.0, False)))
def test_must_be_clearly_closer_than_lead_one(lead_d, fires):
  assert bool(run(nose_scene(lead_d=lead_d))) == fires


@pytest.mark.parametrize("d_start, fires", ((1.2, False), (8.4, True), (9.0, False)))
def test_distance_window(d_start, fires):
  # Fires on the frame the track first qualifies; d drops by 0.5 m over the scene.
  assert bool(run(nose_scene(d_start=d_start, lead_d=None, v_ego=0.0))) == fires


def test_short_track_does_not_fire_and_a_track_jump_restarts_its_history():
  assert run(nose_scene(duration_s=0.4)) == []
  detector = LowSpeedNoseInDetector()
  events = []
  for k, (t, kwargs) in enumerate(nose_scene(duration_s=1.0)):
    if k % 8 == 7:  # the same ID jumps sideways every 0.4 s: never 0.5 s continuous
      front = kwargs["points"][0]
      kwargs["points"] = (NoseInPoint(FRONT, front.track_id, front.d_rel, front.y_rel - 0.7, front.v_rel),) + kwargs["points"][1:]
    events += detector.update(t, **kwargs)
  assert events == []


def test_a_gap_in_frames_restarts_the_history():
  detector = LowSpeedNoseInDetector()
  # 0.8 s of frames would qualify (age >= 0.5 s), but a 0.5 s hole splits them into 0.40 s + 0.35 s.
  frames = list(nose_scene(duration_s=0.8))
  assert len(run(iter([(t, dict(kw)) for t, kw in frames]))) == 1
  events = []
  for k, (t, kwargs) in enumerate(frames):
    events += detector.update(t + (0.5 if k >= 9 else 0.0), **kwargs)
  assert events == []


def test_same_track_refires_only_after_ten_seconds():
  detector = LowSpeedNoseInDetector()
  first = run(nose_scene(duration_s=4.0), detector)
  assert len(first) == 1
  # Continue the same track (continuous frames) for 12 more seconds.
  t0 = first[0][0]
  events = []
  t = 104.0
  while t < 116.0:
    t += DT
    pts = (NoseInPoint(FRONT, 39, 4.5, 1.2, 1.0 - 5 * KPH), NoseInPoint(CORNER, 5924, 2.5, 2.4, 1.0 - 5 * KPH))
    events += [(t, e) for e in detector.update(t, 5 * KPH, 0.0, pts, 8.0)]
  assert len(events) == 1
  assert events[0][0] - t0 >= N.REFIRE_S


def test_repeated_frame_time_is_ignored_not_reset():
  detector = LowSpeedNoseInDetector()
  events = []
  for t, kwargs in nose_scene():
    events += detector.update(t, **kwargs)
    events += detector.update(t, **kwargs)
  assert len(events) == 1


def test_recognised_and_vision_flags_only_describe_the_event():
  scene = list(nose_scene())
  plain = run(iter(scene))
  t, event = plain[0]
  recognised = run(iter([(t2, dict(kw)) for t2, kw in scene]), recognised_positions=((event.d_rel, event.y_rel),))
  assert len(recognised) == 1 and recognised[0][1].recognised
  vision = VisionLead(0.8, event.d_rel + 0.5, event.y_rel - 0.3, 0.0, 1.0, 1.0, 1.0)
  seen = run(iter([(t2, dict(kw)) for t2, kw in scene]), vision=vision)
  assert len(seen) == 1 and seen[0][1].vision
  weak = run(iter([(t2, dict(kw)) for t2, kw in scene]), vision=VisionLead(0.3, event.d_rel, event.y_rel, 0.0, 1.0, 1.0, 1.0))
  assert len(weak) == 1 and not weak[0][1].vision


def test_non_finite_inputs_reset_without_raising():
  detector = LowSpeedNoseInDetector()
  assert detector.update(float("nan"), 1.0, 0.0, (), None) == []
  assert detector.update(1.0, float("inf"), 0.0, (), None) == []


def test_live_track_conversion_keeps_measured_front_and_corner_points_near_us():
  rr = car.RadarData.new_message(points=[
    dict(trackId=1, radarSource="frontRadar", dRel=4.0, yRel=1.2, vRel=-1.0, measured=True),
    dict(trackId=2, radarSource="corner180", dRel=2.0, yRel=2.4, vRel=-1.0, measured=True),
    dict(trackId=3, radarSource="frontRadar", dRel=4.0, yRel=1.2, vRel=-1.0, measured=False),
    dict(trackId=4, radarSource="frontRadar", dRel=20.0, yRel=0.0, vRel=-1.0, measured=True),
    dict(trackId=5, radarSource="frontRadar", dRel=4.0, yRel=3.6, vRel=-1.0, measured=True),
  ])
  points = points_from_live_tracks(rr.points)
  assert [(p.sensor, p.track_id) for p in points] == [(FRONT, 1), (CORNER, 2)]
  assert N.sensor_kind("RadarSource.corner235") == CORNER
  assert N.sensor_kind("rearRadar") is None


def test_lead_positions_skip_missing_and_inactive_leads():
  leads = (None, {"status": False, "dRel": 5.0, "yRel": 0.0}, {"status": True, "dRel": 6.0, "yRel": 0.5}, {"dRel": 3.0, "yRel": -1.0})
  assert lead_positions(leads) == ((6.0, 0.5), (3.0, -1.0))


# DPathRadarD hook

class FakeSm(dict):
  def __init__(self, time_s, v_ego, steering=0.0):
    model = NS(
      timestampEof=int(time_s * 1e9), velocity=NS(x=(v_ego,)),
      position=NS(x=(0.0, 100.0), y=(0.0, 0.0)),
      leadsV3=(NS(prob=0.9, x=(9.5,), y=(0.0,), v=(v_ego,), xStd=(2.0,), yStd=(0.6,), vStd=(1.5,)),),
    )
    pose = log.LivePose.new_message(inputsOK=True, sensorsOK=True)
    pose.angularVelocityDevice.valid = True
    super().__init__(modelV2=model, carState=car.CarState.new_message(vEgo=v_ego, steeringAngleDeg=steering), livePose=pose)
    self.logMonoTime = {name: int(time_s * 1e9) for name in ("modelV2", "carState", "liveTracks", "livePose")}

  def all_checks(self):
    return True


def car_params():
  cp = car.CarParams.new_message(brand="hyundai", flags=int(HyundaiFlags.CANFD), radarDelay=0.0)
  cp.extFlags = int(HyundaiExtFlags.CORNER_RADAR_OBJECTS_180)
  return cp


def make_radar(monkeypatch, mode):
  settings = {"EnableCornerRadar": 2, "EnableRadarTracks": 2, runtime.NOSE_IN_PARAM: mode}

  class Params:
    def get_int(self, key):
      return settings.get(key, 0)

  monkeypatch.setattr(runtime, "Params", Params)
  return runtime.DPathRadarD(car_params())


def drive(radar):
  logged, states = [], []
  radar.nose_in_log = logged.append
  v_ego = 5 * KPH
  for t, kwargs in nose_scene(v_ego=v_ego, duration_s=2.0):
    points = [dict(trackId=10, radarSource="frontRadar", dRel=8.0, yRel=0.0, vRel=0.0, vLead=v_ego, measured=True, trackState=2)]
    for p in kwargs["points"]:
      points.append(dict(trackId=p.track_id, radarSource="frontRadar" if p.sensor == FRONT else "corner180",
                         dRel=p.d_rel, yRel=p.y_rel, vRel=p.v_rel, vLead=v_ego + p.v_rel, measured=True, trackState=2))
    radar.update(FakeSm(t, v_ego), car.RadarData.new_message(points=points))
    states.append(radar.radar_state.to_bytes())
  return logged, states


def test_hook_logs_in_shadow_and_never_changes_radar_state(monkeypatch):
  off, on = make_radar(monkeypatch, 0), make_radar(monkeypatch, 1)
  assert off.nose_in is None and on.nose_in is not None
  off_logged, off_states = drive(off)
  on_logged, on_states = drive(on)
  assert off_logged == []
  assert on_states == off_states
  assert [fields["band"] for fields in on_logged] == ["fire"]
  assert on_logged[0]["track_id"] == 39


def test_hook_failure_disables_only_the_detector(monkeypatch):
  radar = make_radar(monkeypatch, 1)

  def broken(*args, **kwargs):
    raise RuntimeError("boom")

  monkeypatch.setattr(radar.nose_in, "update", broken)
  logged, states = drive(radar)
  assert radar.nose_in is None and logged == []
  assert radar.radar_state_valid
  assert len(states) > 1


def test_param_is_registered_in_shadow_by_default():
  from pathlib import Path
  import json
  repo = Path(__file__).resolve().parents[3]
  keys = (repo / "common/params_keys.h").read_text(encoding="utf-8")
  assert '{"LowSpeedNoseIn", {PERSISTENT, INT, "1"}}' in keys
  items = {item["name"]: item for item in json.loads((repo / "selfdrive/carrot_settings.json").read_text(encoding="utf-8"))["params"]}
  item = items["LowSpeedNoseIn"]
  assert item["group"] == "wip" and (item["min"], item["max"], item["default"]) == (0, 1, 1)
