"""Shadow-only low-speed nose-in detector (radar_motion/nose_in.py) and its DPathRadarD hook."""

from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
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
  lane_line_offsets,
  lead_positions,
  merge_cutin_risk,
  merge_lead_two,
  points_from_live_tracks,
)
from openpilot.selfdrive.carrot.radar_motion.primary import VisionLead
from openpilot.selfdrive.controls.lib.cutin_predecel import NOSE_IN_SCORE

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


# Apply mode

def held_detector(**scene_kwargs):
  detector = LowSpeedNoseInDetector(apply=True)
  starts = []
  t = None
  for t, kwargs in nose_scene(**scene_kwargs):
    detector.update(t, **kwargs)
    starts += [c for c in detector.hold_changes if c.kind == "start"]
  return detector, starts, t


def step(detector, t, *, v_ego=5 * KPH, front=None, track_id=39, corner=True, lead_d=8.0, sensor_v=None):
  """One more frame: front=(d, y) of the nose, or None for no front return."""
  points = []
  v_rel = (1.0 if sensor_v is None else sensor_v) - v_ego
  if front is not None:
    points.append(NoseInPoint(FRONT, track_id, front[0], front[1], v_rel))
    if corner:
      points.append(NoseInPoint(CORNER, 5924, front[0] - 2.0, 2.4 if front[1] > 0 else -2.4, v_rel))
  detector.update(t, v_ego, 0.0, tuple(points), lead_d)
  return detector.hold_changes


def test_apply_holds_an_inward_nose_as_a_physical_lead():
  detector, starts, _ = held_detector()
  assert [c.track_id for c in starts] == [39]
  lead = detector.lead
  assert lead is not None
  assert lead["status"] and lead["radar"] and lead["radarSource"] == "frontRadar" and lead["radarTrackId"] == 39
  assert lead["dRel"] == pytest.approx(4.5) and lead["yRel"] == pytest.approx(1.2)
  assert lead["vLead"] == pytest.approx(1.0) and lead["vLeadK"] == lead["vLead"]
  assert lead["aLeadK"] == 0.0 and lead["aLeadTau"] == N.NOSE_LEAD_A_LEAD_TAU_S
  assert starts[0].log_fields()["kind"] == "start"


def test_shadow_never_holds():
  detector = LowSpeedNoseInDetector()
  for t, kwargs in nose_scene():
    assert detector.update(t, **kwargs) is not None
    assert detector.lead is None and detector.hold_changes == []


def test_apply_needs_inward_motion():
  # Born at 1.4 m and staying there: logged, but not applied.
  detector, starts, _ = held_detector(y_start=1.4, y_end=1.4)
  assert starts == [] and detector.lead is None
  assert len(run(nose_scene(y_start=1.4, y_end=1.4))) == 1


def test_apply_starts_only_at_or_below_20_kph():
  detector, starts, _ = held_detector(v_ego=25 * KPH, nose_speed=25 * KPH + 0.6)
  assert starts == [] and detector.lead is None


def test_hold_lasts_to_30_kph_then_ends():
  detector, _, t = held_detector()
  t += DT
  assert step(detector, t, v_ego=25 * KPH, front=(4.5, 1.2), sensor_v=25 * KPH) == []
  assert detector.lead is not None
  t += DT
  changes = step(detector, t, v_ego=31 * KPH, front=(4.5, 1.2), sensor_v=31 * KPH)
  assert [(c.kind, c.reason) for c in changes] == [("end", "ego speed")]
  assert detector.lead is None


@pytest.mark.parametrize("front, reason", (((4.5, 1.85), "left the lane"), ((10.5, 1.2), "moved ahead"), ((0.4, 1.2), "alongside")))
def test_hold_release(front, reason):
  detector, _, t = held_detector()
  changes = step(detector, t + DT, front=front)
  assert [(c.kind, c.reason) for c in changes] == [("end", reason)]
  assert changes[0].held_s > 0.0 and detector.lead is None


def test_hold_keeps_a_stopped_nose_while_we_are_stopped():
  detector, _, t = held_detector(v_ego=0.0, stop_after_s=1.0)
  for _ in range(400):  # 20 s stopped side by side
    t += DT
    assert step(detector, t, v_ego=0.0, front=(4.5, 1.2), sensor_v=0.0) == []
  assert detector.lead is not None and detector.lead["vLead"] == 0.0


def test_hold_survives_a_short_dropout_and_follows_a_reborn_track():
  detector, _, t = held_detector()
  for _ in range(4):  # 0.2 s without a front return: the last lead stays
    t += DT
    assert step(detector, t, front=None) == []
    assert detector.lead is not None and detector.lead["radarTrackId"] == 39
  t += DT
  assert step(detector, t, front=(4.6, 1.3), track_id=77) == []
  assert detector.lead["radarTrackId"] == 77
  changes = []
  for _ in range(7):  # 0.35 s lost
    t += DT
    changes += step(detector, t, front=None)
  assert [(c.kind, c.reason) for c in changes] == [("end", "track lost")]


@pytest.mark.parametrize("front, sensor_v", (((4.5, -1.2), 1.0), ((4.5, 1.2), 4.0), ((6.5, 1.2), 1.0)))
def test_handover_needs_the_same_side_speed_and_place(front, sensor_v):
  detector, _, t = held_detector()
  changes = []
  for _ in range(8):
    t += DT
    changes += step(detector, t, front=front, track_id=77, corner=False, sensor_v=sensor_v)
  assert [(c.kind, c.reason) for c in changes] == [("end", "track lost")]


def test_a_closer_nose_takes_over():
  detector, _, t = held_detector(d_start=7.0, lead_d=None)
  assert detector.lead["dRel"] == pytest.approx(6.5)
  changes = []
  for t2, kwargs in nose_scene(d_start=5.0, track_id=58, y_start=-1.9, y_end=-1.2, corner_y=-2.4):
    held = NoseInPoint(FRONT, 39, 6.5, 1.2, 1.0 - 5 * KPH)
    kwargs["points"] = kwargs["points"] + (held,)
    detector.update(t + DT + t2 - 100.0, **kwargs)
    changes += detector.hold_changes
  assert [(c.kind, c.reason, c.track_id) for c in changes] == [("end", "closer nose", 39), ("start", "nose in", 58)]
  assert detector.lead["radarTrackId"] == 58


def test_reset_and_frame_gaps_end_the_hold():
  detector, _, t = held_detector()
  ended = detector.reset()
  assert ended is not None and (ended.kind, ended.reason) == ("end", "reset") and detector.lead is None
  detector, _, t = held_detector()
  changes = step(detector, t + 0.5, front=(4.5, 1.2))
  assert [(c.kind, c.reason) for c in changes] == [("end", "reset")]


NOSE = {"status": True, "dRel": 4.0, "yRel": 1.2}


@pytest.mark.parametrize("lead_one, lead_two, expected", (
  (None, None, "nose"),
  ({"status": True, "dRel": 9.0, "yRel": 0.0}, None, "nose"),
  ({"status": True, "dRel": 4.5, "yRel": 0.4}, None, "two"),  # the nose is leadOne already
  (None, {"status": True, "dRel": 3.0, "yRel": -1.0}, "two"),  # a closer leadTwo stays
  (None, {"status": True, "dRel": 6.0, "yRel": -1.0}, "nose"),
  (None, {"status": False, "dRel": 3.0, "yRel": 0.0}, "nose"),
))
def test_merge_lead_two(lead_one, lead_two, expected):
  result = merge_lead_two(dict(NOSE), lead_one, lead_two)
  assert result == (NOSE if expected == "nose" else lead_two)
  assert merge_lead_two(None, lead_one, lead_two) is lead_two


# Preview (setting 3): a car beside us that moves in steadily, before its nose is in our lane.

PREVIEW_V = 15 * KPH


def beside_scene(*, rate=0.4, y_start=2.3, side=1.0, stop_at=None, back_at=None, duration_s=3.0, d=3.5,
                 v_ego=PREVIEW_V, v_rel=-0.4, lead_d=10.0, steering=0.0, track_id=50, body=False, noise=0.0):
  """A front track beside us that comes in at a steady rate, and may stop (or go back out) at a lateral position."""
  y, back = y_start, False
  for k in range(int(round(duration_s / DT)) + 1):
    points = [NoseInPoint(FRONT, track_id, d, side * (y + noise * (-1) ** k), v_rel)]
    if body:
      points.append(NoseInPoint(CORNER, 5924, d - 2.0, side * 2.6, v_rel))
    yield 100.0 + k * DT, {"v_ego": v_ego, "steering_deg": steering, "points": tuple(points), "lead_one_d": lead_d}
    back = back or (back_at is not None and y <= back_at)
    if back:
      y += rate * DT
    elif stop_at is None or y > stop_at:
      y -= rate * DT


def watch(scene, detector=None, **update_kwargs):
  """The changes of the preview with the time since the start, and the lateral position it started at."""
  detector = detector or LowSpeedNoseInDetector(preview=True)
  changes = []
  for t, kwargs in scene:
    detector.update(t, **{**kwargs, **update_kwargs})
    changes += [(round(t - 100.0, 2), c) for c in detector.hold_changes]
    assert detector.preview_lead is None or detector.lead is None
  return detector, changes


def test_preview_sees_a_car_about_a_second_before_it_crosses_our_line():
  detector, changes = watch(beside_scene())
  t, start = changes[0]
  assert (start.kind, start.track_id, start.reason) == ("preview_start", 50, "coming in")
  crossing = (2.3 - N.LINE_DEFAULT_OFFSET_M) / 0.4
  assert crossing - N.PREVIEW_HORIZON_S <= t <= crossing
  assert abs(start.y_rel) > N.LINE_DEFAULT_OFFSET_M
  assert LowSpeedNoseInDetector(preview=True).apply  # step 3 contains step 2


def test_preview_lead_describes_the_car_and_is_no_lead():
  scene = list(beside_scene(duration_s=1.3))
  detector, changes = watch(scene)
  assert [c.kind for _, c in changes] == ["preview_start"] and detector.lead is None
  lead = detector.preview_lead
  assert lead["score"] == NOSE_IN_SCORE and lead["status"] and lead["radar"] and lead["radarTrackId"] == 50
  assert (lead["dRel"], lead["vRel"]) == (3.5, -0.4) and lead["vLead"] == pytest.approx(PREVIEW_V - 0.4)
  # The log and the closest approach stay as in the other steps.
  assert run(scene) == run(scene, LowSpeedNoseInDetector(preview=True)) == []


def test_preview_hands_over_to_the_apply_rule():
  scene = list(beside_scene(body=True))
  detector, changes = watch(scene)
  kinds = [(c.kind, c.reason) for _, c in changes]
  assert kinds == [("preview_start", "coming in"), ("start", "nose in"), ("preview_end", "nose in")]
  assert changes[1][0] == changes[2][0] and detector.preview_lead is None and detector.lead is not None
  # Step 2 holds the same car from the same moment.
  _, apply_changes = watch(scene, LowSpeedNoseInDetector(apply=True))
  assert [(t, c.kind) for t, c in apply_changes] == [(changes[1][0], "start")]
  assert changes[1][0] - changes[0][0] > 0.5


@pytest.mark.parametrize("scene", (
  {"rate": 0.1},                          # hardly moves in
  {"stop_at": 2.15},                      # stops well outside our line
  {"y_start": 3.4, "duration_s": 1.5},    # still far beside us
  {"noise": 0.25},                        # jumps about: no steady motion
  {"y_start": 0.9, "rate": 0.3},          # already in the middle of our lane: crossing, not coming in
  {"v_ego": 25 * KPH},
  {"steering": 45.0},
  {"lead_d": 4.5},                        # the lead itself, or right behind it
  {"d": 8.5},
  {"v_ego": 3.0, "v_rel": -2.8, "d": 7.9},  # hardly moves along the road
  {"v_rel": -2.5},                        # we are past it soon
))
def test_preview_leaves_out(scene):
  assert watch(beside_scene(**scene))[1] == []


def test_preview_leaves_out_our_own_lane_change_and_known_leads():
  assert watch(beside_scene(side=1.0), blinkers=(True, False))[1] == []
  assert watch(beside_scene(side=-1.0), blinkers=(False, True))[1] == []
  assert watch(beside_scene(side=-1.0), blinkers=(True, False))[1] != []
  assert watch(beside_scene(), recognised_positions=((3.0, 1.6),))[1] == []


def test_preview_uses_our_lane_line_on_that_side():
  narrow = 1.4
  usual = watch(beside_scene())[1][0][0]
  assert watch(beside_scene(), lane_lines=(narrow, 1.7))[1][0][0] > usual
  assert watch(beside_scene(), lane_lines=(1.7, narrow))[1][0][0] == usual


@pytest.mark.parametrize("scene, reason", (
  ({"stop_at": 1.9}, "stopped coming in"),
  ({"back_at": 1.95, "rate": 0.5}, "moved back out"),
  ({"stop_at": 1.55, "duration_s": 6.0}, "time out"),  # over our line, but not in: no other rule takes it
))
def test_preview_ends_when_the_car_does_not_come_in(scene, reason):
  detector, changes = watch(beside_scene(**{"duration_s": 5.0, **scene}))
  assert [c.kind for _, c in changes] == ["preview_start", "preview_end"]
  assert changes[1][1].reason == reason and detector.preview_lead is None
  assert changes[1][1].held_s <= N.PREVIEW_MAX_S + DT + 1e-6


@pytest.mark.parametrize("change, reason", (
  ({"points": ()}, "track lost"),
  ({"blinkers": (True, False)}, "own blinker"),
  ({"v_ego": 31 * KPH}, "ego speed"),
  ({"points": (NoseInPoint(FRONT, 50, 0.4, 1.7, -0.4),)}, "alongside"),
))
def test_preview_ends_on(change, reason):
  detector, _ = watch(beside_scene(duration_s=1.3))
  assert detector.preview_lead is not None
  *_, (t, last) = beside_scene(duration_s=1.3)
  d_steps = (3.0, 2.0, 1.0) if reason == "alongside" else ()
  for d in d_steps:
    t += DT
    detector.update(t, **{**last, "points": (NoseInPoint(FRONT, 50, d, 1.75, -0.4),)})
  for _ in range(10):
    t += DT
    detector.update(t, **{**last, **change})
    if detector.preview_lead is None:
      break
  assert [(c.kind, c.reason) for c in detector.hold_changes] == [("preview_end", reason)]


def test_preview_follows_a_track_the_radar_creates_anew():
  detector, _ = watch(beside_scene(duration_s=1.3))
  *_, (t, last) = beside_scene(duration_s=1.3)
  y = last["points"][0].y_rel
  detector.update(t + DT, **{**last, "points": (NoseInPoint(FRONT, 77, 3.4, y - 0.05, -0.3),)})
  assert detector.preview_lead["radarTrackId"] == 77 and detector.hold_changes == []


def test_preview_sees_the_same_track_again_only_after_a_while():
  detector, changes = watch(beside_scene(stop_at=1.9))
  assert [c.kind for _, c in changes] == ["preview_start", "preview_end"]
  *_, (t, last) = beside_scene(stop_at=1.9)
  y = last["points"][0].y_rel
  for k in range(1, 20):
    detector.update(t + k * DT, **{**last, "points": (NoseInPoint(FRONT, 50, 3.5, y - 0.02 * k, -0.4),)})
    assert detector.preview_lead is None


def test_preview_reset_reports_its_end():
  detector, _ = watch(beside_scene(duration_s=1.3))
  ended = detector.reset()
  assert (ended.kind, ended.reason) == ("preview_end", "reset") and detector.preview_lead is None


def test_merge_cutin_risk_takes_the_one_we_reach_first():
  nose = {"status": True, "dRel": 3.0, "vRel": -0.5}
  assert merge_cutin_risk(None, None) is None
  assert merge_cutin_risk(nose, None) is nose
  near, far = {"status": True, "dRel": 6.0, "vRel": -3.0}, {"status": True, "dRel": 20.0, "vRel": -1.0}
  assert merge_cutin_risk(None, near) is near
  assert merge_cutin_risk(nose, near) is near and merge_cutin_risk(nose, far) is nose
  assert merge_cutin_risk(nose, {**near, "status": False}) is nose


def test_lane_line_offsets():
  def model(left, right, probabilities=(0.0, 0.9, 0.9, 0.0)):
    return NS(laneLines=[NS(y=[-5.0]), NS(y=[left]), NS(y=[right]), NS(y=[5.0])], laneLineProbs=list(probabilities))

  assert lane_line_offsets(model(-1.6, 1.8)) == (1.6, 1.8)
  assert lane_line_offsets(model(-1.6, 1.8, (0.0, 0.9, 0.3, 0.0))) == (1.6, N.LINE_DEFAULT_OFFSET_M)
  assert lane_line_offsets(model(-2.4, 2.9)) == (N.LINE_MAX_USED_OFFSET_M, N.LINE_DEFAULT_OFFSET_M)
  assert lane_line_offsets(NS()) == (N.LINE_DEFAULT_OFFSET_M,) * 2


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


def drive(radar, apply_logged=None, scene=None):
  logged, states = [], []
  radar.nose_in_log = logged.append
  radar.nose_in_apply_log = (apply_logged if apply_logged is not None else []).append
  for t, kwargs in scene or nose_scene(v_ego=5 * KPH, duration_s=2.0):
    v_ego = kwargs["v_ego"]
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


def test_apply_mode_publishes_the_held_nose_as_lead_two(monkeypatch):
  shadow, apply = make_radar(monkeypatch, 1), make_radar(monkeypatch, 2)
  assert not shadow.nose_in.apply and apply.nose_in.apply
  _, shadow_states = drive(shadow)
  applied = []
  logged, apply_states = drive(apply, applied)
  assert [fields["band"] for fields in logged] == ["fire"]
  assert [fields["kind"] for fields in applied] == ["start"]
  changed = 0
  for before, after in zip(shadow_states, apply_states, strict=True):
    with log.RadarState.from_bytes(before) as b, log.RadarState.from_bytes(after) as a:
      assert a.leadOne.to_dict() == b.leadOne.to_dict()
      if a.leadTwo.to_dict() != b.leadTwo.to_dict():
        changed += 1
        assert a.leadTwo.status and a.leadTwo.radar and a.leadTwo.radarTrackId == 39
        assert str(a.leadTwo.radarSource) == "frontRadar"
        assert a.leadTwo.dRel < b.leadOne.dRel
  assert changed > 0


def test_preview_mode_publishes_only_a_risk_before_the_nose_is_in(monkeypatch):
  apply, preview = make_radar(monkeypatch, 2), make_radar(monkeypatch, 3)
  assert not apply.nose_in.preview and preview.nose_in.preview and preview.nose_in.apply
  scene = list(beside_scene(body=True, duration_s=2.6))
  logged, applied = [], []
  _, apply_states = drive(apply, logged, scene)
  _, preview_states = drive(preview, applied, scene)
  assert [fields["kind"] for fields in logged] == ["start"]
  assert [fields["kind"] for fields in applied] == ["preview_start", "start", "preview_end"]
  eased = 0
  for before, after in zip(apply_states, preview_states, strict=True):
    with log.RadarState.from_bytes(before) as b, log.RadarState.from_bytes(after) as a:
      a, b = a.to_dict(), b.to_dict()
      risk = a.pop("leadCutInRisk")
      assert not b.pop("leadCutInRisk")["status"]
      assert a == b
      if risk["status"]:
        eased += 1
        assert risk["score"] == NOSE_IN_SCORE and risk["radarTrackId"] == 50
        assert not b["leadTwo"]["status"]
  assert eased >= 0.5 / DT


def test_apply_mode_failure_falls_back_to_the_controller_leads(monkeypatch):
  plain, broken = make_radar(monkeypatch, 0), make_radar(monkeypatch, 2)

  def boom(*args, **kwargs):
    raise RuntimeError("boom")

  monkeypatch.setattr(broken.nose_in, "update", boom)
  _, plain_states = drive(plain)
  _, broken_states = drive(broken)
  assert broken.nose_in is None
  assert broken_states == plain_states


def test_invalid_inputs_log_the_end_of_a_hold(monkeypatch):
  radar = make_radar(monkeypatch, 2)
  applied = []
  drive(radar, applied)
  assert radar.nose_in.lead is not None
  sm = FakeSm(200.0, 5 * KPH)
  sm.all_checks = lambda: False
  radar.update(sm, car.RadarData.new_message(points=[]))
  assert [(fields["kind"], fields["reason"]) for fields in applied] == [("start", "nose in"), ("end", "reset")]
  assert radar.nose_in.lead is None


def test_param_is_registered_in_shadow_by_default():
  from pathlib import Path
  import json
  repo = Path(__file__).resolve().parents[3]
  keys = (repo / "common/params_keys.h").read_text(encoding="utf-8")
  assert '{"LowSpeedNoseIn", {PERSISTENT, INT, "1"}}' in keys
  items = {item["name"]: item for item in json.loads((repo / "selfdrive/carrot_settings.json").read_text(encoding="utf-8"))["params"]}
  item = items["LowSpeedNoseIn"]
  assert item["group"] == "wip" and (item["min"], item["max"], item["default"]) == (0, 3, 1)
