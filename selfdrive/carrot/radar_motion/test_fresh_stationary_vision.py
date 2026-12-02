"""Regression tests for the fresh stationary reflector guard."""

from cereal import log
from openpilot.selfdrive.carrot.radar_motion.primary import (
  FRESH_STATIONARY_VISION_CONTINUITY_FRAMES,
  RADAR_TO_CAMERA_M,
  RadarPointSnapshot,
  VisionRadarMatcher,
  vision_lead_from_model,
)

PATH = [(0.0, 0.0), (100.0, 0.0)]


def _model(probability, distance, speed):
  model = log.ModelDataV2.new_message()
  lead = model.init("leadsV3", 1)[0]
  lead.prob = probability
  lead.x = [distance + RADAR_TO_CAMERA_M]
  lead.y = [0.0]
  lead.v = [speed]
  lead.a = [0.0]
  lead.xStd = [1.0]
  lead.yStd = [0.5]
  lead.vStd = [1.0]
  return model


def _point(track_id, distance, speed):
  return RadarPointSnapshot(
    track_id=track_id, source="frontRadar", d_rel=distance, y_rel=0.0,
    v_rel=speed - 20.0, a_rel=0.0, yv_rel=0.0, v_lead=speed,
    a_lead=0.0, j_lead=0.0, measured=True, radar_track_state=2,
  )


def test_first_stationary_lead_after_zero_probability_model():
  matcher = VisionRadarMatcher()
  moving = _point(1, 42.0, 20.0)
  placeholder = _model(0.0, 42.0, 20.0)
  # Real model messages may carry a full candidate with zero probability.
  decoded = vision_lead_from_model(placeholder)
  assert decoded is not None and decoded.probability == 0.0
  for frame in range(10):
    matcher.match(placeholder, (moving,), PATH, time_s=frame * 0.05)
  stopped = _point(2, 20.0, 0.0)
  result = matcher.match(_model(0.99, 20.0, 0.0), (moving, stopped), PATH, time_s=0.5)
  assert result is not None
  assert result.point.track_id == stopped.track_id
  assert result.point.d_rel == 20.0
  assert matcher._vision_continuous_frames == FRESH_STATIONARY_VISION_CONTINUITY_FRAMES
  assert not matcher._fresh_stationary_blocked(stopped)


def test_real_vision_jump_still_enables_stationary_reflector_guard():
  matcher = VisionRadarMatcher()
  moving = _point(1, 42.0, 20.0)
  for frame in range(10):
    matcher.match(_model(0.99, 42.0, 20.0), (moving,), PATH, time_s=frame * 0.05)
  stopped = _point(2, 20.0, 0.0)
  matcher.match(_model(0.99, 20.0, 0.0), (moving, stopped), PATH, time_s=0.5)
  assert matcher._vision_continuous_frames == 0
  assert matcher._fresh_stationary_blocked(stopped)


def test_zero_probability_clears_preceding_vision_history():
  matcher = VisionRadarMatcher()
  moving = _point(1, 42.0, 20.0)
  for frame in range(10):
    matcher.match(_model(0.99, 42.0, 20.0), (moving,), PATH, time_s=frame * 0.05)
  matcher.match(_model(0.0, 42.0, 20.0), (moving,), PATH, time_s=0.5)
  assert matcher._vision_previous is None
  stopped = _point(2, 20.0, 0.0)
  result = matcher.match(_model(0.99, 20.0, 0.0), (moving, stopped), PATH, time_s=0.55)
  assert result is not None and result.point.track_id == stopped.track_id
  assert not matcher._fresh_stationary_blocked(stopped)
