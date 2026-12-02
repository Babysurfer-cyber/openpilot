"""Regression tests for the fresh stationary reflector guard."""

import pytest

from cereal import log
from openpilot.selfdrive.carrot.radar_motion.primary import (
  FRESH_STATIONARY_VISION_CONTINUITY_FRAMES,
  RADAR_TO_CAMERA_M,
  RadarPointSnapshot,
  VisionRadarMatcher,
  VISION_LEAD_HOLD_MAX_FRAMES,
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


@pytest.mark.parametrize("probability", (0.0, 0.20, 0.35, 0.39))
def test_first_stationary_lead_after_unacquired_model_candidate(probability):
  matcher = VisionRadarMatcher()
  moving = _point(1, 42.0, 20.0)
  placeholder = _model(probability, 42.0, 20.0)
  # A populated candidate is not an acquired lead below the acquire threshold.
  decoded = vision_lead_from_model(placeholder)
  assert decoded is not None and decoded.probability == pytest.approx(probability)
  for frame in range(10):
    matcher.match(placeholder, (moving,), PATH, time_s=frame * 0.05)
    assert matcher.vision_fallback is None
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
  for frame in range(FRESH_STATIONARY_VISION_CONTINUITY_FRAMES + 1):
    # The new stationary return closes at ego speed rather than jumping again.
    stopped = _point(2, 20.0 - frame, 0.0)
    result = matcher.match(_model(0.99, stopped.d_rel, 0.0), (moving, stopped), PATH,
                           time_s=0.5 + frame * 0.05)
    if frame < FRESH_STATIONARY_VISION_CONTINUITY_FRAMES:
      assert matcher._fresh_stationary_blocked(stopped)
      assert result is None or result.point.track_id != stopped.track_id
    else:
      assert not matcher._fresh_stationary_blocked(stopped)
      assert result is not None and result.point.track_id == stopped.track_id


@pytest.mark.parametrize("probability", (0.36, 0.39))
def test_held_low_probability_lead_preserves_jump_guard(probability):
  matcher = VisionRadarMatcher()
  moving = _point(1, 42.0, 20.0)
  for frame in range(10):
    result = matcher.match(_model(0.99, 42.0, 20.0), (moving,), PATH,
                           time_s=frame * 0.05)
    assert result is not None and result.point.track_id == moving.track_id
  stopped = _point(2, 20.0, 0.0)
  result = matcher.match(_model(probability, stopped.d_rel, 0.0), (moving, stopped), PATH,
                         time_s=0.5)
  assert matcher.vision_fallback is not None
  assert matcher.vision_fallback.probability == pytest.approx(probability)
  assert matcher._fresh_stationary_blocked(stopped)
  assert result is None or result.point.track_id != stopped.track_id
  # A high-confidence frame after the held candidate must not bypass the dwell.
  stopped = _point(2, 19.0, 0.0)
  result = matcher.match(_model(0.99, stopped.d_rel, 0.0), (moving, stopped), PATH,
                         time_s=0.55)
  assert matcher._fresh_stationary_blocked(stopped)
  assert result is None or result.point.track_id != stopped.track_id


def test_expired_low_probability_hold_does_not_delay_reacquisition():
  matcher = VisionRadarMatcher()
  moving = _point(1, 42.0, 20.0)
  for frame in range(10):
    matcher.match(_model(0.99, 42.0, 20.0), (moving,), PATH, time_s=frame * 0.05)
  for frame in range(VISION_LEAD_HOLD_MAX_FRAMES):
    matcher.match(_model(0.39, 42.0, 20.0), (moving,), PATH,
                  time_s=(10 + frame) * 0.05)
    assert matcher.vision_fallback is not None
  expiry_frame = 10 + VISION_LEAD_HOLD_MAX_FRAMES
  matcher.match(_model(0.39, 42.0, 20.0), (moving,), PATH,
                time_s=expiry_frame * 0.05)
  assert matcher.vision_fallback is None
  stopped = _point(2, 20.0, 0.0)
  result = matcher.match(_model(0.99, stopped.d_rel, 0.0), (moving, stopped), PATH,
                         time_s=(expiry_frame + 1) * 0.05)
  assert result is not None and result.point.track_id == stopped.track_id
  assert not matcher._fresh_stationary_blocked(stopped)


def test_reset_discards_previous_vision_jump_before_first_stationary_acquisition():
  matcher = VisionRadarMatcher()
  moving = _point(1, 42.0, 20.0)
  for frame in range(10):
    matcher.match(_model(0.99, 42.0, 20.0), (moving,), PATH, time_s=frame * 0.05)
  phantom = _point(2, 20.0, 0.0)
  matcher.match(_model(0.99, phantom.d_rel, 0.0), (moving, phantom), PATH, time_s=0.5)
  assert matcher._fresh_stationary_blocked(phantom)
  # The controller also resets this matcher when the model path disappears.
  matcher.reset()
  stopped = _point(3, 16.0, 0.0)
  result = matcher.match(_model(0.99, stopped.d_rel, 0.0), (moving, stopped), PATH,
                         time_s=0.55)
  assert result is not None and result.point.track_id == stopped.track_id
  assert not matcher._fresh_stationary_blocked(stopped)


def test_renumbered_braking_lead_remains_admitted_during_visual_range_jump():
  matcher = VisionRadarMatcher()
  farther_moving = _point(9, 42.0, 20.0)
  for frame in range(10):
    braking = _point(1, 30.0 - 0.8 * frame, 4.0)
    result = matcher.match(_model(0.99, braking.d_rel + 2.0, braking.v_lead),
                           (farther_moving, braking), PATH, time_s=frame * 0.05)
    assert result is not None and result.point.track_id == braking.track_id
  # Radar motion stays continuous while its ID changes and vision shifts 4 m.
  renumbered = _point(3, 22.0, 1.2)
  result = matcher.match(_model(0.99, renumbered.d_rel - 2.0, renumbered.v_lead),
                         (farther_moving, renumbered), PATH, time_s=0.5)
  assert matcher._vision_continuous_frames == 0
  assert result is not None and result.point.track_id == renumbered.track_id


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
