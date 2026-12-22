from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.onroad.augmented_road_view import ROAD_CAM, WIDE_CAM, AugmentedRoadView


@pytest.mark.parametrize("x_state, v_ego, current, has_wide, expected", [
  (4, 5.0, ROAD_CAM, True, WIDE_CAM),    # ms-xy: preparing for a signal stop at low speed
  (4, 12.0, WIDE_CAM, True, WIDE_CAM),   # hysteresis between 10 and 15 m/s
  (4, 12.0, ROAD_CAM, True, ROAD_CAM),
  (4, 16.0, WIDE_CAM, True, ROAD_CAM),
  (1, 5.0, WIDE_CAM, True, ROAD_CAM),
  (4, 5.0, ROAD_CAM, False, ROAD_CAM),
])
def test_wide_camera_follows_the_stop_preparation_state(x_state, v_ego, current, has_wide, expected):
  view = SimpleNamespace(stream_type=current, available_streams=[ROAD_CAM, WIDE_CAM] if has_wide else [ROAD_CAM])
  view.switch_stream = lambda stream: setattr(view, "stream_type", stream)
  sm = {"longitudinalPlan": SimpleNamespace(xState=x_state), "carState": SimpleNamespace(vEgo=v_ego),
        "selfdriveState": SimpleNamespace(experimentalMode=x_state != 4)}
  AugmentedRoadView._switch_stream_if_needed(view, sm)
  assert view.stream_type == expected
