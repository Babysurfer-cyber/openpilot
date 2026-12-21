
import pytest

from openpilot.selfdrive.modeld.helpers import modeld_pkl_path, select_vision_streams


@pytest.mark.parametrize(
  ("available", "use_wide_camera", "main", "use_extra"),
  [
    ({"road", "wide"}, True, "road", True),
    ({"road", "wide"}, False, "road", False),
    ({"road"}, True, "road", False),
    ({"wide"}, True, "wide", False),
    ({"wide"}, False, None, False),
    (set(), True, None, False),
  ],
)
def test_select_vision_streams(available, use_wide_camera, main, use_extra):
  assert select_vision_streams(available, "road", "wide", use_wide_camera) == (main, use_extra)


def test_internal_artifact_uses_checked_in_model_name():
  assert modeld_pkl_path(False).name == "driving_tinygrad.pkl"
  with pytest.raises(ValueError):
    modeld_pkl_path(True)
