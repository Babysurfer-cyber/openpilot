# ms-xy1.0: carrot-wip 8ff0609d4 HUD lead lateral filter on the ms-xy SCC_CONTROL display.
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import DisplayLeadLateralFilter, _apply_scc_lead


def lead(**kwargs):
  values = dict(status=True, dRel=30.0, yRel=0.0, vRel=0.0, radar=True, radarTrackId=32)
  values.update(kwargs)
  return SimpleNamespace(**values)


def radar(lead_one=None, lead_two=None, **kwargs):
  return SimpleNamespace(leadOne=lead_one if lead_one is not None else lead(**kwargs),
                         leadTwo=lead_two if lead_two is not None else lead(status=False))


def scc_values(radar_state, model=None, hud_lateral=None):
  values = {}
  _apply_scc_lead(values, radar_state, model, hud_lateral)
  return values


@pytest.fixture(autouse=True)
def clear_ms_xy_scc_filter_state():
  for name in ("_filt_lateral", "_filt_dist"):
    if hasattr(_apply_scc_lead, name):
      delattr(_apply_scc_lead, name)
  yield
  for name in ("_filt_lateral", "_filt_dist"):
    if hasattr(_apply_scc_lead, name):
      delattr(_apply_scc_lead, name)


def test_filter_reduces_jitter_and_retains_sustained_lateral_motion():
  smooth = DisplayLeadLateralFilter()
  assert smooth.update(radar(yRel=0)) == 0
  outputs = [smooth.update(radar(yRel=0.8 if tick % 2 else -0.8)) for tick in range(200)]
  assert max(abs(value) for value in outputs) < 0.03
  outputs = [smooth.update(radar(yRel=-1)) for _ in range(40)]
  assert 0.60 < outputs[-1] < 0.65  # About 63% response after the 0.4 s time constant.
  assert all(a < b for a, b in zip(outputs, outputs[1:], strict=False))


def test_role_change_keeps_filter_but_new_target_resets_it():
  smooth = DisplayLeadLateralFilter()
  smooth.update(radar(yRel=0, dRel=20))
  # The same track moves to leadTwo without a physical range jump.
  state = radar(lead_one=lead(radarTrackId=52, dRel=40, yRel=0), lead_two=lead(yRel=-1, dRel=20))
  assert 0 < smooth.update(state) < 0.03
  state.leadTwo.radarTrackId = 60
  assert smooth.update(state) == 1
  state.leadTwo.dRel = 10
  state.leadTwo.yRel = 2
  assert smooth.update(state) == -2  # Reused ID with a discontinuous range.


@pytest.mark.parametrize("missing", [None, radar(status=False), radar(yRel=float("nan"))])
def test_missing_target_clears_display_and_reacquires_without_old_history(missing):
  smooth = DisplayLeadLateralFilter()
  smooth.update(radar(yRel=-2))
  lateral = smooth.update(missing)
  assert lateral == 0
  assert scc_values(missing, hud_lateral=lateral)["HUD_LEAD_INFO"] == 0
  assert smooth.update(radar(yRel=1)) == -1


def test_filter_state_is_per_vehicle():
  first, second = DisplayLeadLateralFilter(), DisplayLeadLateralFilter()
  first.update(radar(yRel=-2))
  assert second.update(radar(yRel=1)) == -1


def test_filter_uses_the_model_path_and_never_mutates_inputs():
  smooth = DisplayLeadLateralFilter()
  model = SimpleNamespace(position=SimpleNamespace(x=[0, 50], y=[0, 1]))
  state = radar(dRel=25, yRel=-0.5)
  assert smooth.update(state, model) == 0
  state.leadOne.yRel = -2.5
  before = vars(state.leadOne).copy()
  lateral = 0
  for _ in range(40):
    lateral = smooth.update(state, model)
  assert 1.2 < lateral < 1.3
  assert vars(state.leadOne) == before


def test_ms_xy_scc_display_uses_filtered_value_with_its_scaling_and_no_second_ema():
  state = radar(dRel=25, yRel=-2.0, vRel=1.0)
  # Filtered value from the controller: only the ms-xy 0.8 scaling is applied.
  assert scc_values(state, hud_lateral=1.5)["ACC_ObjLatPos"] == pytest.approx(1.2)
  assert scc_values(state, hud_lateral=-1.0)["ACC_ObjLatPos"] == pytest.approx(-0.8)
  assert not hasattr(_apply_scc_lead, "_filt_lateral")
  # The ms-xy distance EMA and lead info stay as they were.
  values = scc_values(state, hud_lateral=0.0)
  assert values["ACC_ObjDist"] == pytest.approx(25)
  assert values["HUD_LEAD_INFO"] == 1


def test_ms_xy_scc_display_keeps_its_ema_without_a_filtered_value():
  first = scc_values(radar(yRel=-1.0))["ACC_ObjLatPos"]
  assert first == pytest.approx(0.8)
  second = scc_values(radar(yRel=0.0))["ACC_ObjLatPos"]
  assert second == pytest.approx(0.9 * 0.8)


def test_controller_feeds_the_shared_filter_to_scc_control():
  root = Path(hyundaicanfd.__file__).parent
  controller = (root / "carcontroller.py").read_text(encoding="utf-8")
  assert "self.display_lead_lateral = hyundaicanfd.DisplayLeadLateralFilter()" in controller
  assert ('hud_lateral = self.display_lead_lateral.update(getattr(CS, "radarState", None), getattr(CS, "MD", None))'
          in controller)
  assert "self.stop_object, hud_lateral=hud_lateral," in controller
  canfd = (root / "hyundaicanfd.py").read_text(encoding="utf-8")
  assert '_apply_scc_lead(values, getattr(CS, "radarState", None), getattr(CS, "MD", None), hud_lateral)' in canfd
