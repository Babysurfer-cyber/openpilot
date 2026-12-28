from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.ui.onroad import model_renderer

class FakeSubMaster(dict):
  def __init__(self, **messages):
    super().__init__(messages)
    self.valid = dict.fromkeys(messages, True)


def blind_spot_messages(
  *,
  left_blindspot: bool = False,
  right_blindspot: bool = False,
  left_status: bool = False,
  right_status: bool = False,
  left_d_rel: float = 100.0,
  right_d_rel: float = 100.0,
  v_ego: float = 10.0,
  lane_change_state=None,
  lane_change_direction: str = "none",
):
  if lane_change_state is None:
    lane_change_state = model_renderer.LaneChangeState.off
  car_state = SimpleNamespace(
    leftBlindspot=left_blindspot,
    rightBlindspot=right_blindspot,
    vEgo=v_ego,
  )
  radar_state = SimpleNamespace(
    leadLeft=SimpleNamespace(status=left_status, dRel=left_d_rel),
    leadRight=SimpleNamespace(status=right_status, dRel=right_d_rel),
  )
  meta = SimpleNamespace(
    laneChangeState=lane_change_state,
    laneChangeDirection=lane_change_direction,
  )
  return car_state, radar_state, meta


@pytest.mark.parametrize(
  "messages, expected",
  [
    (blind_spot_messages(), (False, False)),
    (blind_spot_messages(left_blindspot=True), (True, False)),
    (blind_spot_messages(right_blindspot=True), (False, True)),
    (blind_spot_messages(left_blindspot=True, right_blindspot=True), (True, True)),
    # ms-xy BlindSpotDrawer: a close side radar lead during a lane change is not a wall by itself.
    (
      blind_spot_messages(
        left_status=True,
        left_d_rel=5.0,
        lane_change_state=model_renderer.LaneChangeState.preLaneChange,
        lane_change_direction="left",
      ),
      (False, False),
    ),
  ],
)
def test_blind_spot_draw_state(messages, expected):
  car_state, _radar_state, _meta = messages
  assert model_renderer.ModelRenderer._blind_spot_draw_state_carrot(car_state) == expected


def test_blind_spot_inactive_skips_barrier_update():
  renderer = object.__new__(model_renderer.ModelRenderer)
  car_state, radar_state, meta = blind_spot_messages()
  sm = FakeSubMaster(modelV2=SimpleNamespace(meta=meta), carState=car_state, radarState=radar_state)
  updates = []
  renderer._update_blind_spot_barriers_carrot = lambda *args, **kwargs: updates.append((args, kwargs))

  renderer._draw_blind_spot_carrot(sm)

  assert updates == []


def test_blind_spot_does_not_require_radar_for_confirmed_warning():
  renderer = object.__new__(model_renderer.ModelRenderer)
  renderer._carrot_lane_barrier_vertices = [np.ones((4, 2), dtype=np.float32), np.ones((4, 2), dtype=np.float32)]
  car_state, radar_state, meta = blind_spot_messages(left_blindspot=True)
  sm = FakeSubMaster(modelV2=SimpleNamespace(meta=meta), carState=car_state, radarState=radar_state)
  sm.valid["radarState"] = False
  updates = []
  renderer._update_blind_spot_barriers_carrot = lambda *args, **kwargs: updates.append((args, kwargs))
  renderer._draw_blind_spot_segments_carrot = lambda *_args: None

  renderer._draw_blind_spot_carrot(sm)

  assert len(updates) == 1
  assert updates[0][1] == {"update_left": True, "update_right": False}


@pytest.mark.parametrize("invalid", ["modelV2", "carState"])
def test_blind_spot_requires_valid_model_and_car_state(invalid):
  renderer = object.__new__(model_renderer.ModelRenderer)
  car_state, radar_state, meta = blind_spot_messages(left_blindspot=True, right_blindspot=True)
  sm = FakeSubMaster(modelV2=SimpleNamespace(meta=meta), carState=car_state, radarState=radar_state)
  sm.valid[invalid] = False
  updates = []
  renderer._update_blind_spot_barriers_carrot = lambda *args, **kwargs: updates.append((args, kwargs))

  renderer._draw_blind_spot_carrot(sm)

  assert updates == []


def test_blind_spot_updates_only_active_side():
  renderer = object.__new__(model_renderer.ModelRenderer)
  renderer._carrot_lane_barrier_vertices = [np.ones((4, 2), dtype=np.float32), np.ones((4, 2), dtype=np.float32)]
  car_state, radar_state, meta = blind_spot_messages(left_blindspot=True)
  sm = FakeSubMaster(modelV2=SimpleNamespace(meta=meta), carState=car_state, radarState=radar_state)
  updates = []
  draws = []
  renderer._update_blind_spot_barriers_carrot = lambda _, **kwargs: updates.append(kwargs)
  renderer._draw_blind_spot_segments_carrot = lambda points, color: draws.append((points, color))

  renderer._draw_blind_spot_carrot(sm)

  assert updates == [{"update_left": True, "update_right": False}]
  assert len(draws) == 1
  assert draws[0][0] is renderer._carrot_lane_barrier_vertices[0]


def test_blind_spot_wall_is_msxy_red_on_both_sides():
  renderer = object.__new__(model_renderer.ModelRenderer)
  renderer._carrot_lane_barrier_vertices = [np.zeros((4, 2), dtype=np.float32), np.ones((4, 2), dtype=np.float32)]
  car_state, radar_state, meta = blind_spot_messages(left_blindspot=True, right_blindspot=True)
  # OEM/vision split flags no longer change the colour: ms-xy draws one red wall.
  car_state.leftBlindspotOem = True
  car_state.rightBlindspotOnnx = True
  car_state.blindspotSplitSourcesValid = True
  sm = FakeSubMaster(modelV2=SimpleNamespace(meta=meta), carState=car_state, radarState=radar_state)
  draws = []
  renderer._update_blind_spot_barriers_carrot = lambda *_args, **_kwargs: None
  renderer._draw_blind_spot_segments_carrot = lambda points, color: draws.append((points, (color.r, color.g, color.b, color.a)))

  renderer._draw_blind_spot_carrot(sm)

  assert draws == [
    (renderer._carrot_lane_barrier_vertices[0], (255, 59, 59, 120)),
    (renderer._carrot_lane_barrier_vertices[1], (255, 59, 59, 120)),
  ]


class FakeParams:
  def __init__(self):
    self.values = {
      "ShowLaneInfo": 1,
      "ShowRadarInfo": 0,
      "ShowPathMode": 9,
      "ShowPathColor": 20,
      "ShowPathEnd": 1,
      "ShowPathColorCruiseOff": 19,
      "CarrotTireTrajectory": 1,
    }
    self.calls = []

  def get_int(self, key):
    self.calls.append(key)
    return int(self.values[key])


def test_carrot_params_refresh_is_throttled(monkeypatch):
  params = FakeParams()
  monkeypatch.setattr(model_renderer.ui_state, "params", params)
  renderer = object.__new__(model_renderer.ModelRenderer)
  renderer._carrot_params_next_refresh_time = 0.0

  renderer._refresh_carrot_params(0.0)
  assert len(params.calls) == len(params.values)
  assert renderer._carrot_show_path_mode_normal == 9

  params.values["ShowPathMode"] = 13
  renderer._refresh_carrot_params(0.999)
  assert len(params.calls) == len(params.values)
  assert renderer._carrot_show_path_mode_normal == 9

  renderer._refresh_carrot_params(1.0)
  assert len(params.calls) == 2 * len(params.values)
  assert renderer._carrot_show_path_mode_normal == 13


def test_carrot_params_failed_refresh_retries(monkeypatch):
  params = FakeParams()
  original_get_int = params.get_int
  failed = False

  def fail_once(key):
    nonlocal failed
    if key == "ShowPathColor" and not failed:
      failed = True
      raise OSError("temporary params read failure")
    return original_get_int(key)

  params.get_int = fail_once
  monkeypatch.setattr(model_renderer.ui_state, "params", params)
  renderer = object.__new__(model_renderer.ModelRenderer)
  renderer._carrot_params_next_refresh_time = 0.0

  with pytest.raises(OSError):
    renderer._refresh_carrot_params(0.0)
  assert renderer._carrot_params_next_refresh_time == 0.0

  renderer._refresh_carrot_params(0.1)
  assert renderer._carrot_params_next_refresh_time == pytest.approx(1.1)


def test_lane_draw_reuses_cached_raw_points():
  renderer = object.__new__(model_renderer.ModelRenderer)
  renderer._carrot_show_lane_info = 1
  renderer._lane_line_probs = np.ones(4, dtype=np.float32)
  renderer._road_edge_stds = np.zeros(2, dtype=np.float32)
  renderer._lane_lines = [
    model_renderer.ModelPoints(raw_points=np.array([[0.0, i, 0.0], [20.0, i, 0.0]], dtype=np.float32))
    for i in range(4)
  ]
  renderer._road_edges = [
    model_renderer.ModelPoints(raw_points=np.array([[0.0, i, 0.0], [20.0, i, 0.0]], dtype=np.float32))
    for i in range(2)
  ]
  renderer._get_path_length_idx = lambda *_: 1
  projected_inputs = []

  def project(line, *_args, **_kwargs):
    projected_inputs.append(line)
    return np.empty((0, 2), dtype=np.float32)

  renderer._map_line_to_polygon = project
  car_state = SimpleNamespace(leftLaneLine=1, rightLaneLine=1)

  class LaneSubMaster(FakeSubMaster):
    def __getitem__(self, key):
      if key == "modelV2":
        raise AssertionError("lane draw must reuse cached model arrays")
      return super().__getitem__(key)

  sm = LaneSubMaster(modelV2=object(), carState=car_state)
  renderer._draw_lane_lines_carrot(sm)

  expected = [
    renderer._lane_lines[0].raw_points,
    renderer._lane_lines[1].raw_points,
    renderer._lane_lines[2].raw_points,
    renderer._lane_lines[3].raw_points,
  ]
  assert len(projected_inputs) == len(expected)
  assert all(actual is cached for actual, cached in zip(projected_inputs, expected, strict=True))


def test_lane_draw_builds_cached_optional_geometry():
  renderer = object.__new__(model_renderer.ModelRenderer)
  renderer._carrot_show_lane_info = 2
  renderer._lane_line_probs = np.ones(4, dtype=np.float32)
  renderer._road_edge_stds = np.zeros(2, dtype=np.float32)
  renderer._lane_lines = [
    model_renderer.ModelPoints(raw_points=np.array([[0.0, i, 0.0], [20.0, i, 0.0]], dtype=np.float32))
    for i in range(4)
  ]
  renderer._road_edges = [
    model_renderer.ModelPoints(raw_points=np.array([[0.0, i, 0.0], [20.0, i, 0.0]], dtype=np.float32))
    for i in range(2)
  ]
  renderer._get_path_length_idx = lambda *_: 1
  projected_inputs = []

  def project(line, *_args, **_kwargs):
    projected_inputs.append(line)
    return np.empty((0, 2), dtype=np.float32)

  renderer._map_line_to_polygon = project
  car_state = SimpleNamespace(leftLaneLine=24, rightLaneLine=1)

  class LaneSubMaster(FakeSubMaster):
    def __getitem__(self, key):
      if key == "modelV2":
        raise AssertionError("lane draw must reuse cached model arrays")
      return super().__getitem__(key)

  sm = LaneSubMaster(modelV2=object(), carState=car_state)
  renderer._draw_lane_lines_carrot(sm)

  expected = [
    renderer._lane_lines[0].raw_points,
    renderer._lane_lines[1].raw_points,
    renderer._lane_lines[1].raw_points,
    renderer._lane_lines[2].raw_points,
    renderer._lane_lines[3].raw_points,
    renderer._road_edges[0].raw_points,
    renderer._road_edges[1].raw_points,
  ]
  assert len(projected_inputs) == len(expected)
  assert all(actual is cached for actual, cached in zip(projected_inputs, expected, strict=True))


def test_model_overlay_draw_order(monkeypatch):
  renderer = object.__new__(model_renderer.ModelRenderer)
  calls = []
  renderer._draw_path_carrot = lambda _: calls.append("path")
  renderer._draw_lane_lines_carrot = lambda _: calls.append("laneLines")
  renderer._desire = SimpleNamespace(draw=lambda _rect: calls.append("desire"))
  renderer._rect = object()
  renderer._draw_blind_spot_carrot = lambda _: calls.append("blindSpot")
  renderer._draw_radar_info_carrot = lambda _: calls.append("radar")
  monkeypatch.setattr(model_renderer, "draw_slow_object", lambda *_: calls.append("slowObject"))
  renderer._render_diagnostics = SimpleNamespace(start=lambda: None, finish=lambda: None,
                                                 call=lambda name, callback, *args: callback(*args), values={})

  renderer._draw_carrot_overlays(object())

  assert calls == ["path", "laneLines", "desire", "blindSpot", "radar", "slowObject"]


def test_render_stale_data_skips_overlays(monkeypatch):
  renderer = object.__new__(model_renderer.ModelRenderer)
  calls = []
  renderer._overlay_state = None
  renderer._desire = SimpleNamespace(update=lambda _sm, _now: ())
  renderer._overlay = SimpleNamespace(draw=lambda rect, callback, key, **kwargs: callback(rect))
  renderer._display_clock = SimpleNamespace(tick=lambda: None)
  renderer._draw_carrot_overlays = lambda _: calls.append("overlays")
  sm = SimpleNamespace(recv_frame={"liveCalibration": 0, "modelV2": 0})
  monkeypatch.setattr(model_renderer.ui_state, "sm", sm, raising=False)
  monkeypatch.setattr(model_renderer.ui_state, "started_frame", 1, raising=False)

  renderer._render(object())

  assert calls == []


def lead_messages(d_rel=None, **valid):
  lead = SimpleNamespace(status=d_rel is not None, dRel=d_rel or 0.0)
  sm = FakeSubMaster(modelV2=object(), carState=SimpleNamespace(leftLaneLine=10, rightLaneLine=11, vEgoCluster=10.0),
                     radarState=SimpleNamespace(leadOne=lead), selfdriveState=SimpleNamespace(enabled=True))
  sm.valid.update(valid)
  return sm


def path_renderer(length=150.0, mode=0):
  """A straight road with a model node every meter (for the 150 m path)."""
  renderer = object.__new__(model_renderer.ModelRenderer)
  x = np.linspace(0.0, length, 151, dtype=np.float32)

  def points(y):
    return model_renderer.ModelPoints(raw_points=np.stack([x, np.full_like(x, y), np.zeros_like(x)], 1))

  renderer._path = points(0.0)
  renderer._lane_lines = [points(y) for y in (-5.1, -1.7, 1.7, 5.1)]
  renderer._road_edges = [points(y) for y in (-7.0, 7.0)]
  renderer._lane_line_probs = np.ones(4, dtype=np.float32)
  renderer._road_edge_stds = np.zeros(2, dtype=np.float32)
  renderer._car_space_transform = np.eye(3, dtype=np.float32)
  renderer._clip_region = None
  renderer._carrot_show_lane_info = 2
  renderer._carrot_show_path_mode_normal = mode
  renderer._carrot_show_path_color_normal = renderer._carrot_show_path_color_cruise_off = 0
  renderer._carrot_show_path_width = 1.0
  return renderer


@pytest.mark.parametrize("length, d_rel, valid, expected", [
  (150.0, None, True, 100.0),   # no lead: the model path, 100 m at most
  (60.0, None, True, 60.0),
  (4.0, None, True, 10.0),      # standing: 10 m at least
  (150.0, 45.0, True, 45.0),    # up to the lead vehicle
  (150.0, 4.0, True, 4.0),      # also closer than the 10 m minimum
  (60.0, 80.0, True, 60.0),     # a lead past the end of the model path changes nothing
  (150.0, 130.0, True, 100.0),
  (150.0, -1.0, True, 0.0),
  (150.0, 45.0, False, 100.0),  # no usable radarState
])
def test_draw_distance_ends_at_the_lead(length, d_rel, valid, expected):
  assert path_renderer(length)._draw_distance(lead_messages(d_rel, radarState=valid)) == pytest.approx(expected)


@pytest.mark.parametrize("d_rel, expected", [(None, 100.0), (45.5, 45.5)])
def test_lane_lines_end_at_the_lead_and_road_edges_do_not(monkeypatch, d_rel, expected):
  renderer = path_renderer()
  sm = lead_messages(d_rel)
  renderer._max_distance = renderer._draw_distance(sm)
  drawn = {}

  def record_dashes(segments, *_args):
    drawn['left dashed'] = max(float(segment[:, 0].max()) for segment in segments)
    return []

  def record(line, _y_off, _z_off, max_idx, max_distance, *_args):
    y = round(float(line[0, 1]), 1)
    assert line[max_idx, 0] <= max_distance < line[max_idx + 1, 0]
    drawn[y] = max_distance
    return np.empty((0, 2), dtype=np.float32)

  monkeypatch.setattr(model_renderer, "project_lane_segments", record_dashes)
  renderer._map_line_to_polygon = record
  renderer._draw_lane_lines_carrot(sm)

  # The dashed left line may end in a gap. It never goes past the lead.
  assert expected - 10.0 < drawn.pop('left dashed') <= expected
  assert drawn == {-5.1: expected, 1.7: expected, 5.1: expected, -7.0: 100.0, 7.0: 100.0}


@pytest.mark.parametrize("mode", [0, 1, 9, 12, 13, 15])
@pytest.mark.parametrize("d_rel, expected", [(None, 98.0), (45.0, 43.0), (2.0, 0.0), (0.5, 0.0)])
def test_path_ends_two_meters_before_the_lead(monkeypatch, mode, d_rel, expected):
  renderer = path_renderer(mode=mode)
  renderer._carrot_pos_t = 0.0
  renderer._display_clock = SimpleNamespace(frames=1.0)
  lengths = []

  def project(points, *_args):
    lengths.append(float(np.max(points[:, 0])))
    return np.empty((0, 2), dtype=np.float32)

  monkeypatch.setattr(model_renderer, "project_path", project)
  sm = lead_messages(d_rel)
  renderer._max_distance = renderer._draw_distance(sm)

  for _ in range(60):  # modes 9 to 12 move their marks along the path
    # An empty path still counts as made: the lead box and its texts are drawn next.
    assert renderer._make_path_data_carrot(sm)

  assert max(lengths) == pytest.approx(expected)


def test_lead_box_is_drawn_without_a_path_left():
  renderer = path_renderer()
  renderer._refresh_carrot_params = lambda _now: None
  renderer._make_path_data_carrot = lambda _sm: True
  renderer._path.projected_points = np.empty((0, 2), dtype=np.float32)
  renderer._carrot_long_active = True
  renderer._carrot_show_path_mode, renderer._carrot_show_path_color = 0, 13  # the outlined colors as well
  renderer._carrot_show_path_end = 1
  renderer._carrot_colors = model_renderer.PATH_COLORS
  calls = []
  renderer._update_path_end_carrot = lambda _sm: calls.append("update")
  renderer._draw_path_end_overlay_carrot = lambda: calls.append("lead box")
  renderer._draw_tire_trajectory_carrot = lambda _sm: None
  renderer._draw_polygon_outline_carrot = lambda *_args: calls.append("outline")
  renderer._render_diagnostics = SimpleNamespace(call=lambda _name, callback, *args: callback(*args))
  sm = lead_messages(1.5)
  sm['longitudinalPlan'] = SimpleNamespace(accels=[0.0])

  renderer._draw_path_carrot(sm)

  assert calls == ["update", "lead box"]


@pytest.mark.parametrize("source, accel, distance, expected", [
  (2, -1.0, 62.0, 2),   # leadTwo is why the car slows down: red
  (2, -0.1, 62.0, 1),   # it only keeps the speed: plain
  (1, -1.0, 62.0, 1),   # the lead itself is the reason
  (2, -1.0, 31.0, 0),   # beside the lead: no frame
])
def test_second_lead_frame_is_red_only_while_it_slows_the_car(source, accel, distance, expected):
  renderer = path_renderer()
  renderer.__dict__.update(dict.fromkeys((
    "_carrot_path_alpha", "_carrot_path_fx", "_carrot_path_fy", "_carrot_path_fwidth", "_carrot_lead_two_xl",
    "_carrot_lead_two_xr", "_carrot_lead_two_y", "_carrot_lead_two_status"), 0.0))
  renderer._display_clock = SimpleNamespace(retention=lambda _alpha: 0.0)
  renderer._rect = model_renderer.rl.Rectangle(0, 0, 2160, 1080)
  renderer._map_to_screen = lambda x, y, z: (1080.0 + 1000.0 * y / x, 540.0 + 1000.0 * z / x)
  lead = {"status": True, "radar": True, "yRel": 0.0, "vLeadK": 10.0, "aLeadK": 0.0, "vRel": 0.0}
  sm = lead_messages(30.0, radarState=True)
  sm["modelV2"] = SimpleNamespace(leadsV3=[])
  sm["radarState"] = SimpleNamespace(leadOne=SimpleNamespace(**lead, dRel=30.0, radarTrackId=1),
                                     leadTwo=SimpleNamespace(**lead, dRel=distance, radarTrackId=2))
  sm["carState"] = SimpleNamespace(vEgo=15.0, brakeHoldActive=False, softHoldActive=0, carrotCruise=0)
  sm["carControl"] = SimpleNamespace(longActive=True)
  sm["longitudinalPlan"] = SimpleNamespace(longitudinalPlanSource=SimpleNamespace(raw=source), aTarget=accel,
                                           xState=0, trafficState=0, desiredDistance=0.0, tFollow=1.5)
  sm.alive = {"longitudinalPlan": True}
  renderer._update_path_end_carrot(sm)
  assert renderer._carrot_lead_two_status == expected


def test_paint_sets_the_draw_distance_before_drawing(monkeypatch):
  renderer = path_renderer()
  renderer._display_clock = SimpleNamespace(tick=lambda: None)
  renderer._params_frame = renderer._model_frame = 5
  drawn = []
  renderer._draw_carrot_overlays = lambda _sm: drawn.append(renderer._max_distance)
  sm = lead_messages(45.0)
  sm['selfdriveState'].experimentalMode = False
  sm['liveCalibration'] = SimpleNamespace(height=[1.22])
  sm.recv_frame = dict.fromkeys(("liveCalibration", "modelV2", "carParams"), 5)
  monkeypatch.setattr(model_renderer.ui_state, "sm", sm, raising=False)
  monkeypatch.setattr(model_renderer.ui_state, "started_frame", 1, raising=False)
  import openpilot.selfdrive.ui.stop_object as stop_object
  monkeypatch.setattr(stop_object, "draw_stop_object", lambda *_args, **_kwargs: None)

  rect = model_renderer.rl.Rectangle(0, 0, 2160, 1080)
  renderer._paint(rect)
  sm['radarState'].leadOne.status = False
  renderer._paint(rect)

  assert drawn == [45.0, 100.0]
