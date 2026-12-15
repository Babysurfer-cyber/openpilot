"""Single-file comma model (driving_supercombo.onnx, e.g. Scarab) support in modeld and manager."""
import pickle
import subprocess
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from cereal import log
from tinygrad import Tensor, dtypes
from openpilot.selfdrive.modeld import modeld
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
from openpilot.selfdrive.modeld.parse_model_outputs import Parser, sigmoid, softmax

# Scarab output layout (outputs[1, 2580])
SCARAB_SLICES = {
  'lane_lines': slice(0, 528), 'lane_lines_prob': slice(528, 536), 'road_edges': slice(536, 800),
  'meta': slice(800, 855), 'desire_pred': slice(855, 887), 'pose': slice(887, 899),
  'wide_from_device_euler': slice(899, 905), 'road_transform': slice(905, 917), 'plan': slice(917, 1907),
  'lead': slice(1907, 2051), 'lead_prob': slice(2051, 2054), 'desire_state': slice(2054, 2062),
  'action': slice(2062, 2066), 'hidden_state': slice(2066, 2578), 'pad': slice(2578, 2580),
}


def sliced(raw):
  return {k: raw[np.newaxis, v].copy() for k, v in SCARAB_SLICES.items()}


def test_supercombo_heads_are_parsed_once():
  raw = np.random.default_rng(0).standard_normal(2580).astype(np.float32)
  out = Parser().parse_supercombo_outputs(sliced(raw))

  assert out['plan'].shape == (1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH)
  assert out['lane_lines'].shape == (1, ModelConstants.NUM_LANE_LINES, ModelConstants.IDX_N, ModelConstants.LANE_LINES_WIDTH)
  assert out['road_edges'].shape == (1, ModelConstants.NUM_ROAD_EDGES, ModelConstants.IDX_N, ModelConstants.LANE_LINES_WIDTH)
  assert out['lead'].shape == (1, ModelConstants.LEAD_MHP_SELECTION, ModelConstants.LEAD_TRAJ_LEN, ModelConstants.LEAD_WIDTH)
  # a second parse would apply sigmoid/softmax twice
  np.testing.assert_allclose(out['meta'][0], sigmoid(raw[SCARAB_SLICES['meta']]), rtol=1e-5)
  np.testing.assert_allclose(out['lead_prob'][0], sigmoid(raw[SCARAB_SLICES['lead_prob']]), rtol=1e-5)
  np.testing.assert_allclose(out['lane_lines_prob'][0], sigmoid(raw[SCARAB_SLICES['lane_lines_prob']]), rtol=1e-5)
  np.testing.assert_allclose(out['desire_state'][0], softmax(raw[SCARAB_SLICES['desire_state']].copy()), rtol=1e-5)
  np.testing.assert_allclose(out['desire_pred'][0], softmax(raw[SCARAB_SLICES['desire_pred']].reshape(4, 8).copy()), rtol=1e-5)
  plan_raw = raw[SCARAB_SLICES['plan']]
  np.testing.assert_allclose(out['plan'][0].reshape(-1), plan_raw[:495], rtol=1e-6)
  lane_raw = raw[SCARAB_SLICES['lane_lines']]
  np.testing.assert_allclose(out['lane_lines'][0].reshape(-1), lane_raw[:264], rtol=1e-6)
  # action and hidden_state are left raw
  np.testing.assert_array_equal(out['action'][0], raw[SCARAB_SLICES['action']])
  np.testing.assert_array_equal(out['hidden_state'][0], raw[SCARAB_SLICES['hidden_state']])


def plan_output(v=20.0):
  plan = np.zeros((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH), dtype=np.float32)
  plan[0, :, Plan.VELOCITY][:, 0] = v
  plan[0, :, Plan.T_FROM_CURRENT_EULER][:, 2] = 0.01 * np.array(ModelConstants.T_IDXS)
  plan[0, :, Plan.ORIENTATION_RATE][:, 2] = 0.01
  return {'plan': plan}


def test_action_head_drives_curvature_and_accel():
  prev = log.ModelDataV2.Action()
  out = plan_output()
  out['action'] = np.array([[1.5, -0.8, -7.0, -7.0]], dtype=np.float32)
  a = modeld.get_action_from_model(out, prev, 0.3, 0.5, 20.0, 0.0, 0.05)
  assert a.desiredCurvature == pytest.approx(1.5 / 20.0**2)
  alpha = 1 - np.exp(-0.05 / modeld.LONG_SMOOTH_SECONDS)
  assert a.desiredAcceleration == pytest.approx(alpha * -0.8, rel=1e-5)
  # low speed: curvature from lateral accel uses a 2.5 m/s floor, like comma's modeld
  a = modeld.get_action_from_model(out, prev, 0.3, 0.5, 1.0, 0.0, 0.05)
  assert a.desiredCurvature == pytest.approx(1.5 / 2.5**2)


def test_plan_path_unchanged_without_action_head():
  prev = log.ModelDataV2.Action()
  out = plan_output()
  a = modeld.get_action_from_model(out, prev, 0.3, 0.5, 20.0, 0.0, 0.05)
  expected = modeld.get_curvature_from_plan(out['plan'][0][:, Plan.T_FROM_CURRENT_EULER][:, 2],
                                            out['plan'][0][:, Plan.ORIENTATION_RATE][:, 2],
                                            ModelConstants.T_IDXS, 20.0, 0.3)
  assert a.desiredCurvature == pytest.approx(expected)
  assert a.desiredAcceleration == pytest.approx(0.0, abs=1e-6)


def touch(d: Path, names):
  d.mkdir(parents=True, exist_ok=True)
  for n in names:
    (d / n).write_bytes(b'x')


def test_model_paths_pick_single_file_model(tmp_path, monkeypatch):
  monkeypatch.setattr(modeld, 'CUSTOM_MODEL_PATH', tmp_path)
  touch(tmp_path, modeld.SUPERCOMBO_MODEL_FILES)
  paths = modeld.get_model_paths()
  assert paths['supercombo_pkl'] == tmp_path / 'driving_supercombo_tinygrad.pkl'
  assert paths['supercombo_meta'] == tmp_path / 'driving_supercombo_metadata.pkl'
  assert paths['models_dir'] == tmp_path


def test_model_paths_ignore_incomplete_single_file_model(tmp_path, monkeypatch):
  monkeypatch.setattr(modeld, 'CUSTOM_MODEL_PATH', tmp_path)
  touch(tmp_path, ['driving_supercombo_tinygrad.pkl'])
  (tmp_path / 'driving_supercombo_metadata.pkl').write_bytes(b'')
  paths = modeld.get_model_paths()
  assert 'supercombo_pkl' not in paths
  assert paths['models_dir'] == modeld.DEFAULT_MODEL_PATH


def test_model_paths_split_model(tmp_path, monkeypatch):
  monkeypatch.setattr(modeld, 'CUSTOM_MODEL_PATH', tmp_path)
  touch(tmp_path, modeld.REQUIRED_MODEL_FILES)
  paths = modeld.get_model_paths()
  assert 'supercombo_pkl' not in paths
  assert paths['vision_pkl'] == tmp_path / 'driving_vision_tinygrad.pkl'


class FakeParams:
  def __init__(self, store):
    self.store = store

  def get(self, k):
    return self.store.get(k)

  def put(self, k, v):
    self.store[k] = v

  def remove(self, k):
    self.store.pop(k, None)


@pytest.fixture
def manager_env(tmp_path, monkeypatch):
  from openpilot.system.manager import manager
  store = {'PendingModelName': 'comma Scarab'}
  monkeypatch.setattr(manager, 'Params', lambda: FakeParams(store))
  calls = []

  def fake_run(cmd, cwd=None, env=None, capture_output=False):
    calls.append((cmd, env))
    if cmd[1].endswith('get_model_metadata.py') or cmd[1].endswith(('compile_supercombo.py', 'compile3.py')):
      stem = Path(cmd[2]).stem
      (Path(cmd[2]).parent / f'{stem}_metadata.pkl').write_bytes(b'm')
      if len(cmd) > 3 and not cmd[1].endswith('get_model_metadata.py'):
        Path(cmd[3]).write_bytes(b'p')
    return SimpleNamespace(returncode=0, stderr=b'')
  monkeypatch.setattr(subprocess, 'run', fake_run)
  op = tmp_path / 'openpilot'
  touch(op / 'selfdrive/modeld/models', ['warp_1928x1208_tinygrad.pkl'])
  return manager, tmp_path, op, store, calls


def test_manager_compiles_single_file_model(manager_env):
  manager, data, op, store, calls = manager_env
  touch(data / 'models_tmp', ['driving_supercombo.onnx'])
  touch(data / 'models', modeld.REQUIRED_MODEL_FILES)  # previous split model

  manager.compile_pending_model(str(data), str(op))

  scripts = [Path(c[0][1]).name for c in calls]
  assert scripts == ['get_model_metadata.py', 'compile_supercombo.py', 'compile_warp.py']
  compile_env = calls[1][1]
  assert compile_env['DEV'] == 'QCOM' and compile_env['FLOAT16'] == '1'
  installed = data / 'models'
  assert (installed / 'driving_supercombo_tinygrad.pkl').exists()
  assert (installed / 'warp_1928x1208_tinygrad.pkl').exists()
  assert not (installed / 'driving_vision_tinygrad.pkl').exists()
  assert not (data / 'models_tmp').exists() and not (data / 'models_backup').exists()
  assert store == {'DrivingModelName': 'comma Scarab'}


def test_manager_split_model_path_unchanged(manager_env):
  manager, data, op, store, calls = manager_env
  touch(data / 'models_tmp', ['driving_vision.onnx', 'driving_policy.onnx'])

  manager.compile_pending_model(str(data), str(op))

  scripts = [Path(c[0][1]).name for c in calls]
  assert scripts == ['get_model_metadata.py', 'compile3.py', 'get_model_metadata.py', 'compile3.py', 'compile_warp.py']
  assert store == {'DrivingModelName': 'comma Scarab'}


def test_manager_failed_compile_keeps_previous_model(manager_env, monkeypatch):
  manager, data, op, store, calls = manager_env
  touch(data / 'models_tmp', ['driving_supercombo.onnx'])
  touch(data / 'models', modeld.REQUIRED_MODEL_FILES)

  def failing_run(cmd, cwd=None, env=None, capture_output=False):
    return SimpleNamespace(returncode=1 if cmd[1].endswith('compile_supercombo.py') else 0, stderr=b'boom')
  monkeypatch.setattr(subprocess, 'run', failing_run)

  manager.compile_pending_model(str(data), str(op))

  assert (data / 'models' / 'driving_vision_tinygrad.pkl').exists()
  assert not (data / 'models_tmp').exists()
  assert 'PendingModelName' not in store


def test_supercombo_state_loads_compiled_artifact(tmp_path, monkeypatch):
  """SupercomboModelState builds host inputs and state tensors from the artifact's specs and feeds them to the jit."""
  seen = {}

  class FakeJit:
    def __call__(self, img, big_img, **kwargs):
      seen['args'] = (img, big_img, kwargs)
      return Tensor(np.arange(2580, dtype=np.float32).reshape(1, 2580))

  specs = {'img': ((30, 128, 256), 'uint8', 'CPU'), 'big_img': ((30, 128, 256), 'uint8', 'CPU'),
           'desire': ((8,), 'float32', 'NPY'), 'traffic_convention': ((1, 2), 'float32', 'NPY'),
           'action_t': ((1, 2), 'float32', 'NPY'), 'state_img_q': ((2, 5, 6, 128, 256), 'uint8', 'CPU'),
           'state_desire_q': ((132, 1, 8), 'float32', 'CPU'), 'state_feat_q': ((128, 1, 512), 'float32', 'CPU')}
  artifact = {'run': None, 'input_specs': specs, 'state_names': ['state_img_q', 'state_desire_q', 'state_feat_q'],
              'host_names': ['desire', 'traffic_convention', 'action_t']}
  (tmp_path / 'driving_supercombo_tinygrad.pkl').write_bytes(pickle.dumps(artifact))
  meta = {'output_slices': SCARAB_SLICES, 'output_shapes': {'outputs': (1, 2580)}}
  (tmp_path / 'driving_supercombo_metadata.pkl').write_bytes(pickle.dumps(meta))
  monkeypatch.setattr(modeld, 'CUSTOM_MODEL_PATH', tmp_path)

  state = modeld.load_model_state()
  assert isinstance(state, modeld.SupercomboModelState)
  assert state.desire_key == 'desire'
  assert state.states['state_img_q'].shape == (2, 5, 6, 128, 256) and state.states['state_img_q'].dtype == dtypes.uint8
  assert state.states['state_feat_q'].dtype == dtypes.float32

  state.model_run = FakeJit()
  state.update_imgs = lambda q, f, t, bq, bf, bt: (q, None, bq, None)
  state.frame_buf_params = {'img': (0, 0, 0, 16), 'big_img': (0, 0, 0, 16)}
  frame = np.zeros(16, dtype=np.uint8)
  bufs = {k: SimpleNamespace(data=frame, width=4, height=2) for k in ('img', 'big_img')}
  transforms = {k: np.eye(3, dtype=np.float32) for k in ('img', 'big_img')}
  desire = np.zeros(8, dtype=np.float32)
  desire[3] = 1
  inputs = {'desire': desire, 'traffic_convention': np.array([1., 0.]), 'action_t': np.array([0.4, 0.6], dtype=np.float32)}

  out = state.run(bufs, transforms, inputs, prepare_only=True)  # runs on dropped frames too
  assert out is not None and out['plan'].shape == (1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH)
  img, big_img, kwargs = seen['args']
  assert set(kwargs) == {'desire', 'traffic_convention', 'action_t', 'state_img_q', 'state_desire_q', 'state_feat_q'}
  np.testing.assert_array_equal(state.numpy_inputs['desire'], desire)  # rising edge
  np.testing.assert_array_equal(state.numpy_inputs['traffic_convention'], [[1., 0.]])
  np.testing.assert_allclose(state.numpy_inputs['action_t'], [[0.4, 0.6]])
  state.run(bufs, transforms, inputs, prepare_only=False)
  assert not state.numpy_inputs['desire'].any()  # held desire is not a new pulse
