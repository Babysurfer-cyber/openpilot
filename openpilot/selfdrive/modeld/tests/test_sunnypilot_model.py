"""SunnypilotModelState and its worker, on small sunnypilot artifacts built on CPU (ms-xy1.0).

The legacy artifacts come from openpilot/sunnypilot/modeld_v2/tests/legacy_artifact.py: every output is
host * w + image * b + c, where host is the sum of the packed host inputs and image the mean warped pixel.
That makes the expected raw outputs exact, including the recurrent inputs the proxy feeds back.
The native artifact (native_artifact.py) has the inputs and the output layout of Chronos 1.1.
"""
import glob
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log, messaging
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.selfdrive.modeld.fill_model_msg import PublishState, fill_model_msg, fill_pose_msg
from openpilot.selfdrive.modeld.modeld import get_action_from_model
from openpilot.selfdrive.modeld.sunnypilot_model import REQUIRED_OUTPUTS, ROOT, SunnypilotModelState
from openpilot.sunnypilot.modeld_v2.frame_fusion import WARP_DIR
from openpilot.sunnypilot.modeld_v2.helpers import read_parts
from openpilot.sunnypilot.modeld_v2.light_frame import get_light_warp_matrix
from openpilot.sunnypilot.models.split_model_constants import SplitModelConstants
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

CAM = (64, 32)
FRAME_BYTE = 10  # the warp adds tfm.sum() + big_tfm.sum(), 3 + 3 with identity transforms
IMAGE = FRAME_BYTE + 6
VISION_OUTPUTS = {'lane_lines': 528, 'lane_lines_prob': 8, 'road_edges': 264, 'lead': 102, 'lead_prob': 3,
                  'meta': 55, 'desire_pred': 32, 'pose': 12, 'road_transform': 12, 'wide_from_device_euler': 6,
                  'hidden_state': 512}
POLICY_OUTPUTS = {'plan': 4955, 'desire_state': 8, 'desired_curvature': 2}


def layout(sizes):
  slices, start = {}, 0
  for name, size in sizes.items():
    slices[name] = slice(start, start + size)
    start += size
  return slices


@pytest.fixture(scope='module')
def work(tmp_path_factory):
  root = tmp_path_factory.mktemp('sunnypilot')
  (root / 'models').mkdir()
  return root


@pytest.fixture(autouse=True)
def environment(work, monkeypatch):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(work / 'models'))
  monkeypatch.setenv('SP_RUNTIME_DIR', str(work / 'runtime'))
  monkeypatch.setenv('SEND_RAW_PRED', '1')


def build(work, kind, generation, is20hz):
  path = work / 'models' / f'{kind}.pkl'
  if not path.is_file():
    env = os.environ | {'CARROT_BIG_MODEL_DIR': str(work / 'models'), 'SP_RUNTIME_DIR': str(work / 'runtime'),
                        'PYTHONPATH': os.pathsep.join(filter(None, (str(ROOT), os.environ.get('PYTHONPATH'))))}
    subprocess.run([sys.executable, '-m', 'openpilot.sunnypilot.modeld_v2.tests.legacy_artifact', str(path), kind, *map(str, CAM)],
                   cwd=ROOT, env=env, check=True, timeout=600)
  with np.load(f'{path}.npz') as values:
    weights = {name: values[name] for name in values.files}
  bundle = {'ref': kind, 'name': kind, 'file': path.name, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
            'generation': generation, 'is20hz': is20hz}
  return bundle, weights


@pytest.fixture(scope='module')
def supercombo(work):
  return build(work, 'supercombo', 5, False)


@pytest.fixture(scope='module')
def split(work):
  return build(work, 'split', 12, True)


def expected(weights, host):
  count = len(weights) // 3
  return np.concatenate([np.float32(host) * weights[f'w{i}'] + np.float32(IMAGE) * weights[f'b{i}'] + weights[f'c{i}'] for i in range(count)])


def drive(model, desire_index=1):
  frame = np.full(get_nv12_info(*CAM)[3], FRAME_BYTE, np.uint8)
  bufs = {name: SimpleNamespace(data=frame) for name in model.vision_input_names}
  transforms = {name: np.eye(3, dtype=np.float32) for name in model.vision_input_names}
  desire = np.zeros(8, np.float32)
  desire[desire_index] = 1
  inputs = {'desire_pulse': desire, 'traffic_convention': np.array([1., 0.], np.float32), 'action_t': np.array([.3, .4], np.float32),
            'lateral_control_params': np.array([10., .2], np.float32), 'speed_limit': np.zeros(1, np.float32)}
  return lambda: model.run(bufs, transforms, inputs, False)


def worker_files():
  return set(glob.glob(os.path.join(tempfile.gettempdir(), 'carrot-sunnypilot-*')))


def test_supercombo_outputs_and_recurrent_inputs(work, supercombo):
  bundle, weights = supercombo
  model = SunnypilotModelState(*CAM, bundle, model_dir=work / 'models')
  try:
    assert model.model_type == 'supercombo' and model.vision_input_names == ('img', 'big_img')
    assert {'desire', 'traffic_convention', 'lateral_control_params', 'prev_desired_curv', 'prev_feat'} <= set(model.views)
    sections = layout({**POLICY_OUTPUTS, **VISION_OUTPUTS})
    step = drive(model)

    # The desire pulse is a rising edge: 1 on the first frame, 0 while held. Recurrent inputs start at zero.
    first = step()
    np.testing.assert_allclose(first['raw_pred'], expected(weights, 1 + 1 + 10.2), rtol=1e-5, atol=1e-5)
    assert set(REQUIRED_OUTPUTS) <= set(first) and 'desired_curvature' in first
    curvature = first['raw_pred'][sections['desired_curvature']][0]
    assert first['desired_curvature'][0, 0] == pytest.approx(curvature)
    hidden = first['raw_pred'][sections['hidden_state']]

    # The next frame carries the hidden state as prev_feat and the curvature as the newest prev_desired_curv.
    second = step()
    np.testing.assert_allclose(model.views['prev_desired_curv'][0, -2:, 0], [curvature, second['desired_curvature'][0, 0]], rtol=1e-6)
    np.testing.assert_allclose(second['raw_pred'], expected(weights, 1 + 10.2 + curvature + hidden.sum()), rtol=1e-4, atol=1e-4)

    # A reset clears the worker inputs and the desire edge.
    model.reset()
    np.testing.assert_allclose(step()['raw_pred'], first['raw_pred'], rtol=1e-5, atol=1e-5)
  finally:
    model.close()


def test_split_mlsim_model_steers_from_the_plan(work, split):
  bundle, weights = split
  before = worker_files()
  model = SunnypilotModelState(*CAM, bundle, model_dir=work / 'models')
  try:
    assert model.model_type == 'split' and isinstance(model.constants, SplitModelConstants)
    assert 'prev_desired_curv' not in model.views and 'prev_feat' not in model.views
    step = drive(model, desire_index=3)
    first, second = step(), step()
    np.testing.assert_allclose(first['raw_pred'], expected(weights, 1 + 1), rtol=1e-5, atol=1e-5)
    np.testing.assert_allclose(second['raw_pred'], expected(weights, 1), rtol=1e-5, atol=1e-5)
    # Generation 11+ models steer from the plan in sunnypilot, so the curvature output is not passed on.
    assert 'desired_curvature' not in first and set(REQUIRED_OUTPUTS) <= set(first)
  finally:
    model.close()
  assert model.process is None and worker_files() <= before


def test_outputs_fill_carrot_messages(work, supercombo):
  bundle, _ = supercombo
  model = SunnypilotModelState(*CAM, bundle, model_dir=work / 'models')
  try:
    outputs = drive(model)()
  finally:
    model.close()
  model_msg, pose_msg = messaging.new_message('modelV2'), messaging.new_message('cameraOdometry')
  action = log.ModelDataV2.Action(desiredCurvature=float(outputs['desired_curvature'][0, 0]), desiredAcceleration=0., shouldStop=False)
  fill_model_msg(model_msg, outputs, action, PublishState(), 1, 1, 1, 0., 0, .01, True)
  fill_pose_msg(pose_msg, outputs, 1, 0, 0, True)
  assert len(model_msg.modelV2.position.x) == 33 and len(model_msg.modelV2.laneLines) == 4
  assert len(model_msg.modelV2.meta.desireState) == 8 and len(pose_msg.cameraOdometry.trans) == 3


def test_checksum_mismatch_is_refused(work, supercombo):
  bundle, _ = supercombo
  before = worker_files()
  with pytest.raises(RuntimeError, match='worker exited'):
    SunnypilotModelState(*CAM, bundle | {'sha256': '0' * 64}, model_dir=work / 'models')
  assert worker_files() <= before


def test_camera_without_a_warp_is_refused(work, supercombo):
  bundle, _ = supercombo
  with pytest.raises(RuntimeError, match='worker exited'):
    SunnypilotModelState(CAM[0] * 2, CAM[1] * 2, bundle, model_dir=work / 'models')


def test_missing_artifact_is_refused(work, supercombo):
  bundle, _ = supercombo
  with pytest.raises(RuntimeError, match='worker exited'):
    SunnypilotModelState(*CAM, bundle | {'file': 'missing.pkl'}, model_dir=Path(work / 'models'))


@pytest.fixture(scope='module')
def native(work):
  path, warps = work / 'models/native.pkl', work / 'warps'
  warps.mkdir()
  env = os.environ | {'CARROT_BIG_MODEL_DIR': str(work / 'models'), 'SP_RUNTIME_DIR': str(work / 'runtime'),
                      'PYTHONPATH': os.pathsep.join(filter(None, (str(ROOT), os.environ.get('PYTHONPATH'))))}
  subprocess.run([sys.executable, '-m', 'openpilot.sunnypilot.modeld_v2.tests.native_artifact', str(path), str(warps), *map(str, CAM)],
                 cwd=ROOT, env=env, check=True, timeout=600)
  with np.load(f'{path}.npz') as values:
    weights = {name: values[name] for name in values.files}
  return {'ref': 'native', 'name': 'native', 'file': path.name, 'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
          'generation': 12, 'is20hz': True}, weights


def native_inputs(desire_index):
  desire = np.zeros(8, np.float32)
  desire[desire_index] = 1
  bufs = {name: SimpleNamespace(data=np.full(get_nv12_info(*CAM)[3], byte, np.uint8)) for name, byte in (('img', 10), ('big_img', 30))}
  transforms = {'img': np.eye(3, dtype=np.float32), 'big_img': 2 * np.eye(3, dtype=np.float32), 'light': 4 * np.eye(3, dtype=np.float32)}
  inputs = {'desire_pulse': desire, 'traffic_convention': np.array([1., 0.], np.float32), 'action_t': np.array([.3, .4], np.float32),
            'lateral_control_params': np.array([10., .2], np.float32)}
  return bufs, transforms, inputs, False


def test_native_model_reads_every_input_and_keeps_its_history(work, native, monkeypatch):
  monkeypatch.setenv('SP_WARP_DIR', str(work / 'warps'))
  bundle, weights = native
  before = worker_files()
  model = SunnypilotModelState(*CAM, bundle, model_dir=work / 'models')
  try:
    stride, y_height, uv_height, _ = get_nv12_info(*CAM)
    assert model.native and model.model_type == 'supercombo' and model.frame_size == stride * (y_height + uv_height)
    assert {name: view.shape for name, view in model.views.items()} == {
      'tfm': (2, 3, 3), 'light_tfm': (1, 3, 3), 'desire': (8,), 'traffic_convention': (1, 2), 'action_t': (1, 2)}

    def expected_output(host, history):  # road 10 + 3, wide 30 + 6, light 10 + 12: the pixels plus their matrix
      values = {'host': host, 'road': 13, 'wide': 36, 'light': 22, 'history': history, 'constant': 1}
      return sum(np.float32(value) * weights[name] for name, value in values.items())

    def check(output, host, history):
      np.testing.assert_allclose(output['raw_pred'], expected_output(host, history), rtol=1e-4, atol=1e-4)

    rest = 1 * 2 + .3 * 4 + .4 * 5  # traffic_convention and action_t
    first = model.run(*native_inputs(3))
    check(first, rest + .4, 0)      # the desire pulse is the rising edge only
    assert set(REQUIRED_OUTPUTS) <= set(first)
    # The model's own action output drives carrot's get_action_from_model, like Scarab's.
    np.testing.assert_allclose(first['action'][0], first['raw_pred'][2062:2064])
    check(model.run(*native_inputs(3)), rest, (rest + .4) / 4)
    check(model.run(*native_inputs(3)), rest, (2 * rest + .4) / 4)
    model.reset()
    check(model.run(*native_inputs(3)), rest + .4, 0)  # reset clears the history kept on the device
  finally:
    model.close()
  assert worker_files() <= before


def test_native_outputs_fill_carrot_messages(work, native, monkeypatch):
  monkeypatch.setenv('SP_WARP_DIR', str(work / 'warps'))
  model = SunnypilotModelState(*CAM, native[0], model_dir=work / 'models')
  try:
    outputs = model.run(*native_inputs(0))
  finally:
    model.close()
  action = get_action_from_model(outputs, log.ModelDataV2.Action(), .3, .4, 20., 0., .5)
  assert action.desiredCurvature == pytest.approx(outputs['action'][0, 0] / 20 ** 2)
  model_msg, pose_msg = messaging.new_message('modelV2'), messaging.new_message('cameraOdometry')
  fill_model_msg(model_msg, outputs, action, PublishState(), 1, 1, 1, 0., 0, .01, True)
  fill_pose_msg(pose_msg, outputs, 1, 0, 0, True)
  assert len(model_msg.modelV2.position.x) == 33 and len(model_msg.modelV2.leadsV3) == 3


def test_native_camera_without_a_warp_file_is_refused(work, native, monkeypatch):
  monkeypatch.setenv('SP_WARP_DIR', str(work / 'warps'))
  with pytest.raises(RuntimeError, match='worker exited'):
    SunnypilotModelState(CAM[0] * 2, CAM[1] * 2, native[0], model_dir=work / 'models')


# sunnypilot-lfs objects of openpilot/sunnypilot/modeld_v2/models at sunnypilot master 5e47de5
WARPS = {
  'driving_warp_1928x1208': 'a3f13ed12e087817a86afd48b2496c66c4f61a1925065b676b2945e81fabaacd',
  'driving_warp_1344x760': 'd776c72125156b5dd3eb59768409401e28c8a52a3a619cd3b9f02c10a156fda6',
  'driving_lightwarp_1928x1208': '44700f3533abb3e65232c8aca46b48384a59218545ed6bb505c5d4762204359b',
  'driving_lightwarp_1344x760': '580fadf61ded34b4b19f0ba1f5e4b61c0ea489ca34a0952ccf2878593e3f68c4',
}


@pytest.mark.parametrize('name', WARPS)
def test_comma_3x_warp_files(name):
  data = (WARP_DIR / f'{name}_tinygrad.pkl').read_bytes()
  assert data[:8] == b'SPTGPLN1' and hashlib.sha256(data).hexdigest() == WARPS[name]
  size = tuple(int(value) for value in name.rsplit('_', 1)[1].split('x'))
  stride, y_height, uv_height, _ = get_nv12_info(*size)
  parts, _ = read_parts(str(WARP_DIR / f'{name}_tinygrad.pkl'))
  frames = {spec['name']: (spec['numel'], spec['device']) for spec in parts['run'][0]['inputs'] if spec['name'] != 'M_inv'}
  assert frames == dict.fromkeys(('frame',) if 'light' in name else ('frame', 'big_frame'), (stride * (y_height + uv_height), 'QCOM'))


@pytest.mark.parametrize('camera', [('ox03c10', 1928, 1208), ('os04c10', 1344, 760)])
def test_light_view_is_centered_on_the_road(camera):
  sensor, width, height = camera
  intrinsics = DEVICE_CAMERAS[('tizi', sensor)].fcam.intrinsics
  matrix = get_light_warp_matrix(np.zeros(3, np.float32), intrinsics)
  assert matrix.dtype == np.float32
  # The vanishing point of the light view (256, 200) is the camera's principal point.
  point = matrix @ [256., 200., 1.]
  np.testing.assert_allclose(point[:2] / point[2], [width / 2, height / 2], atol=.01)
