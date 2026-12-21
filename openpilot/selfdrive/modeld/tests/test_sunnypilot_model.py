"""SunnypilotModelState and its worker, on small legacy sunnypilot artifacts built on CPU (ms-xy1.0).

The artifacts come from openpilot/sunnypilot/modeld_v2/tests/legacy_artifact.py: every output is
host * w + image * b + c, where host is the sum of the packed host inputs and image the mean warped pixel.
That makes the expected raw outputs exact, including the recurrent inputs the proxy feeds back.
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
from openpilot.selfdrive.modeld.fill_model_msg import PublishState, fill_model_msg, fill_pose_msg
from openpilot.selfdrive.modeld.sunnypilot_model import REQUIRED_OUTPUTS, ROOT, SunnypilotModelState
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
