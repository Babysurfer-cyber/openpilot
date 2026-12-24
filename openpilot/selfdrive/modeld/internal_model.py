"""Prepare the selected internal model once at startup. CD210 stays available independently.

ms-xy1.0: a downloaded sunnypilot model is also selectable; launch freezes its active bundle for the boot.
"""
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import traceback

from openpilot.common import big_model_catalog as catalog
from openpilot.selfdrive.modeld import cheddar_runtime as runtime

ROOT = Path(__file__).resolve().parent


def artifact_for(key):
  return ROOT / 'models' / f'{key}_tinygrad.pkl'


def active_sunnypilot_bundle():
  """The active sunnypilot download, if its file is there; the model library makes one active once it is verified."""
  from openpilot.common.params import Params
  from openpilot.sunnypilot.models.helpers import model_root
  info = catalog.sunnypilot_info(Params().get('ModelManager_ActiveBundle'))
  return info if info is not None and (Path(model_root()) / info['file']).is_file() else None


def prepare_sunnypilot():
  # Freeze the bundle for this boot, then unpack its runtime so modeld's worker starts without that delay.
  if catalog.freeze_sunnypilot(active_sunnypilot_bundle()) is None:
    return False
  from openpilot.sunnypilot.modeld_v2 import sp_runtime
  sp_runtime.ensure_runtime()
  return True


def prepare():
  key = catalog.internal_id()
  if key == catalog.SUNNYPILOT:
    if prepare_sunnypilot():
      return
    key = catalog.internal_id()  # no usable download: this boot runs the default model
  if key not in runtime.MODELS:
    return
  artifact = artifact_for(key)
  from openpilot.selfdrive.modeld.helpers import get_tg_input_devices
  device = get_tg_input_devices('openpilot.selfdrive.modeld.modeld', False)['WARP_DEV']
  if device == 'CPU' and sys.platform != 'darwin':
    device = 'CPU:LLVM'
  identity = hashlib.sha256((device + runtime.MODELS[key][0]).encode())
  for source in (Path(__file__), Path(runtime.__file__), ROOT / 'precompiled_artifact.py',
                 ROOT.parents[1] / 'system/camerad/cameras/nv12_info.py'):
    identity.update(source.read_bytes())
  runtime.ensure_runtime(artifact.parent / '.cheddar-runtime')
  marker = artifact.with_suffix('.stamp')
  if artifact.is_file() and marker.is_file() and marker.read_text() == identity.hexdigest():
    return
  build(artifact, marker, identity.hexdigest(), device, [runtime.__file__, '--model', key], ROOT / 'models' / f'{key}.onnx')


def build(artifact, marker, identity, device, command, onnx):
  env = os.environ | {'DEV': device, 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
  if device == 'QCOM':
    env.update(IMAGE='1', FLOAT16='1', NOLOCALS='1', JIT_BATCH_SIZE='0', OPENPILOT_HACKS='1')
  with tempfile.TemporaryDirectory(dir=artifact.parent, prefix=f'.{onnx.stem}-') as directory:
    output = Path(directory) / artifact.name
    subprocess.run([sys.executable, *command, '--onnx', str(onnx), '--output', str(output), '--camera-resolutions', '1928x1208', '1344x760'],
                   env=env, check=True, timeout=600)
    output.replace(artifact)
    marker.write_text(identity)


def prepare_split_scarab():
  """ScarabDecel: Scarab in pieces for scarabd.py, built once at the first boot with the setting on."""
  from openpilot.common.params import Params
  from openpilot.selfdrive.modeld import scarab_split
  artifact = scarab_split.ARTIFACT
  marker = artifact.with_suffix('.stamp')
  if Params().get_int('ScarabDecel') <= 0:
    if marker.is_file() and marker.read_text().startswith('failed'):
      marker.unlink()  # a boot with the setting off allows another try
    return
  if catalog.internal_id() == 'scarab':
    return
  from openpilot.selfdrive.modeld.helpers import get_tg_input_devices
  device = get_tg_input_devices('openpilot.selfdrive.modeld.modeld', False)['WARP_DEV']
  if device == 'CPU' and sys.platform != 'darwin':
    device = 'CPU:LLVM'
  identity = scarab_split.identity(device)
  runtime.ensure_runtime(artifact.parent / '.cheddar-runtime')
  stamp = marker.read_text() if marker.is_file() else ''
  if stamp == f'failed {identity}' or (stamp == identity and artifact.is_file()):
    return
  artifact.unlink(missing_ok=True)  # scarabd must not load a build of other code
  try:
    build(artifact, marker, identity, device, ['-m', 'openpilot.selfdrive.modeld.scarab_split'], ROOT / 'models/scarab.onnx')
  except Exception:
    marker.write_text(f'failed {identity}')  # do not hold up every boot with it
    raise


def load_sunnypilot(width, height):
  from openpilot.selfdrive.modeld.sunnypilot_model import SunnypilotModelState
  from openpilot.sunnypilot.models.helpers import model_root
  bundle = catalog.sunnypilot_bundle() or catalog.freeze_sunnypilot(active_sunnypilot_bundle())
  if bundle is None:
    raise FileNotFoundError('no active sunnypilot model')
  return SunnypilotModelState(width, height, bundle, model_dir=model_root())


def load(width, height, default, *, enable_shadow):
  key = catalog.internal_id()
  if key == catalog.SUNNYPILOT:
    try:
      return load_sunnypilot(width, height)
    except Exception:
      traceback.print_exc()
      catalog.internal_failed()
  elif key in runtime.MODELS:
    artifact = artifact_for(key)
    try:
      from openpilot.selfdrive.modeld.cheddar_model import CheddarModelState
      return CheddarModelState(width, height, artifact, model=key)
    except Exception:
      traceback.print_exc()
      catalog.internal_failed()
      try:
        artifact.with_suffix('.stamp').unlink(missing_ok=True)
      except OSError:
        traceback.print_exc()
  return default(width, height, False, enable_shadow=enable_shadow)


if __name__ == '__main__':
  try:
    prepare()
  except Exception:
    traceback.print_exc()
    catalog.internal_failed()
  try:
    prepare_split_scarab()
  except Exception:
    traceback.print_exc()  # driving goes on without it (scarabDecel.state unavailable)
