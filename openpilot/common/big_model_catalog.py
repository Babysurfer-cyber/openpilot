"""Internal driving model selection, frozen for the entire device boot.

ms-xy1.0 runs the models built into the C3X: Scarab (default), K-model Nav and CD210,
or the downloaded sunnypilot model that sunnypilot/models/manager.py made active.
External eGPU/Jetson models are gone. The setting is deliberately separate from
loaded model status: saving a choice never changes a running model.
"""
from contextlib import contextmanager
from functools import wraps
import json
import threading
import os
from pathlib import Path
import tempfile

INTERNAL = {'cd210': 'CD210', 'scarab': 'Scarab', 'k-model': 'K-model Nav'}
INTERNAL_NOO = ('k-model',)   # internal models that take navigation (NOO) inputs
INTERNAL_DEFAULT = 'scarab'   # ms-xy1.0: Scarab by default; a Scarab or K-model that fails to build or load falls back to CD210
# ms-xy1.0: the active sunnypilot download (Params ModelManager_ActiveBundle), frozen with its bundle for the boot.
# A missing download falls back to the default at launch; a failed load falls back to CD210 like the others.
SUNNYPILOT = 'sunnypilot'
SUNNYPILOT_SELECTOR_VERSION = 21  # sunnypilot/models/helpers.py REQUIRED_JSON_VERSION


_LOCK = threading.RLock()


@contextmanager
def library_lock():
  with _LOCK:
    storage().mkdir(parents=True, exist_ok=True)
    with (storage() / '.library.lock').open('a') as f:
      if os.name != 'nt':
        import fcntl
        fcntl.flock(f, fcntl.LOCK_EX)
      yield


def synchronized(fn):
  @wraps(fn)
  def call(*args, **kwargs):
    with library_lock():
      return fn(*args, **kwargs)
  return call


def storage():
  override = os.getenv('CARROT_BIG_MODEL_DIR')
  return Path(override) if override else Path('/data/media/0/carrot/models') if Path('/TICI').is_file() else Path.home() / '.comma/models'


def read_json(path):
  try:
    value = json.loads(path.read_text(encoding='utf-8'))
    return value if isinstance(value, dict) else {}
  except (OSError, ValueError):
    return {}


def atomic_json(path, value):
  path.parent.mkdir(parents=True, exist_ok=True)
  fd, name = tempfile.mkstemp(prefix='.selection-', dir=path.parent)
  try:
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
      json.dump(value, f, indent=2)
      f.write('\n')
      f.flush()
      os.fsync(f.fileno())
    os.replace(name, path)
  finally:
    if os.path.exists(name):
      os.unlink(name)


def boot_id():
  try:
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()
  except OSError:
    return 'desktop'


def selectable(key):
  return isinstance(key, str) and (key in INTERNAL or key == SUNNYPILOT)


def internal_id(*, pending=False):
  if pending:
    key = read_json(storage() / 'internal-selection.json').get('selected')
  else:
    boot = read_json(storage() / 'boot-selection.json')
    key = boot.get('internal') if boot.get('boot') == boot_id() else None
  return key if selectable(key) else INTERNAL_DEFAULT


@synchronized
def select_internal(key):
  if not selectable(key):
    raise ValueError('unknown internal model')
  atomic_json(storage() / 'internal-selection.json', {'selected': key})


@synchronized
def internal_failed():
  # Never retry a failed worker on every modeld restart during this boot.
  path = storage() / 'boot-selection.json'
  boot = read_json(path)
  if boot.get('boot') == boot_id() and boot.get('internal') in ('scarab', 'k-model', SUNNYPILOT):
    atomic_json(path, {**boot, 'internal': 'cd210', 'internal_failed': True})


@synchronized
def freeze_boot():
  # Launch freezes the pending choice once per boot, before modeld starts.
  path = storage() / 'boot-selection.json'
  value = read_json(path)
  if value.get('boot') != boot_id() or not selectable(value.get('internal')):
    value = {'boot': boot_id(), 'internal': internal_id(pending=True)}
    atomic_json(path, value)
  return value['internal']


def _checked_info(info):
  if not isinstance(info, dict):
    return None
  name, sha256, generation = info.get('file'), info.get('sha256'), info.get('generation')
  if not isinstance(name, str) or not name or name != Path(name).name or name.startswith('.'):
    return None
  if not isinstance(sha256, str) or len(sha256) != 64 or any(c not in '0123456789abcdef' for c in sha256):
    return None
  if not isinstance(generation, int) or isinstance(generation, bool) or not isinstance(info.get('is20hz'), bool):
    return None
  return info


def sunnypilot_info(raw):
  """The parts of an active sunnypilot ModelBundle (Params JSON) that modeld needs, or None if it can't run here."""
  if not isinstance(raw, dict) or raw.get('minimumSelectorVersion') != SUNNYPILOT_SELECTOR_VERSION or raw.get('runner') != 'tinygrad':
    return None
  models = raw.get('models')
  artifact = models[0].get('artifact') if isinstance(models, list) and models and isinstance(models[0], dict) else None
  uri = artifact.get('downloadUri') if isinstance(artifact, dict) else None
  if not isinstance(uri, dict) or not isinstance(uri.get('sha256'), str):
    return None
  label = raw.get('displayName') or raw.get('internalName') or artifact.get('fileName')
  return _checked_info({'ref': str(raw.get('ref') or ''), 'name': str(label), 'file': artifact.get('fileName'),
                        'sha256': uri['sha256'].lower(), 'generation': raw.get('generation'), 'is20hz': raw.get('is20hz') is True})


def sunnypilot_bundle():
  """The sunnypilot bundle frozen for this boot, if this boot runs one."""
  boot = read_json(storage() / 'boot-selection.json')
  if boot.get('boot') != boot_id() or boot.get('internal') != SUNNYPILOT:
    return None
  return _checked_info(boot.get('sunnypilot'))


@synchronized
def freeze_sunnypilot(info):
  """Freeze this boot's sunnypilot bundle once; without a usable download the boot runs the default model."""
  path = storage() / 'boot-selection.json'
  boot = read_json(path)
  if boot.get('boot') != boot_id() or boot.get('internal') != SUNNYPILOT:
    return None
  if isinstance(boot.get('sunnypilot'), dict):
    return sunnypilot_bundle()
  info = _checked_info(info)
  if info is None:
    atomic_json(path, {**boot, 'internal': INTERNAL_DEFAULT, 'sunnypilot_missing': True})
    return None
  atomic_json(path, {**boot, 'sunnypilot': info})
  return info


def display_name(key):
  if key == SUNNYPILOT:
    info = sunnypilot_bundle()
    return f"sunnypilot · {info['name']}" if info else 'sunnypilot'
  return INTERNAL.get(key, INTERNAL[INTERNAL_DEFAULT])


if __name__ == '__main__':
  print(freeze_boot())
