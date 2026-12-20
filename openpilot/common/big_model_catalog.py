"""Internal driving model selection, frozen for the entire device boot.

ms-xy1.0 runs only the models built into the C3X: Scarab (default), K-model Nav and CD210.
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


def internal_id(*, pending=False):
  if pending:
    key = read_json(storage() / 'internal-selection.json').get('selected')
  else:
    boot = read_json(storage() / 'boot-selection.json')
    key = boot.get('internal') if boot.get('boot') == boot_id() else None
  return key if isinstance(key, str) and key in INTERNAL else INTERNAL_DEFAULT


@synchronized
def select_internal(key):
  if not isinstance(key, str) or key not in INTERNAL:
    raise ValueError('unknown internal model')
  atomic_json(storage() / 'internal-selection.json', {'selected': key})


@synchronized
def internal_failed():
  # Never retry a failed worker on every modeld restart during this boot.
  path = storage() / 'boot-selection.json'
  boot = read_json(path)
  if boot.get('boot') == boot_id() and boot.get('internal') in ('scarab', 'k-model'):
    atomic_json(path, {**boot, 'internal': 'cd210', 'internal_failed': True})


@synchronized
def freeze_boot():
  # Launch freezes the pending choice once per boot, before modeld starts.
  path = storage() / 'boot-selection.json'
  value = read_json(path)
  if value.get('boot') != boot_id() or value.get('internal') not in INTERNAL:
    value = {'boot': boot_id(), 'internal': internal_id(pending=True)}
    atomic_json(path, value)
  return value['internal']


if __name__ == '__main__':
  print(freeze_boot())
