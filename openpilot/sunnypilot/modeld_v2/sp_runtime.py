"""Pinned sunnypilot tinygrad runtime; activated only inside the sunnypilot model worker process.

ms-xy1.0 keeps tinygrad_repo for CD210 and the Scarab/K-model runtime for cheddar. Downloaded sunnypilot
models are plain tinygrad artifacts tied to sunnypilot's own tinygrad, so they get their own pinned copy.
"""
import hashlib
import os
from pathlib import Path
import sys
import tarfile
import tempfile

REVISION = '8ece463716190a5ccc93d6a0f3894b97f726eae2'
ARCHIVE_SHA256 = 'a559ced879daff492de8c8d1b8edb7bd29ade7af80a5c8cdfd98f7372aa80b21'
ARCHIVE = Path(__file__).resolve().parents[2] / 'selfdrive/modeld/runtimes' / f'tinygrad-{REVISION}.tar.gz'


def runtime_dir():
  from openpilot.common import big_model_catalog as catalog
  return catalog.storage() / 'sunnypilot' / '.runtime'


def ensure_runtime(directory=None):
  directory = Path(directory) if directory is not None else runtime_dir()
  target = directory / f'tinygrad-{REVISION}'
  marker = target / '.archive-sha256'
  if marker.is_file() and marker.read_text().strip() == ARCHIVE_SHA256:
    return target
  with ARCHIVE.open('rb') as stream:
    if hashlib.file_digest(stream, 'sha256').hexdigest() != ARCHIVE_SHA256:
      raise ValueError('sunnypilot tinygrad archive checksum mismatch')
  directory.mkdir(parents=True, exist_ok=True)
  with tempfile.TemporaryDirectory(prefix='.tinygrad-', dir=directory) as temporary:
    with tarfile.open(ARCHIVE) as archive:
      archive.extractall(temporary, filter='data')
    source = Path(temporary) / target.name
    (source / marker.name).write_text(ARCHIVE_SHA256)
    if target.exists():
      raise ValueError('incomplete sunnypilot tinygrad runtime; remove the runtime directory')
    os.replace(source, target)
  return target


def activate(directory=None):
  if 'tinygrad' in sys.modules:
    raise RuntimeError('sunnypilot tinygrad must be isolated from the tinygrad already loaded in this process')
  runtime = ensure_runtime(directory)
  sys.path.insert(0, str(runtime))
  return runtime
