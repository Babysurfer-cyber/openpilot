"""The committed web package must be complete and come from the committed sources: a device runs only this one."""
import hashlib
import json
import re
import shutil
import stat
import struct
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
CARROT = 'openpilot/selfdrive/carrot/'
PREBUILT = ROOT / CARROT / 'web_prebuilt/aarch64'
PACKAGE = PREBUILT / 'package'
PROGRAMS = ('carrot-web', 'carrot-collector', 'carrot-vision')
REBUILD = 'commit the sources, run openpilot/selfdrive/carrot/webapp/deploy/build-device.sh and commit web_prebuilt'
# The groups of deploy/inputs.txt that end up in the programs or pages.
SOURCES = (CARROT + 'webapp/', CARROT + 'vision/', 'openpilot/selfdrive/ui/onroad_native/',
           'openpilot/selfdrive/carrot_settings.json', 'openpilot/cereal/', 'opendbc_repo/', 'msgq_repo/')


def digest(path: Path) -> str:
  return hashlib.sha256(path.read_bytes()).hexdigest()


def group_digest(pattern: str) -> str:
  """sourceGroups() of deploy/inputs.mjs."""
  names = subprocess.check_output(['git', 'ls-files', '-z', '--', ':(glob)' + pattern], cwd=ROOT, text=True).split('\0')
  group = hashlib.sha256()
  for name in filter(None, names):
    group.update(f'{name}\0{digest(ROOT / name)}\0'.encode())
  return group.hexdigest()


@pytest.fixture(scope='module')
def manifest():
  return json.loads((PACKAGE / 'manifest.json').read_bytes())


@pytest.mark.skipif(shutil.which('git') is None or not (ROOT / '.git').exists(), reason='needs the Git checkout')
def test_the_package_was_built_from_these_sources(manifest):
  built = {pattern: value for pattern, value in manifest['source_groups_sha256'].items() if pattern.startswith(SOURCES)}
  for prefix in SOURCES:
    assert any(pattern.startswith(prefix) for pattern in built), prefix
  stale = [pattern for pattern, value in built.items() if group_digest(pattern) != value]
  # The keys of a settings backup are compiled in too.
  stale += ['params_keys.h'] * (digest(ROOT / 'openpilot/common/params_keys.h') != manifest['inputs_sha256']['params_keys.h'])
  assert not stale, REBUILD


def test_the_package_is_complete_and_names_its_build(manifest):
  files = {path.relative_to(PACKAGE).as_posix(): path for path in PACKAGE.rglob('*') if path.is_file()}
  files.pop('manifest.json')
  assert {name: digest(path) for name, path in files.items()} == manifest['files_sha256']
  assert {*PROGRAMS, 'static/index.html', 'static/intro.html'} <= files.keys()

  release = json.loads((PREBUILT / 'release.json').read_bytes())
  source = release['source']
  assert re.fullmatch(r'[0-9a-f]{40}', source)
  assert (PREBUILT / 'build-id').read_text() == source + '\n' and manifest['openpilot_commit'] == source
  assert manifest['build_id'] == manifest['server_build_id'] == source + '-aarch64-candidate'
  assert (PREBUILT / 'selector.sha256').read_text() == digest(PACKAGE / 'carrot-web') + '\n'
  assert release['manifest_sha256'] == digest(PACKAGE / 'manifest.json')


@pytest.mark.parametrize('name', PROGRAMS)
def test_the_programs_start_on_the_device(name):
  header = (PACKAGE / name).read_bytes()[:20]
  assert header[:6] == b'\x7fELF\x02\x01' and struct.unpack_from('<H', header, 18) == (183,)  # 64-bit, AArch64
  assert (PACKAGE / name).stat().st_mode & stat.S_IXUSR
