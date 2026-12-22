"""launch_chffrplus.sh moves a damaged netplan file aside, so that the other saved networks load again."""
import os
from pathlib import Path
import re
import subprocess

import pytest

LAUNCH = Path(__file__).parents[3] / 'launch_chffrplus.sh'
# Like netplan's: silent, and it fails when any file of the root is not complete.
GENERATE = '''#!/bin/bash
[ -z "$BROKEN" ] || exit 1
for f in "$2"/etc/netplan/*.yaml; do [ ! -e "$f" ] || [ ! -s "$f" ] || grep -q '^end$' "$f" || exit 1; done
'''


@pytest.fixture
def run(tmp_path):
  function = re.search(r'^function repair_saved_wifi \{\n.*?^\}\n', LAUNCH.read_text(encoding='utf-8'), re.M | re.S)[0]
  (tmp_path / 'bin').mkdir()
  (tmp_path / 'tmp').mkdir()
  netplan = tmp_path / 'netplan'
  netplan.mkdir()
  for name, text in (('generate', GENERATE), ('sudo', '#!/bin/bash\nexec "$@"\n'),
                     ('nmcli', f'#!/bin/bash\necho "$@" >> {tmp_path}/nmcli.log\n')):
    (tmp_path / 'bin' / name).write_text(text)
    (tmp_path / 'bin' / name).chmod(0o755)

  def repair(files, **env):
    for name, text in files.items():
      (netplan / name).write_text(text)
    result = subprocess.run(['bash', '-c', function + 'repair_saved_wifi'], text=True, capture_output=True, check=True, timeout=30, env={
      'PATH': f"{tmp_path / 'bin'}:{os.environ['PATH']}", 'TMPDIR': str(tmp_path / 'tmp'), 'NETPLAN_DIR': str(netplan),
      'NETPLAN_GENERATE': str(tmp_path / 'bin/generate')} | env)
    assert list((tmp_path / 'tmp').iterdir()) == [] and result.stderr == ''
    damaged = tmp_path / 'netplan-damaged'
    log = tmp_path / 'nmcli.log'
    return (sorted(p.name for p in netplan.iterdir()), sorted(p.name for p in damaged.iterdir()) if damaged.exists() else [],
            log.read_text() if log.exists() else '', result.stdout)
  return repair


GOOD, CUT = 'network:\nend\n', 'network:\n  wif'


def test_only_the_damaged_file_is_moved(run):
  kept, moved, nmcli, output = run({'90-NM-a.yaml': GOOD, '90-NM-b.yaml': CUT, '90-NM-c.yaml': GOOD})
  assert kept == ['90-NM-a.yaml', '90-NM-c.yaml'] and moved == ['90-NM-b.yaml']
  assert nmcli == 'connection reload\n' and '90-NM-b.yaml' in output


@pytest.mark.parametrize('files', [{}, {'90-NM-a.yaml': GOOD}, {'90-NM-a.yaml': GOOD, '90-NM-empty.yaml': ''}])
def test_good_files_are_not_touched(run, files):
  assert run(files) == (sorted(files), [], '', '')


def test_nothing_moves_when_the_tool_itself_fails_or_is_missing(run):
  files = {'90-NM-a.yaml': GOOD, '90-NM-b.yaml': CUT}
  assert run(files, BROKEN='1') == (sorted(files), [], '', '')
  assert run(files, NETPLAN_GENERATE='/missing') == (sorted(files), [], '', '')


def test_runs_at_boot_before_the_agnos_check():
  launch = LAUNCH.read_text(encoding='utf-8')
  init = launch[launch.index('function agnos_init {'):]
  assert init.index('repair_saved_wifi || true') < init.index('AGNOS_VERSION')
