import ast
from pathlib import Path

from openpilot.common.basedir import BASEDIR


def raised_events(path):
  # Every EventName the file refers to, without importing vehicle-only processes.
  tree = ast.parse((Path(BASEDIR) / path).read_text(encoding='utf8'))
  return {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id == 'EventName'}


def test_selfdrived_does_not_raise_the_cutin_sound():
  events = raised_events('openpilot/selfdrive/selfdrived/selfdrived.py')
  assert 'radarCutin' not in events
  # The stationary object warning and the other announcements stay.
  assert {'radarStationaryLead', 'audioPrompt', 'audioLaneChange'} <= events
