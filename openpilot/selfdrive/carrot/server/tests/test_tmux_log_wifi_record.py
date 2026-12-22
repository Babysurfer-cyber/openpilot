"""The tmux log that Carrot Web downloads also has the Wi-Fi record."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.server.features.tools import dispatcher


@pytest.mark.parametrize('record, expected', [
  ('', 'terminal\n'),
  ('== boot ab12 ==\n+40s not connected\n', 'terminal\n\n===== Wi-Fi record =====\n== boot ab12 ==\n+40s not connected\n'),
])
def test_tmux_log_ends_with_the_wifi_record(monkeypatch, tmp_path, record, expected):
  path = tmp_path / 'media' / 'tmux.log'
  monkeypatch.setattr(dispatcher, 'TMUX_LOG_PATH', str(path))
  monkeypatch.setattr(dispatcher, 'read_wifi_record', lambda: record)
  monkeypatch.setattr(dispatcher.subprocess, 'run', lambda *args, **kwargs: SimpleNamespace(returncode=0, stdout='terminal\n', stderr=''))
  assert dispatcher.capture_tmux_log_sync() == (0, '')
  assert path.read_text(encoding='utf-8') == expected
