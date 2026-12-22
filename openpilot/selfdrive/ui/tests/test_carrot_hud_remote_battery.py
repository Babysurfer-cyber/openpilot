import json

import pytest

from openpilot.selfdrive.ui.carrot_hud.remote_battery import MAX_AGE, READ_INTERVAL, RemoteBattery, read_remote


def write(path, **record):
  path.write_text(json.dumps(record))


@pytest.mark.parametrize('battery, shown', [(None, None), (0, 0), (85, 85), (100, 100), (130, 100)])
def test_connected_remote_with_and_without_a_reported_battery(tmp_path, battery, shown):
  path = tmp_path / 'remote.json'
  write(path, time=100., battery=battery)
  assert read_remote(101., path) == (True, shown)


@pytest.mark.parametrize('content', ['', '{', '[]', 'null', '{"time": 100.0}', '{"battery": 5}', '{"time": "x", "battery": 5}',
                                     '{"time": 100.0, "battery": "x"}'])
def test_a_broken_record_shows_nothing(tmp_path, content):
  path = tmp_path / 'remote.json'
  path.write_text(content)
  assert read_remote(100., path) == (False, None)


def test_missing_old_and_future_records_show_nothing(tmp_path):
  path = tmp_path / 'remote.json'
  assert read_remote(100., path) == (False, None)
  write(path, time=100., battery=50)
  assert read_remote(100. + MAX_AGE, path) == (True, 50)
  assert read_remote(100.1 + MAX_AGE, path) == (False, None)
  assert read_remote(99., path) == (False, None)


def test_reads_twice_a_second_and_the_key_follows(tmp_path):
  path = tmp_path / 'remote.json'
  remote = RemoteBattery(path)
  remote.update(100.)
  assert remote.key() == (False, None)
  write(path, time=100., battery=21)
  remote.update(100. + READ_INTERVAL / 2)
  assert remote.key() == (False, None)
  remote.update(100. + READ_INTERVAL)
  assert remote.key() == (True, 21)
  path.unlink()
  remote.update(100. + 2 * READ_INTERVAL)
  assert remote.key() == (False, None)
