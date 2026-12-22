"""The emergency-stop action: only a 3 s hold, never a click, never next to another long action."""
import pytest

from openpilot.selfdrive.carrot.bluetooth.model import ACTIONS, EMERGENCY_ACTION, CommandReader, CommandWriter, Decoder, validate_config

MAC = 'AA:BB:CC:DD:EE:01'
OFF, ON = {'double': False, 'long': False}, {'double': True, 'long': True}


def press(decoder, seconds, key=115, start=10.0, blocked=()):
  """Hold a key; flush every 10 ms like the daemon. Returns (time, token) pairs."""
  out = [(0.0, t) for t in decoder.feed(1, key, 1, start) + decoder.feed(0, 0, 0, start)]
  for i in range(1, round(seconds * 100)):
    if i in blocked:
      decoder.cancel_holds()
    out += [(i / 100, t) for t in decoder.flush(start + i / 100)]
  end = start + seconds
  out += [(seconds, t) for t in decoder.feed(1, key, 0, end) + decoder.feed(0, 0, 0, end)]
  return out + [(seconds + i / 100, t) for i in range(1, 60) for t in decoder.flush(end + i / 100)]


@pytest.mark.parametrize('row,gestures', [('key:115', OFF), ('key:115', ON), ('key:115@long', ON), ('key:115@double', ON)])
def test_fires_once_at_three_seconds_on_every_row(row, gestures):
  decoder = Decoder(mapping={row: EMERGENCY_ACTION}, gestures=gestures)
  for held in (0.1, 1.0, 2.9):
    assert not [t for _, t in press(decoder, held) if t.endswith('emergency') or decoder.clicks.mapping.get(t)]
  events = [e for e in press(decoder, 8.0, start=100.0) if e[1].endswith('emergency')]
  assert len(events) == 1 and events[0][0] == pytest.approx(3.0, abs=0.02)


def test_the_short_press_keeps_its_action_and_the_other_long_action_never_runs():
  decoder = Decoder(mapping={'key:115': 'gapAdjustCruise', 'key:115@long': EMERGENCY_ACTION}, gestures=ON)
  assert [t for _, t in press(decoder, 0.2)] == ['key:115']
  assert press(decoder, 1.5, start=20.0) == []
  assert [t for _, t in press(decoder, 3.5, start=30.0)] == ['key:115@emergency']
  decoder = Decoder(mapping={'key:115': EMERGENCY_ACTION, 'key:115@long': 'cancel'}, gestures=ON)
  assert [t for _, t in press(decoder, 3.5)] == ['key:115@emergency'], "no cruise cancel on the way to the request"


def test_disabled_gesture_row_does_not_reserve_the_button():
  decoder = Decoder(mapping={'key:115': 'gapAdjustCruise', 'key:115@long': EMERGENCY_ACTION}, gestures=OFF)
  assert [t for _, t in press(decoder, 3.5)] == ['key:115']


def test_pedals_and_car_buttons_do_not_block_the_hold():
  decoder = Decoder(mapping={'key:115': EMERGENCY_ACTION}, gestures=OFF)
  assert [t for _, t in press(decoder, 3.2, blocked=(50, 200))] == ['key:115@emergency'], "the same hold also ends a request"


def test_release_between_two_flushes_still_counts():
  decoder = Decoder(mapping={'key:115': EMERGENCY_ACTION}, gestures=OFF)
  decoder.feed(1, 115, 1, 10.0)
  decoder.feed(0, 0, 0, 10.0)
  decoder.feed(1, 115, 0, 13.01)
  assert decoder.feed(0, 0, 0, 13.01) == ['key:115@emergency']


def test_stalled_reader_does_not_request_late():
  decoder = Decoder(mapping={'key:115': EMERGENCY_ACTION}, gestures=OFF)
  decoder.feed(1, 115, 1, 10.0)
  decoder.feed(0, 0, 0, 10.0)
  assert decoder.flush(25.0) == []


def test_touch_direction_must_be_held():
  decoder = Decoder('yiser-j6', {'up': EMERGENCY_ACTION, 'down': 'decelCruise'}, gestures=OFF)
  def touch(y, now, down=True):
    decoder.feed(1, 330, int(down), now)
    decoder.feed(3, 0, 300, now)
    decoder.feed(3, 1, y, now)
    return decoder.feed(0, 0, 0, now)
  touch(300, 10.0)
  touch(500, 10.1)                                   # swipe recognized: "up"
  assert decoder.flush(13.0) == [] and decoder.flush(13.11) == ['up@emergency']
  assert touch(500, 13.5, down=False) == []


def test_test_mode_shows_the_press_only():
  decoder = Decoder(mapping={'key:115': EMERGENCY_ACTION}, learning=True, gestures=OFF)
  assert [t for _, t in press(decoder, 3.5)] == ['key:115@long']


def test_own_channel_and_config(tmp_path, monkeypatch):
  assert EMERGENCY_ACTION in ACTIONS
  device = {'name': 'remote', 'profile': 'generic', 'enabled': True, 'mapping': {'key:115@long': EMERGENCY_ACTION}}
  assert validate_config({'devices': {MAC: device}})['devices'][MAC]['gestures']['long']
  now = 50.0
  monkeypatch.setattr('openpilot.selfdrive.carrot.bluetooth.model.time.monotonic', lambda: now)
  readers = {c: CommandReader(c, tmp_path) for c in ('cruise', 'lane', 'blinker', 'emergency')}
  CommandWriter(tmp_path).send(MAC, EMERGENCY_ACTION, 50.1, button='key:115')
  assert readers['emergency'].read(now=50.2) == EMERGENCY_ACTION and readers['emergency'].button == 'key:115'
  assert all(readers[c].read(now=50.2) is None for c in ('cruise', 'lane', 'blinker'))
  late = CommandReader('emergency', tmp_path)
  late.started = 40.0
  assert late.read(now=50.1 + 0.5) is None, "an old press never requests later"
