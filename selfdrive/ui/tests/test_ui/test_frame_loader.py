"""Fixture diagnostics preserve every decoder call and its original failure."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.ui.tests.test_ui import frame_loader


def make_reader(get, **metadata):
  calls = []

  def factory(filename):
    calls.append(('factory', filename))

    def read(*args, **kwargs):
      calls.append(('get', args, kwargs))
      return get()

    return SimpleNamespace(get=read, **metadata)

  return factory, calls


def failing_gop(error, decoded=None):
  # Supply a decoder traceback without opening a route or decoding again.
  scope = {'error': error, 'decoded': SimpleNamespace(shape=(2, 100)) if decoded is None else decoded}
  exec(compile('''
def _get_one():
  num = frame_b = 0
  num_frames = 3
  ret = decoded
  private_route = 'https://private.example/route?lat=37.123'
  raise error
''', '<test>/tools/lib/framereader.py', 'exec'), scope)
  return scope['_get_one']


def test_success_returns_the_original_frame_without_diagnostics(monkeypatch, capsys):
  image = object()
  reader, calls = make_reader(lambda: [image])

  def unexpected_diagnostic():
    raise AssertionError('version lookup on successful decode')

  monkeypatch.setattr(frame_loader, '_ffmpeg_version', unexpected_diagnostic)
  assert frame_loader.load_ui_frame(reader, 'fixture') is image
  assert calls == [('factory', 'fixture'), ('get', (0,), {'pix_fmt': 'nv12'})]
  assert capsys.readouterr().out == ''


def test_count_failure_reports_only_counts_and_version_and_reraises_same_error(monkeypatch, capsys):
  error = AssertionError('private route metadata')
  failed_frame = failing_gop(error)
  reader, calls = make_reader(failed_frame)
  monkeypatch.setattr(frame_loader, '_ffmpeg_version', lambda: '6.1.1-3ubuntu5')

  with pytest.raises(AssertionError) as caught:
    frame_loader.load_ui_frame(reader, 'https://private.example/route?lat=37.123')

  assert caught.value is error
  traceback = error.__traceback__
  assert any(entry.tb_frame.f_code is failed_frame.__code__ for entry in _tracebacks(traceback))
  assert len(calls) == 2  # One constructor and one existing get; no retry.
  assert capsys.readouterr().out == 'UI fixture GOP frame count: expected=3 actual=2; ffmpeg=6.1.1-3ubuntu5\n'


def _tracebacks(traceback):
  while traceback is not None:
    yield traceback
    traceback = traceback.tb_next


def test_unrelated_assertion_is_not_reinterpreted_as_a_frame_count_failure(monkeypatch, capsys):
  error = AssertionError('another assertion')

  def failed():
    raise error

  reader, _ = make_reader(failed)
  monkeypatch.setattr(frame_loader, '_ffmpeg_version', lambda: pytest.fail('unrelated version lookup'))
  with pytest.raises(AssertionError) as caught:
    frame_loader.load_ui_frame(reader, 'fixture')
  assert caught.value is error
  assert capsys.readouterr().out == ''


def test_version_lookup_failure_cannot_mask_the_original_assertion(monkeypatch, capsys):
  error = AssertionError('private route metadata')
  reader, _ = make_reader(failing_gop(error))

  def missing_ffmpeg(*args, **kwargs):
    raise FileNotFoundError('private executable path')

  monkeypatch.setattr(frame_loader.subprocess, 'run', missing_ffmpeg)
  with pytest.raises(AssertionError) as caught:
    frame_loader.load_ui_frame(reader, 'fixture')
  assert caught.value is error
  assert capsys.readouterr().out == 'UI fixture GOP frame count: expected=3 actual=2; ffmpeg=unavailable\n'


@pytest.mark.parametrize('banner, version', [
  ('ffmpeg version 7.1.5-0+deb13u1 Copyright\nbuild details', '7.1.5-0+deb13u1'),
  ('ffmpeg version https://private.example/metadata', 'unavailable'),
  ('', 'unavailable'),
])
def test_version_output_is_limited_to_a_version_token(monkeypatch, banner, version):
  def result(args, **kwargs):
    assert args == ['ffmpeg', '-version']
    return SimpleNamespace(stdout=banner)

  monkeypatch.setattr(frame_loader.subprocess, 'run', result)
  assert frame_loader._ffmpeg_version() == version


def test_diagnostic_output_failure_cannot_mask_the_original_assertion(monkeypatch):
  error = AssertionError('original failure')
  reader, _ = make_reader(failing_gop(error))
  monkeypatch.setattr(frame_loader, '_ffmpeg_version', lambda: '6.1.1')

  def broken_output(*args, **kwargs):
    raise OSError('closed output')

  monkeypatch.setattr(frame_loader, 'print', broken_output, raising=False)
  with pytest.raises(AssertionError) as caught:
    frame_loader.load_ui_frame(reader, 'fixture')
  assert caught.value is error



@pytest.mark.parametrize('agrees', [True, False])
def test_screenshot_recovers_only_an_independently_verified_first_frame(agrees, monkeypatch):
  decoded = np.arange(12, dtype=np.uint8).reshape(2, 6)
  error = AssertionError('partial GOP')
  reader, calls = make_reader(failing_gop(error, decoded), vid_fmt='hevc', w=2, h=2)
  checked = []

  def decode_first(filename):
    checked.append(filename)
    return decoded[0 if agrees else 1].tobytes()

  monkeypatch.setattr(frame_loader, '_decode_first_nv12', decode_first)
  if agrees:
    np.testing.assert_array_equal(frame_loader.load_ui_frame(reader, 'fixture', verify_first_frame=True), decoded[0])
  else:
    with pytest.raises(AssertionError) as caught:
      frame_loader.load_ui_frame(reader, 'fixture', verify_first_frame=True)
    assert caught.value is error

  assert checked == ['fixture']
  assert calls == [('factory', 'fixture'), ('get', (0,), {'pix_fmt': 'nv12'})]
