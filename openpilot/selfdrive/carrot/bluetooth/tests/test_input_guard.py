"""A remote that sends more than a hand can press is locked, and a bouncing lane button asks for one lane only."""
import os
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.carrot.bluetooth import daemon
from openpilot.selfdrive.carrot.bluetooth.model import CommandWriter, Decoder, InputGuard
from openpilot.selfdrive.selfdrived.events import ET, EVENTS
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR, load_translations

MAC, OTHER = '00:11:22:33:44:55', '66:77:88:99:AA:BB'


def train(guard, period, count, action='accelCruise', start=10., mac=MAC):
  result = []
  for i in range(count):
    guard.press(mac, start + i * period)
    result.append(guard.refuse(mac, action, start + i * period))
  return result


@pytest.mark.parametrize('period', [.06, .1, .17, .2, .24])
def test_a_chattering_button_locks_the_remote_after_a_few_presses(period):
  assert train(InputGuard(), period, 50) == [''] * 4 + ['locked'] * 46


@pytest.mark.parametrize('period', [.26, .3, .5, 1.])
def test_quick_presses_by_hand_are_all_accepted(period):
  assert train(InputGuard(), period, 40) == [''] * 40


def test_four_presses_at_the_fastest_measured_rate_are_accepted():
  guard = InputGuard()
  for burst in range(5):  # four in 0.6 s, then a look at the set speed
    assert train(guard, .19, 4, start=10. + 2 * burst) == [''] * 4


def test_the_bounce_of_a_single_press_does_not_count():
  guard = InputGuard()
  for press in range(4):
    assert train(guard, .008, 6, start=10. + .5 * press) == [''] * 6


def test_the_lock_holds_every_button_but_cancel_until_the_remote_is_quiet():
  guard = InputGuard()
  train(guard, .1, 10)  # last press at 10.9
  assert guard.refuse(MAC, 'cancel', 11.) == guard.refuse(MAC, 'cancelLong', 11.) == ''
  assert train(guard, 1., 2, 'laneLeft', start=12.) == ['locked'] * 2
  assert guard.refuse(MAC, 'gapAdjustCruise', 17.9) == 'locked'
  assert train(guard, 1., 1, mac=OTHER, start=17.9) == ['']  # another remote keeps working
  assert train(guard, 1., 1, start=18.1) == ['']             # five quiet seconds after 13.0


def test_one_announcement_per_lock():
  guard = InputGuard()
  train(guard, .1, 6)
  assert [guard.announce(MAC), guard.announce(MAC), guard.announce(OTHER)] == [True, False, True]
  train(guard, .1, 6, start=30.)
  assert guard.announce(MAC)


@pytest.mark.parametrize('action, other', [('laneLeft', 'laneRight'), ('laneRight', 'laneLeft')])
def test_a_lane_button_needs_a_quiet_second_before_the_next_lane(action, other):
  guard = InputGuard()
  assert [guard.refuse(MAC, action, t) for t in (10., 10.25, 11.2, 12.1)] == ['', 'repeat', 'repeat', 'repeat']
  assert guard.refuse(MAC, action, 13.2) == ''
  assert guard.refuse(MAC, other, 13.6) == ''  # a correction to the other side is not a repeat


def test_the_decoder_reports_presses_and_touches_but_not_holds_or_wheel_steps():
  def pressed(decoder, *events):
    decoder.pressed = False
    for event in (*events, (0, 0, 0)):
      decoder.feed(*event, 1.)
    return decoder.pressed

  decoder = Decoder(mapping={'key:115@long': 'accelCruiseLong'})
  assert pressed(decoder, (1, 115, 1))
  assert not pressed(decoder, (1, 115, 2)) and not pressed(decoder, (1, 115, 0))
  assert not pressed(decoder, (2, 8, 1))  # a knob is turned faster than a button is pressed
  touch = Decoder('yiser-j6')
  assert pressed(touch, (3, 0, 300), (3, 1, 500), (1, 330, 1))
  assert not pressed(touch, (3, 0, 310)) and not pressed(touch, (1, 330, 0))


@pytest.mark.parametrize('action, period, engaged_from, sent', [
  ('accelCruise', .2, 0, 4),
  ('accelCruise', .2, 20, 0),   # already locked when the cruise comes on
  ('accelCruise', .5, 0, 40),
  ('laneLeft', .5, 0, 1),
  ('laneLeft', 1.2, 0, 40),
  ('cancel', .2, 0, 40),
])
def test_daemon_sends_only_what_the_guard_accepts(tmp_path, monkeypatch, action, period, engaged_from, sent):
  settings = {'devices': {MAC: {'profile': 'generic', 'enabled': True, 'mapping': {'key:115': action}}}}
  clock, step, actions, alerts = [10.], [-1], [], []

  class Writer(CommandWriter):
    def send(self, mac, name, *args, **kwargs):
      actions.append(name)
      super().send(mac, name, *args, **kwargs)

  class State(dict):
    alive = dict.fromkeys(('carState', 'deviceState', 'selfdriveState'), True)
    valid = {'carState': True}

    def update(self, _):
      step[0] += 1
      clock[0] = 10. + step[0] * period
      self['selfdriveState'].enabled = step[0] >= engaged_from

  state = State(carState=SimpleNamespace(canValid=True, vEgo=20, brakePressed=False, gasPressed=False, gearShifter='drive',
                                         buttonEvents=[]), deviceState=SimpleNamespace(started=True),
                selfdriveState=SimpleNamespace(enabled=False))
  fd, output = os.pipe()
  monkeypatch.setattr(daemon, 'RUNTIME', tmp_path)
  monkeypatch.setattr(daemon, 'config', lambda: settings)
  monkeypatch.setattr(daemon, 'CommandWriter', lambda: Writer(tmp_path))
  monkeypatch.setattr(daemon, 'announce_lock', lambda: alerts.append(step[0]))
  monkeypatch.setattr(daemon.time, 'monotonic', lambda: clock[0])
  monkeypatch.setattr(daemon.messaging, 'SubMaster', lambda _: state)
  monkeypatch.setattr(daemon, 'devices', lambda: {'input-0': (MAC, 'remote')})
  monkeypatch.setattr(daemon, 'open_input', lambda _: fd)

  class Done(Exception):
    pass

  def select(fds, *_):
    if step[0] >= 40:
      raise Done
    sec, usec = int(clock[0]), int(clock[0] % 1 * 1e6)
    os.write(output, b''.join(daemon.EVENT.pack(sec, usec, *event) for event in
                             [(1, 115, 1), (0, 0, 0), (1, 115, 0), (0, 0, 0)]))
    return fds, [], []

  monkeypatch.setattr(daemon.select, 'select', select)
  try:
    with pytest.raises(Done):
      daemon.main()
  finally:
    os.close(output)
  assert actions == [action] * sent
  assert alerts == ([max(4, engaged_from)] if action == 'accelCruise' and period == .2 else [])


def test_the_lock_is_announced_once_on_the_screen(tmp_path, monkeypatch):
  marker = tmp_path / 'locked'
  monkeypatch.setattr(daemon, 'REMOTE_LOCKED_FILE', str(marker))
  daemon.announce_lock()
  assert marker.exists()

  event = EVENTS[log.OnroadEvent.EventName.bluetoothRemoteLocked]
  assert list(event) == [ET.WARNING]  # never disengages or blocks engaging
  alert = event[ET.WARNING]
  assert alert.audible_alert == car.CarControl.HUDControl.AudibleAlert.prompt
  assert str(int(InputGuard.UNLOCK_QUIET_S)) in alert.alert_text_2
  for language in ('ko', 'zh-CHS'):
    translations, _ = load_translations(TRANSLATIONS_DIR / f'app_{language}.po')
    assert all(translations.get(text) for text in (alert.alert_text_1, alert.alert_text_2))
