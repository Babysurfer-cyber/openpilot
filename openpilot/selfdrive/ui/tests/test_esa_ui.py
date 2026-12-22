import math
import wave

import numpy as np
import pytest

from openpilot.cereal import messaging
from openpilot.common.basedir import BASEDIR
from openpilot.selfdrive.ui import esa_voice
from openpilot.selfdrive.ui.carrot_hud import esa_banner

SOUNDS = f'{BASEDIR}/openpilot/selfdrive/assets/'


def message(**fields):
  esa = messaging.new_message('emergencyStopAssist').emergencyStopAssist
  for name, value in {'navValid': True, 'remoteConnected': True, **fields}.items():
    setattr(esa, name, value)
  return esa


def test_nothing_without_a_fresh_active_state():
  assert esa_banner.banner(message(), fresh=True) == esa_banner.NONE
  assert esa_banner.banner(message(state='searching'), fresh=False) == esa_banner.NONE


@pytest.mark.parametrize("state,text", [
  ('requested', "비상 정차 모드 시작"), ('laneWait', "우측 차로 안전 확인 중"), ('laneChange', "우측 차로 이동 중"), ('searching', "안전한 갓길 탐색 중"),
  ('zoneFork', "분기점 통과 중"), ('zoneRest', "휴게시설 통과 중"), ('zoneToll', "톨게이트 통과 중"), ('zoneTunnel', "터널 통과 중"),
  ('hold', "갓길 진입 보류"), ('entering', "갓길 진입 중"), ('stopped', "비상 정차 완료"), ('canceled', "비상 정차 모드 해제"),
  ('fault', "비상 정차 불가, 운전자 제어 필요")])
def test_state_texts_and_the_simulation_line(state, text):
  b = esa_banner.banner(message(state=state), fresh=True)
  assert b.title == "EMERGENCY STOP" and b.state == text
  assert ("시뮬레이션" in b.simulation) == (state != 'canceled')
  assert not esa_banner.banner(message(state=state, controlEnabled=True), fresh=True).simulation
  english = esa_banner.banner(message(state=state), fresh=True, korean=False)
  assert english.state.isascii() and english.simulation.isascii()


def test_details_name_the_reason():
  assert esa_banner.banner(message(state='hold', reason='rearApproach'), fresh=True).detail == "우측 후방 접근 차량"
  assert "후보" in esa_banner.banner(message(state='hold', reason='obstacleUnverified', candidate=True), fresh=True).detail
  assert esa_banner.banner(message(state='canceled', cancelCause='brake'), fresh=True).detail == "브레이크 페달"
  detail = esa_banner.banner(message(state='searching', reason='narrow', navValid=False, remoteConnected=False), fresh=True).detail
  assert detail == "갓길 폭 2.5 m 미만, 내비 신호 끊김, 리모컨 연결 끊김"


def test_banner_uses_only_characters_the_hud_font_has():
  from openpilot.selfdrive.carrot.esa.const import CANCEL_TEXT, REASON_TEXT, STATE_TEXT
  texts = [*CANCEL_TEXT.values(), *REASON_TEXT.values(), *STATE_TEXT.values()]
  texts += [esa_banner.banner(message(state='hold', reason='obstacleUnverified', candidate=True), fresh=True).detail,
            esa_banner.banner(message(state='hold'), fresh=True).simulation]
  assert all(ord(c) < 127 or 0xAC00 <= ord(c) <= 0xD7A3 for text in texts for c in text)


class SM(dict):
  def __init__(self):
    super().__init__({'emergencyStopAssist': message()})
    self.updated = {'emergencyStopAssist': True}


@pytest.fixture
def voice(monkeypatch):
  clock = [100.0]
  monkeypatch.setattr(esa_voice.time, 'monotonic', lambda: clock[0])
  player, sm = esa_voice.EsaVoice(48000), SM()
  def say(state=None, busy=False, wait=0.0, enabled=False, language='sounds'):
    clock[0] += wait
    esa = sm['emergencyStopAssist']
    if state:
      esa.voice, esa.voiceSeq, esa.controlEnabled = state, esa.voiceSeq + 1, enabled
    player.update(sm, busy, SOUNDS + language, SOUNDS + 'sounds_eng')
    return player
  say()
  return say


def seconds(player):
  return 0 if player.playing is None else len(player.playing) / 48000


def test_request_always_says_that_it_is_a_simulation(voice):
  simulated = seconds(voice('requested'))
  p = voice()
  while p.playing is not None:
    p.read(4096)
  assert simulated > seconds(voice('requested', enabled=True)) + 2.5


def test_next_state_waits_for_the_simulation_notice_but_an_error_does_not(voice):
  first = voice('requested').playing
  assert voice('searching', wait=2.0).playing is first
  p = voice('fault', wait=0.1)
  assert p.playing is not None and p.playing is not first and p.waiting is None


def test_selfdrive_alert_wins_and_the_state_follows_it(voice):
  assert voice('hold', busy=True).playing is None
  assert voice(busy=True, wait=1.0).playing is None
  assert voice(wait=0.1).playing is not None
  assert voice(busy=True).playing is None, "an alert ends the clip"
  assert voice('hold', busy=True).playing is None
  assert voice(wait=esa_voice.MAX_WAIT_S + 0.1).playing is None, "too old to be true"


def test_clip_is_read_once(voice):
  p = voice('hold')
  length = len(p.playing)
  chunks = [p.read(4096) for _ in range(math.ceil(length / 4096))]
  assert p.playing is None and np.abs(np.concatenate(chunks)).max() > 0.3
  assert not p.read(4096).any()
  assert voice().playing is None


def test_other_languages_get_one_chime(voice):
  with wave.open(SOUNDS + 'sounds_eng/prompt.wav') as f:
    chime = f.getnframes() / f.getframerate()
  assert seconds(voice('requested', language='sounds_eng')) == pytest.approx(chime + esa_voice.GAP_S, abs=0.01)


def test_every_spoken_state_has_a_korean_clip():
  for name in {*esa_voice.CLIPS.values(), esa_voice.SIMULATION}:
    clip = esa_voice.read_clip(f'{SOUNDS}sounds/audio_esa_{name}.wav', 48000)
    assert 0.8 < len(clip) / 48000 < 4.0 and 0.3 < np.abs(clip).max() <= 1.0


def test_soundd_plays_it_only_between_alerts():
  from openpilot.selfdrive.ui.soundd import AudibleAlert, Soundd
  soundd = Soundd.__new__(Soundd)
  soundd.current_alert, soundd.current_alert_type, soundd.current_sound_frame, soundd.current_volume = AudibleAlert.none, '', 0, 0.5
  soundd.esa_voice = esa_voice.EsaVoice(48000)
  soundd.esa_voice.playing = np.full(8, 0.4, dtype=np.float32)
  np.testing.assert_allclose(soundd.get_sound_data(4), 0.2)
  soundd.current_alert, soundd.loaded_sounds = AudibleAlert.warningImmediate, {AudibleAlert.warningImmediate: np.full(4, 0.1, dtype=np.float32)}
  np.testing.assert_allclose(soundd.get_sound_data(4), 0.05)
