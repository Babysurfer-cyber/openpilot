"""What the current HUD code hands to the native (modern) onroad renderer."""
import importlib
import json
import math
import re
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.ui.onroad.second_lead import second_lead_slows

UI_DIR = Path(__file__).resolve().parents[1]
READER = UI_DIR / 'onroad_native/crates/ingest/src/hud.rs'
MODULE = 'openpilot.selfdrive.ui.native_hud'


class Messages(dict):
  """SubMaster: everything alive and valid unless said otherwise."""

  def __init__(self, dead=(), **services):
    super().__init__(services)
    self.alive = {name: name not in dead for name in [*services, 'carState', 'radarState', 'roadCameraState']}
    self.valid = self.alive


@pytest.fixture
def hud(monkeypatch):
  ui_state = NS(is_metric=True, params=NS(get_int=lambda key: 2), params_memory=None, sm=Messages())
  renderer = NS(lane_blink=NS(direction=1, visible=True), _show_plot_mode=300, ticks=[],
                _refresh_hud_params=lambda now: renderer.ticks.append('params'), _update_state=lambda: renderer.ticks.append('state'),
                _korean=True)
  snapshot = NS(custom_sr=0.0, branch_model='branch (model)')
  for name, module in {
    'openpilot.selfdrive.ui.onroad.hud_renderer': NS(HudRenderer=lambda: renderer, KM_TO_MILE=0.621371),
    'openpilot.selfdrive.ui.ui_state': NS(ui_state=ui_state),
    'openpilot.selfdrive.ui.carrot_param_cache': NS(BorderParamSnapshot=lambda: snapshot, read_border_params=None,
                                                    TimedSnapshotCache=lambda first, read: NS(refresh=lambda now: first)),
    'openpilot.selfdrive.ui.onroad.turn_info_hud': NS(RouteBar=object, format_distance=lambda m, metric: f'{m} m'),
    'openpilot.selfdrive.ui.onroad.signal_boxes': NS(frame_boxes=None),
    'openpilot.selfdrive.ui.onroad.exp_button': NS(experimental_icon_shown=lambda mode, state: mode),
  }.items():
    monkeypatch.setitem(sys.modules, name, module)
  errors: list[str] = []
  monkeypatch.delitem(sys.modules, MODULE, raising=False)
  module = importlib.import_module(MODULE)
  monkeypatch.setattr(module, 'cloudlog', NS(exception=errors.append))
  yield NS(module=module, make=module.NativeHud, renderer=renderer, ui_state=ui_state, errors=errors)
  sys.modules.pop(MODULE, None)


def only(native, **parts):
  """Replaces every part of the HUD: the named ones give this, the others nothing."""
  for name in ('_panel', '_status', '_navigation', '_signals', '_road', '_border'):
    give = parts.get(name, dict)
    def part(sm, now, give=give):
      return give()
    part.__name__ = name
    setattr(native, name, part)


def test_every_tick_runs_the_current_hud_once(hud):
  native = hud.make()
  only(native, _panel=lambda: {'gap': 1}, _road=lambda: {'icons': []})
  assert json.loads(native.update()) == {'gap': 1, 'icons': []} == json.loads(native.update())
  assert hud.renderer.ticks == ['params', 'state'] * 2
  assert native.lane_blink is hud.renderer.lane_blink and native.plot_mode == 255


def fail():
  raise KeyError('carState')


@pytest.mark.parametrize('bad', [fail, lambda: {'value': math.nan}, lambda: {'value': object()}])
def test_one_bad_value_does_not_take_the_other_parts_away(hud, bad):
  native = hud.make()
  only(native, _panel=lambda: {'gap': 1}, _navigation=bad, _border=lambda: {'decel': 0})
  for _ in range(3):
    assert json.loads(native.update()) == {'gap': 1, 'decel': 0}
  assert len(hud.errors) == 1 and '_navigation' in hud.errors[0]  # said once, not twenty times a second


def test_nothing_to_show_is_still_an_object(hud):
  native = hud.make()
  only(native)
  assert native.update() == '{}'


@pytest.mark.parametrize('korean, metric, expected', [
  (True, True, '12.3km 남음'), (False, True, '12.3km left'), (True, False, '7.6mi 남음'), (False, False, '7.6mi left')])
def test_remaining_distance(hud, korean, metric, expected):
  assert hud.module.remaining_words(12_300, korean, metric) == expected


def test_arrival_is_a_twelve_hour_clock(hud, monkeypatch):
  for hour, korean, english in ((0, '오전 12:05', '12:05 am'), (9, '오전 9:05', '9:05 am'), (12, '오후 12:05', '12:05 pm'),
                                (21, '오후 9:05', '9:05 pm')):
    monkeypatch.setattr(hud.module, 'time', NS(localtime=lambda at, hour=hour: NS(tm_hour=hour, tm_min=5)))
    assert hud.module.arrival_words(600, True, 0.0) == f'{korean} 도착'
    assert hud.module.arrival_words(600, False, 0.0) == f'Arrive {english}'


@pytest.mark.parametrize('gas, state, expected', [
  (True, 'overriding', True), (False, 'overriding', False), (False, 'preEnabled', True), (False, 'enabled', False)])
def test_only_a_pedal_takes_the_cruise_over(hud, gas, state, expected):
  # `overriding` with the accelerator untouched is the steering wheel.
  message = log.SelfdriveState.new_message(enabled=True, state=state)
  assert hud.module.pedal_sets_speed(gas, message.state) is expected


def test_traffic_bar_parts_stay_inside_the_bar(hud):
  def segment(start, length, code):
    return NS(start_m=start, length_m=length, code=code)
  bar = NS(state=NS(visible=True, total_m=2000, fraction=0.25), segments=(segment(-100, 600, 2), segment(500, 500, 0), segment(1500, 900, 4)),
           atc_fraction=0.5, safe_marks=False, stock=True)
  out = hud.module._route_bar(bar, True, True)
  assert out['parts'] == [[0.0, 0.25, 2], [0.75, 1.0, 4]] and out['travelled'] == 0.25 and out['label'] == '순정 2km'
  # The stock bar has white lines at 100 m and 200 m only.
  assert out['marks'] == [0.5, 0.05, 0.1] and not out['plain']
  assert hud.module._route_bar(None, True, True) is None


def leads(prob, x):
  return [NS(prob=prob, x=[x])]


@pytest.mark.parametrize('lead, expected', [((0.9, 41.52), 40.0), ((0.4, 41.52), None), ((0.9, 1.0), None)])
def test_vision_lead_is_measured_from_the_bumper(hud, monkeypatch, lead, expected):
  monkeypatch.setattr(hud.module.desire_draw, 'frame_icons', lambda sm, now: [NS(name='turnLeft', dx=-3)])
  sm = Messages(dead=('radarState',), carState=NS(carrotCruise=1), modelV2=NS(leadsV3=leads(*lead)),
                longitudinalPlan=NS(longitudinalPlanSource=NS(raw=2), aTarget=-1.0), carControl=NS(longActive=True))
  out = hud.make()._road(sm, 0.0)
  assert out.get('vision_lead') == expected
  assert out['icons'] == [['turnLeft', -3]] and out['carrot_cruise'] and out['second_lead_decides'] and 'slow' not in out


def test_red_second_lead_means_it_slows_the_car():
  def slows(source='lead1', accel=-1.0, active=True, dead=()):
    plan = log.LongitudinalPlan.new_message(longitudinalPlanSource=source, aTarget=accel)
    return second_lead_slows(Messages(dead=dead, longitudinalPlan=plan, carControl=NS(longActive=active)))
  assert slows() and slows(accel=-0.31)
  # lead0 is the lead itself; keeping the speed, driving by hand and a dead planner are no reason either.
  assert not any((slows('lead0'), slows('cruise'), slows('e2e'), slows(accel=-0.2), slows(accel=0.5), slows(active=False),
                  slows(dead=('longitudinalPlan',))))


def test_lamps_mirror_the_vehicle(hud, monkeypatch):
  monkeypatch.setattr(hud.module, 'border_lamps', lambda state, valid, pulse: (state.lamp and valid, False))
  monkeypatch.setattr(hud.module, 'corner_texts', lambda sm, params: (params.branch_model, 'delay'))
  state = NS(leftBlinker=True, rightBlinker=True, lamp=True, aEgo=0.0, steeringAngleDeg=0.0)
  out = hud.make()._border(Messages(carState=state), 0.0)
  assert out['lamps'] == [2, 1] and out['decel'] == 0 and out['corners'] == ['branch (model)', 'delay', '', '']
  # The steering angle marker belongs to the current screen only.
  assert set(out) == {'lamps', 'decel', 'corners'}
  assert hud.make()._border(Messages(dead=('carState',), carState=state), 0.0) == {}


def test_deceleration_goes_out_in_metres_per_second_squared(hud, monkeypatch):
  monkeypatch.setattr(hud.module, 'border_lamps', lambda state, valid, pulse: (False, False))
  monkeypatch.setattr(hud.module, 'corner_texts', lambda sm, params: ('', ''))

  def decel(a_ego):
    native = hud.make()
    state = NS(leftBlinker=False, rightBlinker=False, aEgo=a_ego, steeringAngleDeg=0.0)
    return [native._border(Messages(carState=state), 0.0)['decel'] for _ in range(12)][-1]
  assert decel(-2.0) == pytest.approx(2.0, abs=0.01) and decel(-3.5) == pytest.approx(3.5, abs=0.01)
  assert decel(1.5) == 0 and decel(0.0) == 0


def test_every_key_is_known_to_the_reader(hud):
  source = (UI_DIR / 'native_hud.py').read_text(encoding='utf-8')
  # Keys are the strings before a colon and the ones assigned with ["..."].
  keys = set(re.findall(r'"([a-z_]+)":', source)) | set(re.findall(r'\["([a-z_]+)"\] \|?=', source))
  reader = READER.read_text(encoding='utf-8').split('mod tests')[0]
  # The reader names its fields in lists between braces.
  known = {word for block in re.findall(r'\{([\sa-z_,]+)\}', reader) for word in re.findall(r'[a-z_]+', block)}
  assert len(keys) > 40 and keys - known == set()


@pytest.mark.parametrize('on, fault, korean, expected', [
  (True, '', True, ''), (False, 'full', True, '저장공간 부족'), (False, 'failed', True, '녹화 실패'),
  (False, 'full', False, 'Storage full'), (False, '', True, '')])
def test_the_recording_shows_from_the_tap_on_and_says_why_it_failed(hud, on, fault, korean, expected):
  native = hud.make(NS(is_recording=lambda: on, fault=lambda: fault))
  hud.renderer._show_debug_ui, hud.renderer._show_tpms, hud.renderer._korean = 0, 0, korean
  hud.renderer.device_rows = lambda now: []
  sm = Messages(deviceState=NS(networkType=NS(raw=None)), carState=NS(gearShifter='drive'))
  assert native._status(sm, 12.0)['record'] == {'on': on, 'fault': expected}


@pytest.mark.parametrize('rows', ([], [('CPU', '81°C', True)]))
def test_device_rows_come_from_the_current_hud(hud, rows):
  native, asked = hud.make(), []
  hud.renderer._show_debug_ui, hud.renderer._show_tpms = 0, 0
  hud.renderer.device_rows = lambda now: asked.append(now) or rows
  sm = Messages(deviceState=NS(networkType=NS(raw=None)), carState=NS(gearShifter='drive'))
  out = native._status(sm, 12.0)
  assert asked == [12.0]
  assert out.get('device', []) == rows
