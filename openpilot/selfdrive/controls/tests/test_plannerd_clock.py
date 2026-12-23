"""plannerd plans once per model frame and hands radard's leads to the planner unchanged."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, log


class EndOfInputs(Exception):
  pass


SERVICES = ('modelV2', 'radarState', 'carState', 'carControl', 'liveParameters')


def run_planner_events(mocker, radar_offset_ms=0, *, v_ego=10.0, gas_pressed=False, invalid=()):
  model_times = set(range(0, 1000, 50))
  radar_times = {time_ms + radar_offset_ms for time_ms in model_times}
  events = iter(sorted(model_times | radar_times))
  radar_state = log.RadarState.new_message()
  radar_state.leadOne.status = radar_state.leadOne.radar = True
  radar_state.leadOne.radarTrackId = 35
  radar_state.leadOne.dRel = 5.5
  radar_state.leadOne.vLead = radar_state.leadOne.vLeadK = 0.217
  radar_state.leadOne.vRel = 0.17

  class SubMaster:
    def __init__(self):
      self.now = 10.0
      self.frame = -1
      self.updated = dict.fromkeys(SERVICES, False)
      self.data = {
        'radarState': radar_state,
        'carState': SimpleNamespace(vEgo=v_ego, gasPressed=gas_pressed),
        'carControl': SimpleNamespace(),
        'modelV2': SimpleNamespace(frameId=0),
      }

    def update(self):
      try:
        offset_ms = next(events)
      except StopIteration:
        raise EndOfInputs from None
      self.now = 10.0 + offset_ms / 1000.0
      self.frame += 1
      for service in SERVICES:
        self.updated[service] = offset_ms in (radar_times if service == 'radarState' else model_times)
      self.data['modelV2'].frameId = offset_ms // 50

    def __getitem__(self, service):
      return self.data[service]

    def all_checks(self, services):
      return not set(services) & set(invalid)

  sm = SubMaster()
  sub_master_factory = mocker.Mock(return_value=sm)
  calls = []

  def planner(name):
    def record(step):
      return lambda *args: calls.append((sm.now, f'{name}.{step}', args))
    return SimpleNamespace(update=record('update'), publish=record('publish'))

  sent = []
  pm = SimpleNamespace(send=lambda service, msg: sent.append((sm.now, service, msg)))
  ldw = SimpleNamespace(left=True, right=False, update=mocker.Mock())
  carrot = SimpleNamespace(mode='acc')
  namespace = {
    'car': car,
    'Params': mocker.Mock(),
    'Priority': SimpleNamespace(CTRL_LOW=0),
    'config_realtime_process': mocker.Mock(),
    'cloudlog': mocker.Mock(),
    'LongitudinalPlanner': lambda _cp: planner('longitudinal'),
    'LateralPlanner': lambda _cp, debug: planner('lateral'),
    'LaneDepartureWarning': lambda: ldw,
    'CarrotPlanner': lambda: carrot,
    'messaging': SimpleNamespace(
      log_from_bytes=lambda _value, _schema: SimpleNamespace(brand='hyundai'),
      PubMaster=lambda _services: pm,
      SubMaster=sub_master_factory,
      new_message=lambda _service: SimpleNamespace(driverAssistance=SimpleNamespace()),
    ),
  }
  # Exercise the production event loop without loading hardware, messaging or
  # the native MPC solver. Only imports and the __main__ invocation are omitted.
  path = Path(__file__).parents[1] / 'plannerd.py'
  tree = ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
  tree.body = [node for node in tree.body if isinstance(node, (ast.Assign, ast.FunctionDef))]
  exec(compile(tree, str(path), 'exec'), namespace)
  with pytest.raises(EndOfInputs):
    namespace['main']()
  return SimpleNamespace(calls=calls, sent=sent, sm=sm, pm=pm, carrot=carrot, ldw=ldw, radar_state=radar_state,
                         sub_master=sub_master_factory.call_args)


MODEL_CLOCK = [10.0 + n * 0.05 for n in range(20)]
STEPS = ['lateral.update', 'lateral.publish', 'longitudinal.update', 'longitudinal.publish']


@pytest.mark.parametrize('radar_offset_ms', (0, 1, 20, 49))
def test_every_model_frame_is_planned_once_whatever_the_radar_timing(mocker, radar_offset_ms):
  run = run_planner_events(mocker, radar_offset_ms)

  assert run.sub_master.kwargs['poll'] == 'modelV2'
  assert 'radarState' in run.sub_master.args[0]
  for step in STEPS:
    assert [now for now, name, _ in run.calls if name == step] == pytest.approx(MODEL_CLOCK)
  # The steering plan goes out before the slower longitudinal solver starts.
  assert [name for _, name, _ in run.calls] == STEPS * len(MODEL_CLOCK)


def test_planners_share_one_submaster_and_carrot_planner(mocker):
  run = run_planner_events(mocker)
  for _, name, args in run.calls:
    expected = (run.sm, run.carrot) if name.endswith('update') else (run.sm, run.pm, run.carrot)
    assert len(args) == len(expected) and all(a is b for a, b in zip(args, expected, strict=True)), name


@pytest.mark.parametrize('v_ego,gas_pressed', [(10.0, False), (0.05, False), (0.05, True)])
def test_radard_leads_reach_the_planner_unchanged(mocker, v_ego, gas_pressed):
  # plannerd has no lead filter of its own: near a stop it must not hold or replace a lead.
  run = run_planner_events(mocker, v_ego=v_ego, gas_pressed=gas_pressed)
  planned = [args[0]['radarState'] for _, name, args in run.calls if name == 'longitudinal.update']
  assert len(planned) == len(MODEL_CLOCK)
  assert all(radar_state is run.radar_state for radar_state in planned)
  assert run.radar_state.leadOne.vLead == pytest.approx(0.217)
  assert run.radar_state.leadOne.dRel == 5.5


@pytest.mark.parametrize('invalid', ['', 'carState', 'carControl', 'modelV2', 'liveParameters'])
def test_lane_departure_warning_is_sent_with_every_plan(mocker, invalid):
  run = run_planner_events(mocker, 20, invalid=(invalid,))
  assert [now for now, _, _ in run.sent] == pytest.approx(MODEL_CLOCK)
  assert {service for _, service, _ in run.sent} == {'driverAssistance'}
  for _, _, msg in run.sent:
    assert msg.valid == (invalid == '')
    assert msg.driverAssistance.leftLaneDeparture and not msg.driverAssistance.rightLaneDeparture
  # ldw gets the frame counter it uses for its blinker timing.
  assert [c.args[0] for c in run.ldw.update.call_args_list] == list(range(0, 40, 2))
