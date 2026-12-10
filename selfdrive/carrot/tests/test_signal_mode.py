import ast
import json
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import signal_mode as policy
from openpilot.selfdrive.carrot.signal_start_guard import SignalStartRuntime
from openpilot.selfdrive.carrot.signal_stop_prepare import SignalStopPrepare, PrepareAccel
from openpilot.selfdrive.carrot.tests.test_signal_assist_runtime import SM
from openpilot.selfdrive.carrot.tests.test_signal_stop_prepare import observation
from openpilot.tools.signal_analysis.replay_signal_assist import planner_class, REPO
from openpilot.tools.signal_analysis.test_signal_assist_planner import inputs


@pytest.mark.parametrize('value,expected', [(0,0),(1,1),(2,2),(3,3),(4,4),(-1,0),(5,0),(None,0),('bad',0)])
def test_mode_values_fail_closed(value,expected):
  assert policy.read_mode(NS(get_int=lambda k:value))==expected


def test_missing_native_key_is_off_until_rebuild():
  class OldParams:
    def get_int(self,key):raise RuntimeError('unknown native key')
  assert policy.read_mode(OldParams())==0


@pytest.mark.parametrize('mode', [0,1,2,3,4])
def test_mode_owns_all_production_flags(monkeypatch,mode):
  from openpilot.selfdrive.modeld.signal_color_shadow import requested as observer
  from openpilot.selfdrive.modeld.signal_tracking_shadow import tracking_requested
  from openpilot.selfdrive.carrot.signal_display import display_requested
  from openpilot.selfdrive.carrot.signal_assist_runtime import requested
  monkeypatch.setattr(policy,'signal_mode',lambda:mode)
  assert observer()==tracking_requested()==display_requested()==(mode in (1,2,3))
  for name in ('start_guard_enabled','stop_prepare_enabled'):
    assert requested(policy.DIRECTORY/name)==(mode in (1,2,3))
  assert not requested(policy.DIRECTORY/'assist_enabled')


def test_off_on_ignores_pre_enable_observation_and_clears_red(monkeypatch,tmp_path):
  state=[0]
  monkeypatch.setattr(policy,'signal_mode',lambda:state[0])
  path=tmp_path/'observation'
  runtime=SignalStartRuntime(observation_path=path)
  sm=SM()
  obs,ctx=runtime.read(sm,10.)
  assert not ctx['enabled'] and runtime.guard is not None
  state[0]=1
  def packet(t,fid):
    return dict(version=1,stream='road',size=[1344,760],session='mode',timestamp=t,frame_id=fid,
                tracks=[dict(box=[640,250,680,270],raw='red')])
  path.write_text(json.dumps(packet(10.1,1)))
  assert runtime.read(sm,10.6)[0] is None
  for t,fid in [(10.7,2),(10.9,3)]:
    sm.recv_time=dict.fromkeys(sm.recv_time,t)
    path.write_text(json.dumps(packet(t,fid)))
    obs,ctx=runtime.read(sm,t)
    ctx.pop('now')
    dec=runtime.guard.update(t,obs,**ctx,gas=False,speed=0.,departure=True)
  assert dec.hold and dec.warn
  state[0]=0
  obs,ctx=runtime.read(sm,11.7)
  ctx.pop('now')
  dec=runtime.guard.update(11.7,obs,**ctx,gas=False,speed=0.,departure=True)
  assert not dec.hold and not dec.warn


@pytest.mark.parametrize('mode', [0,1,2,3])
def test_mode_one_notifies_without_moving_deceleration(monkeypatch,mode):
  monkeypatch.setattr(policy,'signal_mode',lambda:0)  # unrelated real transports OFF
  cls,_=planner_class((REPO/'selfdrive/carrot/carrot_functions.py').read_text(encoding='utf-8'))
  p=cls(stop_prepare=SignalStopPrepare())
  sm=inputs(speed=15.,distance=160.)
  sounds=[]
  for i in range(25):
    t=i*.05
    p.update(sm,80.,'acc',prepare_observation=observation(t),prepare_context=dict(now=t,enabled=mode>0,
      valid=True,drive=True,turning=False,geometry=lambda b:(30.,70.),actuate=mode in (2,3)))
    sounds+=p.events.events
  assert p.prepare_decision.active==(mode>0)
  assert sounds.count('trafficSignChanged')==int(mode>0)
  assert p.prepare_control_active==(mode in (2,3))
  assert (p.xState.name=='e2eStopPrepare')==(mode in (2,3))
  source=REPO/'selfdrive/controls/lib/longitudinal_planner.py'
  tree=ast.parse(source.read_text(encoding='utf-8'))
  klass=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='LongitudinalPlanner')
  method=next(n for n in klass.body if isinstance(n,ast.FunctionDef) and n.name=='apply_signal_stop_prepare')
  ns={}
  exec(compile(ast.Module([method],type_ignores=[]),str(source),'exec'),ns)
  target=NS(output_a_target=1.,output_v_target_now=20.,output_j_target_now=1.,output_should_stop=False,
    mpc=NS(mode='acc'),dt=.05,a_desired=1.,coasting_target=70.)
  target._signal_prepare_accel = PrepareAccel()
  target._signal_prepare_time = target._signal_prepare_previous = None
  sm['carState'].aEgo=0.
  sm['radarState'].leadTwo=NS(status=False)
  ns['apply_signal_stop_prepare'](target,sm,p,False,now=1.3)
  assert (target.output_a_target<0)==(mode in (2,3))
  if mode not in (2,3):
    assert target.output_a_target==1. and target.coasting_target==70.
  else:
    for next_mode in (1,0):
      t=1.4+(1-next_mode)*.1
      p.update(sm,80.,'acc',prepare_observation=observation(t),prepare_context=dict(now=t,enabled=next_mode>0,
        valid=True,drive=True,turning=False,geometry=lambda b:(30.,70.),actuate=False))
      target.output_a_target=1.
      ns['apply_signal_stop_prepare'](target,sm,p,False,now=t)
      assert target.output_a_target==1. and p.xState.name!='e2eStopPrepare'


@pytest.mark.parametrize('next_mode', [2,3])
def test_prepare_mode_change_requires_new_observation(monkeypatch,next_mode):
  from openpilot.selfdrive.carrot.signal_assist_runtime import SignalAssistRuntime
  from openpilot.selfdrive.carrot.signal_stop_prepare_runtime import SignalPrepareRuntime
  state=[1]
  monkeypatch.setattr(policy,'signal_mode',lambda:state[0])
  runtime=SignalPrepareRuntime()
  runtime.enabled=False
  # Isolate transport/mode boundary from camera validity, which has real-message tests.
  monkeypatch.setattr(SignalAssistRuntime,'read',lambda *a:(observation(10.),dict(now=10.,enabled=True,valid=True,drive=True)))
  obs,ctx=runtime.read({})
  assert obs is not None and not ctx['actuate']
  runtime.prepare.active=True
  state[0]=next_mode
  monkeypatch.setattr(SignalAssistRuntime,'read',lambda *a:(observation(10.),dict(now=10.1,enabled=True,valid=True,drive=True)))
  obs,ctx=runtime.read({})
  assert obs is None and ctx['actuate'] and not runtime.prepare.active


def test_menu_default_and_registration():
  # This branch uses a Qt settings panel rather than carrot-wip's JSON catalog.
  qt = (REPO/'selfdrive/ui/qt/offroad/settings.cc').read_text()
  assert '"SignalAssistMode"' in qt
  ui = (REPO/'selfdrive/ui/carrot.cc').read_text()
  assert '"내비/콤마"' in ui
  assert '(assist_mode == 3 || assist_mode == 4) && plan_valid' in ui
  assert 'const int action = assist_mode != 4 && plan_valid' in ui
  assert 'plan.getTrafficState()' in ui  # Control state remains the fallback.
  assert 'plan.getSignalFusionPreferredColor()' in ui  # Inner ring prefers valid NAV recognition.
  assert 'nav_priority ? int(plan.getSignalFusionPreferredColor()) : int(plan.getTrafficState())' in ui
  assert 'plan.getSignalFusionApplied()' in ui
  assert 'plan.getSignalFusionDistanceM()' in ui
  assert '7:3 / ' in ui
  assert 'distance <= 50' not in ui  # Missing or >50 m must display as NAV eligible.
  assert '거리미상' in ui
  navi_source = (REPO/'selfdrive/carrot/navi_signal_assist.py').read_text()
  # Safe driving (안심주행) takes exactly the route-guidance path in modes 3 and 4.
  assert "(mode == 'guidance' and active is True) or (mode == 'safe_driving' and active is False)" in navi_source
  assert 'or not _live_navigation(status)):' in navi_source
  assert 'reference_only = mode == 4 or (mode == 3 and not enabled)' in navi_source
  assert 'safe_driving = (' not in navi_source
  carrot_source = (REPO/'selfdrive/carrot/carrot_functions.py').read_text()
  assert 'nav_reference_only = bool(' in carrot_source
  assert 'if assist_mode in (3, 4):' in carrot_source
  assert 'if self.mode4_signal_vote.eligible and traffic_control_allowed and not suspended:' in carrot_source
  planner_source = (REPO/'selfdrive/controls/lib/longitudinal_planner.py').read_text()
  assert 'longitudinalPlan.signalFusionApplied = fusion_active' in planner_source
  assert 'longitudinalPlan.signalFusionDistanceM' in planner_source
  assert 'return mode >= 1 && mode <= 3;' in ui  # No camera tracking in mode 4.
  assert '3·4번 공통: 정상적으로 확인된 당근내비 신호' in qt
  assert '내비 70%:콤마 30%' in qt
  assert '인식 우선순위에는 50m 제한이 없고' in qt
  assert '실제 감속·출발 제어는 별도 안전조건' in qt
  assert '안심주행 여부 및 기존 신호감지 제어 설정과 관계없이' in qt
  assert '3.6~20km/h' not in qt
  assert '(assist_mode == 3 || assist_mode == 4)' in ui
  assert 'if (assist_mode == 3 && action >= 1 && action <= 3)' in ui
  assert 'if (assist_mode == 3 || assist_mode == 4) {' in ui
  assert '), 0, 4, 1));' in qt
  assert '{"SignalAssistMode", {PERSISTENT, INT, "0"}}' in (REPO/'common/params_keys.h').read_text()


def test_mode_four_disables_every_auxiliary_transport_even_if_legacy_flags_exist(monkeypatch):
  # Legacy shadow files must not reactivate any control/display camera helper.
  from openpilot.selfdrive.carrot.signal_assist_runtime import requested
  from openpilot.selfdrive.modeld.signal_color_shadow import requested as observer
  from openpilot.selfdrive.modeld.signal_tracking_shadow import tracking_requested
  from openpilot.selfdrive.carrot.signal_display import display_requested
  monkeypatch.setattr(policy, 'signal_mode', lambda:4)
  for name in ('enabled', 'tracking_enabled', 'display_enabled',
               'start_guard_enabled', 'stop_prepare_enabled', 'assist_enabled'):
    assert not requested(policy.DIRECTORY/name)
  assert not observer()
  assert not tracking_requested()
  assert not display_requested()



def test_mode_four_does_not_enable_moving_deceleration(monkeypatch):
  from openpilot.selfdrive.carrot.signal_assist_runtime import SignalAssistRuntime
  from openpilot.selfdrive.carrot.signal_stop_prepare_runtime import SignalPrepareRuntime
  monkeypatch.setattr(policy, 'signal_mode', lambda:4)
  monkeypatch.setattr(SignalAssistRuntime, 'read',
                      lambda *args:(observation(10.), dict(now=10.,enabled=True,valid=True,drive=True)))
  runtime = SignalPrepareRuntime()
  _, ctx = runtime.read({})
  assert ctx['actuate'] is False
  assert runtime.mode == 4
