"""The ATC lane change replay tool reads a log, applies its settings and compares the decisions with the log."""
import io

import zstandard

from openpilot.cereal import car, custom, log
from openpilot.selfdrive.debug import atc_lane_change_replay as replay_tool

LCS = log.LaneChangeState
LANES = (-5.4, -1.8, 1.8, 5.4)
EDGES = (-12., 12.)


def event(t_ns, which, msg):
  e = log.Event.new_message(logMonoTime=t_ns, valid=True)
  setattr(e, which, msg)
  return e


def model_frame(frame, logged_state=LCS.off, logged_direction=0):
  model = log.ModelDataV2.new_message(frameId=frame, timestampEof=frame * 50_000_000)
  model.init('laneLines', 4)
  model.init('roadEdges', 2)
  for line, y in zip(model.laneLines, LANES, strict=True):
    line.y = [y] * 33
  for edge, y in zip(model.roadEdges, EDGES, strict=True):
    edge.y = [y] * 33
  model.laneLineProbs = [.95] * 4
  model.orientationRate.z = [0.] * 33
  model.meta.desireState = [0.] * 8
  model.meta.laneChangeState = logged_state
  model.meta.laneChangeDirection = logged_direction
  return model


def drive_log(tmp_path, *, carrot_stops_at=None, logged_start_at=None, frames=200):
  """A fork right with the next lane open; the old code (the log) started at logged_start_at."""
  events = []
  init = log.InitData.new_message()
  entries = init.params.init('entries', 3)
  for entry, (key, value) in zip(entries, (('LaneChangeBsd', b'1'), ('LaneChangeNeedTorque', b'0'),
                                           ('LaneLineCheck', b'1')), strict=True):
    entry.key, entry.value = key, value
  events.append(event(1, 'initData', init))
  for frame in range(frames):
    t = 1_000_000_000 + frame * 50_000_000
    torque = logged_start_at is not None and frame >= logged_start_at
    events.append(event(t - 3_000_000, 'carState', car.CarState.new_message(
      vEgo=25., vEgoCluster=25., canValid=True, gearShifter='drive', rightBlinker=frame > 20,
      steeringPressed=torque, steeringTorque=-1. if torque else 0.)))
    events.append(event(t - 2_000_000, 'carControl', car.CarControl.new_message(latActive=True)))
    events.append(event(t - 2_000_000, 'radarState', log.RadarState.new_message()))
    if carrot_stops_at is None or frame < carrot_stops_at:
      events.append(event(t - 1_000_000, 'carrotMan', custom.CarrotMan.new_message(
        atcType='fork right' if frame > 20 else 'fork right prepare', xTurnInfo=4,
        xDistToTurn=int(300 - frame * 1.25), activeCarrot=2)))
    started = logged_start_at is not None and frame >= logged_start_at
    events.append(event(t, 'modelV2', model_frame(frame, LCS.laneChangeStarting if started else LCS.off,
                                                   2 if started else 0)))
  path = tmp_path / 'rlog.zst'
  path.write_bytes(zstandard.ZstdCompressor().compress(b''.join(e.to_bytes() for e in events)))
  return path


def test_replay_reads_settings_and_compares_with_the_log(tmp_path):
  out = io.StringIO()
  stats = replay_tool.replay([drive_log(tmp_path)], {}, out=out)
  assert replay_tool.DictParams.values['LaneChangeBsd'] == b'1'
  assert stats['frames'] == 200
  assert 'summary:' in out.getvalue()


def test_replay_flags_an_old_start_on_stale_guidance(tmp_path):
  # carrot_serv stopped at frame 40; the logged code still started at frame 100 on the frozen "fork right".
  out = io.StringIO()
  stats = replay_tool.replay([drive_log(tmp_path, carrot_stops_at=40, logged_start_at=100)], {}, out=out)
  assert stats['log_atc_starts'] == 1
  assert stats['log_atc_starts_on_stale_guidance'] == 1
  assert '<- differs' in out.getvalue()  # the current code does not follow it (selfdrive/controls/tests)


def test_replay_flags_an_old_start_past_the_point(tmp_path):
  # The fork point is at frame 240; the logged code started 20 m past it.
  out = io.StringIO()
  stats = replay_tool.replay([drive_log(tmp_path, logged_start_at=256, frames=280)], {}, out=out)
  assert stats['log_atc_starts_at_or_past_point'] == 1
  assert '<- differs' in out.getvalue()
