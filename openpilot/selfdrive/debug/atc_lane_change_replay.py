#!/usr/bin/env python3
"""Replay a drive's rlog through the current DesireHelper and compare its lane change decisions with the log.

usage: selfdrive/debug/atc_lane_change_replay.py rlog.zst [rlog2.zst ...] [--param LaneChangeBsd=1] [--all]

For each modelV2 frame the logged carState, carControl, carrotMan and radarState (the latest of each) go through
DesireHelper.update with the receipt freshness modeld would see (log mono times), and the result is compared with
the logged modelV2.meta (the code that drove). Printed: every lane change state / direction / ATC lamp change of
either side with its context (atcType, xDistToTurn, BSD, lamps, torque), then a summary of the ATC starts and of
the Gyeongbu bus-only lane schedule (bus_lane_schedule: frames per section and operation, counts only).
ATC intersection turns (atc_turn_tracker): every tracker event with its time (approach, turning, completed, guidance
end, request end, lamp off / still on after the request, relight blocked) and their counts. With the default
AtcTurnBlinkerOff=0 the completion is shadow only; --param AtcTurnBlinkerOff=1 replays the request ending at it.
The comma GNSS (gpsLocationExternal / gpsLocation) goes in as modeld would pass it, and the system clock of the
drive is rebuilt from the log's clocks/initData wall time (no wall time: the schedule sees an invalid clock).

Limits, read the output with them in mind:
- Open loop: the logged model reacted to the logged desire, not the replayed one. A replayed start that the log
  did not have uses the logged lane change probability, so what follows a different start is indicative only.
- Settings come from initData.params (or --param); a log from before a field existed decodes it as 0/False
  (e.g. carState.laneLineInfoValid, carrotMan.atcHoldReason).
"""
import argparse
import bz2
import inspect
import math
import sys
from collections import Counter

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
EXECUTING = (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
CAR_STATE_MAX_AGE_NS = int(0.1 * 1e9)  # side_state.car_state_receipt_fresh
RECEIPT_MAX_AGE_NS = int(10 * DT_MDL * 1e9)  # modeld._receipt_fresh for radarState / carrotMan
GPS_MAX_AGE_NS = int(1.5 * 1e9)              # bus_lane_schedule.GPS_MAX_AGE_S
GPS_SERVICES = ('gpsLocationExternal', 'gpsLocation')
CAR_CONTROL_MAX_AGE_NS = int(0.1 * 1e9)


def read_events(path):
  with open(path, 'rb') as f:
    data = f.read()
  if data[:4] == b'\x28\xb5\x2f\xfd':
    import zstandard
    data = zstandard.ZstdDecompressor().stream_reader(data).read()
  elif data[:3] == b'BZh':
    data = bz2.decompress(data)
  return list(log.Event.read_multiple_bytes(data))


class DictParams:
  values: dict[str, bytes] = {}

  def __init__(self, *_args, **_kwargs):
    pass

  def get(self, key, *_args, **_kwargs):
    return self.values.get(key)

  def get_int(self, key, *_args, **_kwargs):
    try:
      return int(float(self.values.get(key, b'0') or b'0'))
    except (TypeError, ValueError):
      return 0

  def get_float(self, key, *_args, **_kwargs):
    try:
      return float(self.values.get(key, b'0') or b'0')
    except (TypeError, ValueError):
      return 0.

  def get_bool(self, key, *_args, **_kwargs):
    return self.values.get(key, b'0') in (b'1', b'true', b'True')


def lane_change_prob(model):
  desire_state = list(model.meta.desireState)
  if len(desire_state) <= max(int(log.Desire.laneChangeLeft), int(log.Desire.laneChangeRight)):
    return 0.
  return desire_state[log.Desire.laneChangeLeft] + desire_state[log.Desire.laneChangeRight]


def as_int(value):
  return int(getattr(value, 'raw', value))  # a logged enum is a _DynamicEnum


def fresh(now_ns, received_ns, max_age_ns):
  return received_ns > 0 and 0 <= now_ns - received_ns < max_age_ns


def context(t0, now_ns, car_state, carrot_man):
  def sides(name):
    return ("L" if getattr(car_state, f"left{name}", False) else "-") + \
           ("R" if getattr(car_state, f"right{name}", False) else "-")
  parts = [
    f"t={(now_ns - t0) / 1e9:8.2f}s",
    f"atc='{carrot_man.atcType}'",
    f"dist={carrot_man.xDistToTurn}",
    f"hold={getattr(carrot_man, 'atcHoldReason', 0)}",
    f"bsd={sides('Blindspot')}",
    f"lamp={sides('BlinkerLampRaw')}",
    f"torque={car_state.steeringTorque:+.0f}{'P' if car_state.steeringPressed else ''}",
    f"v={car_state.vEgo * 3.6:.0f}km/h",
  ]
  return " ".join(parts)


def replay(paths, overrides, print_all=False, out=sys.stdout):
  from openpilot.selfdrive.controls.lib import desire_helper

  events = []
  for path in paths:
    events += read_events(path)
  events.sort(key=lambda e: e.logMonoTime)

  params = {}
  for event in events:
    if event.which() == 'initData':
      params.update({entry.key: bytes(entry.value) for entry in event.initData.params.entries})
  params.update(overrides)
  DictParams.values = params
  desire_helper.Params = DictParams
  helper = desire_helper.DesireHelper()
  # Only the freshness inputs this DesireHelper takes (an older one has fewer).
  accepted = set(inspect.signature(helper.update).parameters)

  latest = dict.fromkeys(('carState', 'carControl', 'carrotMan', 'radarState'), (None, 0))
  gps, gps_t = None, 0
  wall_offset_ns = None   # wall time - log mono time
  for event in events:
    which = event.which()
    if which == 'clocks' and event.clocks.wallTimeNanos > 0:
      wall_offset_ns = event.clocks.wallTimeNanos - event.logMonoTime
      break
    if which == 'initData' and event.initData.wallTimeNanos > 0 and wall_offset_ns is None:
      wall_offset_ns = event.initData.wallTimeNanos - event.logMonoTime
  t0 = events[0].logMonoTime if events else 0
  prev_replay = prev_logged = None
  stats = Counter()
  for event in events:
    which = event.which()
    if which in latest:
      latest[which] = (getattr(event, which), event.logMonoTime)
      continue
    if which in GPS_SERVICES:
      gps, gps_t = getattr(event, which), event.logMonoTime
      continue
    if which != 'modelV2' or any(msg is None for msg, _ in latest.values()):
      continue
    now = event.logMonoTime
    model = event.modelV2
    (car_state, cs_t), (car_control, cc_t) = latest['carState'], latest['carControl']
    (carrot_man, cm_t), (radar, rs_t) = latest['carrotMan'], latest['radarState']
    car_state_fresh = fresh(now, cs_t, CAR_STATE_MAX_AGE_NS)
    radar_fresh = fresh(now, rs_t, RECEIPT_MAX_AGE_NS)
    carrot_fresh = fresh(now, cm_t, RECEIPT_MAX_AGE_NS)
    inputs = {
      'overtake_inputs_valid': car_state_fresh and radar_fresh and carrot_fresh and fresh(now, cc_t, CAR_CONTROL_MAX_AGE_NS),
      'bsd_car_state_fresh': car_state_fresh,
      'radar_state_fresh': radar_fresh,
      'carrot_man_fresh': carrot_fresh,
      'gps_location': gps,
      'gps_fresh': gps is not None and fresh(now, gps_t, GPS_MAX_AGE_NS),
      'now_unix_s': (now + wall_offset_ns) * 1e-9 if wall_offset_ns is not None else math.nan,
    }
    helper.update(car_state, model, car_control.latActive, lane_change_prob(model), carrot_man, radar,
                  **{key: value for key, value in inputs.items() if key in accepted})

    replayed = (as_int(helper.lane_change_state), as_int(helper.lane_change_direction), int(helper.atc_blinker))
    logged = (as_int(model.meta.laneChangeState), as_int(model.meta.laneChangeDirection), int(model.meta.atcBlinker))
    if replayed != prev_replay or logged != prev_logged:
      differs = replayed != logged
      # every difference, and where one ends
      if print_all or differs or prev_replay is None or prev_replay != prev_logged:
        mark = ' <- differs' if differs else ''
        print(f"{context(t0, now, car_state, carrot_man)} | log state/dir/lamp={logged} replay={replayed}{mark}",
              f"| {helper.desireLog}", file=out)
    for name, (state, before) in (('log', (logged, prev_logged)), ('replay', (replayed, prev_replay))):
      if state[0] == LaneChangeState.laneChangeStarting and (before is None or before[0] != state[0]):
        stats[f'{name}_starts'] += 1
        atc = str(carrot_man.atcType).startswith(("fork", "atc"))
        if atc:
          stats[f'{name}_atc_starts'] += 1
          dist = float(carrot_man.xDistToTurn)
          if not math.isfinite(dist) or dist <= 0:
            stats[f'{name}_atc_starts_at_or_past_point'] += 1
          if not carrot_fresh:
            stats[f'{name}_atc_starts_on_stale_guidance'] += 1
          if car_state.leftBlindspot or car_state.rightBlindspot:
            stats[f'{name}_atc_starts_with_bsd'] += 1
    stats['frames'] += 1
    stats['frames_differ'] += replayed != logged
    schedule = getattr(helper, 'bus_lane_schedule', None)
    if schedule is not None:
      stats[f'bus_section_{schedule.section.section.name}'] += 1
      stats[f'bus_operation_{schedule.operation.name}'] += 1
      stats[f'bus_reason_{schedule.reason or "none"}'] += 1
      stats['bus_clock_verified'] += schedule.clock_ok
      stats['bus_gps_fresh'] += inputs['gps_fresh']
    tracker = getattr(helper, 'atc_turn_tracker', None)
    if tracker is not None:
      for entry in tracker.events:
        print(f"t={(now - t0) * 1e-9:8.2f} {entry} | v={car_state.vEgo * 3.6:.0f} steer={car_state.steeringAngleDeg:.0f}" +
              f" log_lamp={int(model.meta.atcBlinker)}", file=out)
        kind = entry.removeprefix("ATC turn: ").split(" ")[0]
        stats[f'turn_{kind}'] += 1
        for key in ("relight blocked", "not confirmed", "still on"):
          stats[f'turn_{key.replace(" ", "_")}'] += key in entry
    prev_replay, prev_logged = replayed, logged

  print("summary:", ", ".join(f"{k}={v}" for k, v in sorted(stats.items())), file=out)
  return stats


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('logs', nargs='+', help='rlog files (raw, .bz2 or .zst) of one drive, in any order')
  parser.add_argument('--param', action='append', default=[], help='override a setting, e.g. LaneChangeBsd=1')
  parser.add_argument('--all', action='store_true', help='print every change, not only the differences')
  args = parser.parse_args()
  overrides = {}
  for item in args.param:
    key, _, value = item.partition('=')
    overrides[key] = value.encode()
  replay(args.logs, overrides, args.all)


if __name__ == '__main__':
  main()
