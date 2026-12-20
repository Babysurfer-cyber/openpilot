#!/usr/bin/env python3
"""Replay a drive through the mode 5 cruise logic of two code versions and compare the 4A3 camera holds.

usage: selfdrive/debug/auto_camera_hold_replay.py ROUTE-rlogs.zip | rlog.zst [...] [--old-ref 8549f22]
                                                  [--at 04:45 --at 06:25 --at 08:46] [--window 20] [--param K=V]

Each logged carState goes through VCruiseCarrot.update_v_cruise of the working tree ("new") and of cruise.py at
--old-ref ("old"), with the latest logged carControl, carrotMan, longitudinalPlan, radarState, ... and their receipt
times (log mono times stand in for time.monotonic). Settings come from initData.params (or --param); MyDrivingMode
follows longitudinalPlan.myDrivingMode when it is logged.

Printed, per 4A3 camera announcement (MapSource 2): the 4A3 limit, the HDA final target and the lowest ego speed,
the logged set speed (the code that drove), the old and new replayed set speeds, the new release (time, ego, set
speed before/after) and hold reasons, why the old release condition failed (frame counts per unmet condition), and
the driver's speed inputs. With --at, a once-per-second table around each time (mm:ss from the route start).

Limits, read the output with them in mind:
- Open loop: the logged vehicle speed followed the logged set speed and the logged HDA cap. After a replayed set
  speed change the real car could have driven differently, so what follows a difference is indicative only.
- carState fields a log predates decode as 0/False.
"""
import argparse
import bz2
import io
import math
import re
import subprocess
import sys
import types
import zipfile
from collections import Counter
from pathlib import Path

from openpilot.cereal import log

SERVICES = ('pandaStates', 'carControl', 'selfdriveState', 'onroadEvents', 'carrotMan', 'longitudinalPlan',
            'radarState', 'modelV2', 'drivingModelData', 'carrotNavi')
REPO = Path(__file__).resolve().parents[2]
CRUISE_PATH = "selfdrive/car/cruise.py"
KPH = 3.6


# ---------------------------------------------------------------- log input

def _decompress(data):
  if data[:4] == b'\x28\xb5\x2f\xfd':
    import zstandard
    return zstandard.ZstdDecompressor().stream_reader(io.BytesIO(data)).read()
  if data[:3] == b'BZh':
    return bz2.decompress(data)
  return data


def _segment_number(name):
  match = re.search(r'--(\d+)(?:/|$)', name)
  return int(match.group(1)) if match else 0


def segment_blobs(paths):
  """The rlog bytes of each segment in route order: an rlogs.zip of the fleet manager or rlog files."""
  for path in paths:
    path = Path(path)
    if zipfile.is_zipfile(path):
      with zipfile.ZipFile(path) as archive:
        names = [n for n in archive.namelist() if re.search(r'rlog(\.zst|\.bz2)?$', n)]
        for name in sorted(names, key=_segment_number):
          yield name, _decompress(archive.read(name))
    else:
      yield str(path), _decompress(path.read_bytes())


def route_events(paths):
  """Events of the used services, segment by segment and in log time order (no whole-route list in memory)."""
  wanted = set(SERVICES) | {'carState', 'initData'}
  for _, data in segment_blobs(paths):
    events = [e for e in log.Event.read_multiple_bytes(data) if e.which() in wanted]
    events.sort(key=lambda e: e.logMonoTime)
    yield from events


# ---------------------------------------------------------------- replay inputs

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

  def put_int_nonblocking(self, key, value):
    self.values[key] = str(value).encode()

  def put_bool_nonblocking(self, key, value):
    self.values[key] = b'1' if value else b'0'


class Clock:
  def __init__(self):
    self.now = 0.

  def monotonic(self):
    return self.now


class ReplaySubMaster:
  """The SubMaster view card has, fed from the log: latest message, receipt time, alive and valid."""

  def __init__(self, services=SERVICES):
    from openpilot.cereal.services import SERVICE_LIST
    self.services = services
    self.frequency = {s: SERVICE_LIST[s].frequency for s in services}
    self.data, self.seen, self.valid, self.recv_time = {}, {}, {}, {}
    for s in services:
      event = log.Event.new_message()
      try:
        self.data[s] = event.init(s)
      except Exception:
        self.data[s] = event.init(s, 0)
      self.seen[s], self.valid[s], self.recv_time[s] = False, True, 0.
    # On-demand services (frequency 0) are always alive, like SubMaster.
    self.alive = {s: self.frequency[s] <= 1e-5 for s in services}

  def __getitem__(self, s):
    return self.data[s]

  def receive(self, event, now):
    s = event.which()
    self.data[s] = getattr(event, s)
    self.seen[s], self.valid[s], self.recv_time[s] = True, event.valid, now

  def tick(self, now):
    for s, frequency in self.frequency.items():
      if frequency > 1e-5:
        self.alive[s] = self.seen[s] and (now - self.recv_time[s]) < 10. / frequency

  def all_checks(self, service_list=None):
    return all(self.alive[s] and self.valid[s] for s in (service_list or self.services))


class LogRecorder:
  def __init__(self):
    self.events = []

  def event(self, name, **fields):
    self.events.append(fields)

  def info(self, *_args, **_kwargs):
    pass

  warning = error = debug = info


def load_cruise(ref=None, name="cruise_replay"):
  """cruise.py of the working tree, or of a git revision, as its own module."""
  if ref is None:
    source = (REPO / CRUISE_PATH).read_text(encoding="utf-8")
  else:
    source = subprocess.check_output(["git", "-C", str(REPO), "show", f"{ref}:{CRUISE_PATH}"], text=True)
    # ms-xy1.0: the old revision uses the ms-xy layout (cereal at the repo root); this tree imports openpilot.cereal
    source = re.sub(r"^(\s*)from cereal(\.| import)", r"\1from openpilot.cereal\2", source, flags=re.M)
    source = re.sub(r"^(\s*)import cereal\.messaging as messaging", r"\1import openpilot.cereal.messaging as messaging", source, flags=re.M)
    source = source.replace("from openpilot.common.conversions import Conversions as CV", "from openpilot.common.constants import CV")
  module = types.ModuleType(name)
  module.__file__ = str(REPO / CRUISE_PATH)
  exec(compile(source, f"{ref or 'working tree'}:{CRUISE_PATH}", "exec"), module.__dict__)
  return module


def make_helper(module, car_params, clock, recorder):
  module.Params = DictParams
  module.time = types.SimpleNamespace(monotonic=clock.monotonic)
  if hasattr(module, "cloudlog"):
    module.cloudlog = recorder
  helper = module.VCruiseCarrot(car_params)
  helper._auto_mode_prompt = lambda _text: setattr(helper, "_auto_mode_notification_sent", True)
  helper._auto_mode_chime = lambda: setattr(helper, "_auto_mode_notification_sent", True)
  helper._auto_mode_off_chime = lambda: None
  return helper


# ---------------------------------------------------------------- diagnosis of the old release condition

def old_release_blockers(CS, CC, car_params, snapshot, factor, end_time):
  """Which conditions of the 8549f22 _hda_camera_decel_complete fail this frame (empty: it would pass)."""
  raw = float(CS.navSpeedLimit)
  out = []
  if snapshot is None:
    out.append("no fresh HDA carrotMan")
  if not car_params.openpilotLongitudinalControl or not CC.longActive:
    out.append("longActive")
  if not getattr(CS, "speedLimitDataValid", False):
    out.append("speedLimitDataValid")
  distance, mixed = float(getattr(CS, "navCameraDistance", 0.)), float(getattr(CS, "speedLimitDistance", 0.))
  if not distance > 0:
    out.append("navCameraDistance<=0 (no 4BE camera)")
  if not mixed > 0:
    out.append("speedLimitDistance<=0")
  if float(CS.speedLimit) != raw:
    out.append("speedLimit(4BE)!=4A3")
  if snapshot is not None:
    hda_limit, hda_distance, hda_desired = snapshot
    if hda_limit != raw:
      out.append("HDA limit!=4A3")
    if not hda_distance > 0:
      out.append("HDA distance<=0")
    if distance > 0 and mixed > 0 and abs(mixed - distance) > 1.:
      out.append("|speedLimitDistance-navCameraDistance|>1")
    if distance > 0 and abs(hda_distance - distance) > 10.:
      out.append("|HDA distance-navCameraDistance|>10")
    safe = raw * factor
    if max(distance, mixed, hda_distance) > safe / KPH * end_time:
      out.append("distance>safe distance")
    if hda_desired != int(safe):
      out.append("HDA desired!=final")
  if not 0 < CS.vEgo * KPH <= raw * factor + 1e-3:
    out.append("ego>final")
  return out


# ---------------------------------------------------------------- replay

def mmss(seconds):
  sign = "-" if seconds < 0 else ""
  seconds = abs(seconds)
  return f"{sign}{int(seconds // 60):02d}:{seconds % 60:04.1f}"


def parse_mmss(text):
  minutes, _, seconds = text.partition(":")
  return int(minutes) * 60 + float(seconds) if seconds else float(minutes)


def driver_speed_inputs(CS):
  names = []
  for b in CS.buttonEvents:
    kind = str(b.type)
    if not b.pressed and kind in ('accelCruise', 'decelCruise', 'gapAdjustCruise', 'lfaButton', 'cancel'):
      names.append(kind)
  return names


class Episode:
  def __init__(self, start):
    self.start, self.end = start, None
    self.limits, self.min_ego, self.min_ego_cluster = Counter(), math.inf, math.inf
    self.hda_targets = Counter()
    self.logged, self.old, self.new = [], [], []
    self.new_reasons, self.new_releases, self.old_done = [], [], None
    self.old_blockers, self.frames, self.inputs = Counter(), 0, []
    self.gas_frames = 0


def replay(paths, old_ref, overrides=None, at=(), window=20., out=sys.stdout):
  """old_ref None replays only the working tree; the old release condition is still diagnosed."""
  modules = {"new": load_cruise(None, "cruise_new")}
  if old_ref is not None:
    modules["old"] = load_cruise(old_ref, "cruise_old")
  from openpilot.selfdrive.carrot import route_congestion_cruise
  clock = Clock()
  # The shared route congestion module reads time.monotonic too: log time for this replay only.
  saved_time = route_congestion_cruise.time
  route_congestion_cruise.time = types.SimpleNamespace(monotonic=clock.monotonic)
  try:
    episodes, rows = _replay(paths, modules, clock, overrides, at, window, out)
  finally:
    route_congestion_cruise.time = saved_time
  report(episodes, rows, old_ref, out)
  return episodes, rows


def _replay(paths, modules, clock, overrides, at, window, out=sys.stdout):
  from openpilot.cereal import car
  events = route_events(paths)
  params, sm, helpers, recorder = {}, ReplaySubMaster(), {}, LogRecorder()
  car_params, t0, episodes, episode, rows = None, None, [], None, []
  at = sorted(at)

  for event in events:
    which = event.which()
    now = event.logMonoTime * 1e-9
    if t0 is None:
      t0 = now
    if which == 'initData':
      params.update({entry.key: bytes(entry.value) for entry in event.initData.params.entries})
      continue
    if which != 'carState':
      sm.receive(event, now)
      continue

    if not helpers:
      params.update(overrides or {})
      DictParams.values = params
      car_params = car.CarParams.new_message(brand='hyundai', openpilotLongitudinalControl=True, pcmCruise=False)
      if params.get('CarParamsPersistent'):
        try:
          with car.CarParams.from_bytes(params['CarParamsPersistent']) as cp:
            car_params = cp.as_builder()
        except Exception:
          print("CarParamsPersistent unreadable: openpilot longitudinal, no PCM cruise assumed", file=out)
      helpers = {k: make_helper(m, car_params, clock, recorder if k == "new" else LogRecorder()) for k, m in modules.items()}
      for helper in helpers.values():
        logged = float(event.carState.vCruise)
        if 0 < logged < 250:
          helper.v_cruise_kph = helper.v_cruise_cluster_kph = logged

    clock.now = now
    sm.tick(now)
    if sm.seen['longitudinalPlan'] and sm['longitudinalPlan'].myDrivingMode:
      DictParams.values['MyDrivingMode'] = str(sm['longitudinalPlan'].myDrivingMode).encode()
    CS = event.carState
    is_metric = DictParams().get_bool("IsMetric") if "IsMetric" in params else True
    before = len(recorder.events)
    for helper in helpers.values():
      helper.update_v_cruise(CS, sm, is_metric)
    new, old = helpers["new"], helpers.get("old")
    t = now - t0
    CC = sm['carControl']

    camera = CS.mapSource == 2 and CS.navDataValid
    if camera and episode is None:
      episode = Episode(t)
      episodes.append(episode)
    if episode is not None:
      episode.frames += 1
      episode.limits[float(CS.navSpeedLimit)] += 1
      ego = CS.vEgo * KPH
      episode.min_ego = min(episode.min_ego, ego)
      episode.min_ego_cluster = min(episode.min_ego_cluster, CS.vEgoCluster * KPH)
      snapshot = new._hda_camera_snapshot
      if snapshot is not None:
        episode.hda_targets[round(snapshot[0] * new.autoNaviSpeedSafetyFactor, 1)] += 1
      episode.logged.append(float(CS.vCruise))
      if old is not None:
        episode.old.append(float(old.v_cruise_kph))
      episode.new.append(float(new.v_cruise_kph))
      episode.gas_frames += bool(CS.gasPressed)
      reason = getattr(new, "auto_camera_hold_reason", None)
      if reason and (not episode.new_reasons or episode.new_reasons[-1][1] != reason):
        episode.new_reasons.append((t, reason))
      for fields in recorder.events[before:]:
        if fields.get("released"):
          episode.new_releases.append((t, fields))
      old_done = old is not None and old.auto_camera_prepass_done
      if old_done and episode.old_done is None:
        episode.old_done = t
      if CS.mapSource == 2 and not old_done:
        blockers = old_release_blockers(CS, CC, car_params, snapshot, new.autoNaviSpeedSafetyFactor,
                                        new.autoNaviSpeedCtrlEnd)
        episode.old_blockers.update(blockers if blockers else ["(would pass)"])
      for name in driver_speed_inputs(CS):
        episode.inputs.append((t, name))
      if CS.mapSource != 2 and CS.navDataValid:
        episode.end = t
        episode = None

    if any(abs(t - a) <= window for a in at) and (not rows or t - rows[-1]['t'] >= 1.):
      carrot = sm['carrotMan']
      rows.append(dict(
        t=t, map=CS.mapSource, nav=CS.navDataValid, limit=CS.navSpeedLimit, mixed=CS.speedLimit,
        mixed_valid=CS.speedLimitDataValid, cam=CS.navCameraDistance, dist=CS.speedLimitDistance,
        sect=("A" if CS.navSectionActive else "-") if CS.navSectionValid else "?",
        hda=f"{carrot.desiredSource}/{carrot.xSpdType}/{carrot.xSpdLimit}/{carrot.xSpdDist}/{carrot.desiredSpeed}",
        ego=CS.vEgo * KPH, clu=CS.vEgoCluster * KPH, gas=CS.gasPressed, long=CC.longActive,
        logged=CS.vCruise, old=old.v_cruise_kph if old is not None else math.nan, new=new.v_cruise_kph,
        reason=getattr(new, "auto_camera_hold_reason", None) or "-"))

  return episodes, rows


def _span(values):
  if not values:
    return "-"
  changes = [values[0]] + [b for a, b in zip(values, values[1:], strict=False) if b != a]
  return " -> ".join(f"{v:g}" for v in changes[:8]) + (" ..." if len(changes) > 8 else "")


HEADER = ("time", "map", "nav", "4A3", "4BE", "ok", "cam", "dist", "s", "HDA src/type/lim/dist/des", "ego", "clu",
          "gas", "long", "logged", "old", "new", "new hold")
WIDTHS = (7, 3, 3, 4, 3, 2, 5, 5, 1, 26, 5, 5, 3, 4, 6, 4, 5, 0)


def _row(r):
  return (mmss(r['t']), f"{r['map']}", f"{int(r['nav'])}", f"{r['limit']:.0f}", f"{r['mixed']:.0f}",
          f"{int(r['mixed_valid'])}", f"{r['cam']:.0f}", f"{r['dist']:.0f}", r['sect'], r['hda'], f"{r['ego']:.1f}",
          f"{r['clu']:.1f}", f"{int(r['gas'])}", f"{int(r['long'])}", f"{r['logged']:.0f}", f"{r['old']:.0f}",
          f"{r['new']:.0f}", r['reason'])


def _line(cells):
  return " ".join(cell.rjust(width) if width and i != 9 else cell.ljust(width)
                  for i, (cell, width) in enumerate(zip(cells, WIDTHS, strict=True)))


def _release(t, f):
  before, after = f['v_cruise_before_kph'], f['v_cruise_after_kph']
  return f"{mmss(t)} (ego {f['ego_kph']:.1f}, HDA {f['hda_target_kph']:.1f}, set {before:g} -> {after:g})"


def report(episodes, rows, old_ref, out):
  old_name = f"cruise.py @ {old_ref}" if old_ref is not None else "not replayed"
  print(f"4A3 camera announcements (MapSource 2): {len(episodes)}   old = {old_name}, new = working tree", file=out)
  for number, e in enumerate(episodes, 1):
    end = mmss(e.end) if e.end is not None else "end of log"
    limits = ", ".join(f"{k:g}" for k, _ in e.limits.most_common(3))
    targets = ", ".join(f"{k:g}" for k, _ in e.hda_targets.most_common(2)) or "none"
    ego = f"min ego {e.min_ego:.1f} (cluster {e.min_ego_cluster:.1f})"
    print(f"\nCamera {number}  {mmss(e.start)} - {end}  4A3 {limits} km/h  HDA final target {targets}  {ego}", file=out)
    print(f"  logged set  {_span(e.logged)}", file=out)
    old_release = mmss(e.old_done) if e.old_done is not None else "no"
    print(f"  old replay  {_span(e.old)}   released: {old_release}", file=out)
    new_release = ", ".join(_release(t, f) for t, f in e.new_releases) or "no"
    print(f"  new replay  {_span(e.new)}   released: {new_release}", file=out)
    print("  new hold    " + (" | ".join(f"{mmss(t)} {r}" for t, r in e.new_reasons[:8]) or "-"), file=out)
    blockers = ", ".join(f"{k} {v}" for k, v in e.old_blockers.most_common(6))
    print(f"  old unmet   {blockers or '-'}   (frames, of {e.frames})", file=out)
    inputs = ", ".join(f"{mmss(t)} {n}" for t, n in e.inputs) or "none"
    print(f"  driver      {inputs}   gas frames {e.gas_frames}", file=out)

  if rows:
    print("\n" + _line(HEADER), file=out)
    for r in rows:
      print(_line(_row(r)), file=out)


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("logs", nargs="+", help="ROUTE-rlogs.zip or rlog.zst files")
  parser.add_argument("--old-ref", default="8549f22",
                      help="git revision of the old cruise.py, 'none' to skip it (default: %(default)s)")
  parser.add_argument("--at", action="append", default=[], help="mm:ss from the route start to tabulate")
  parser.add_argument("--window", type=float, default=20., help="seconds before and after each --at")
  parser.add_argument("--param", action="append", default=[], help="override a param, KEY=VALUE")
  args = parser.parse_args()
  overrides = {k: v.encode() for k, _, v in (p.partition("=") for p in args.param)}
  old_ref = None if args.old_ref.lower() == "none" else args.old_ref
  replay(args.logs, old_ref, overrides, [parse_mmss(a) for a in args.at], args.window)


if __name__ == "__main__":
  main()
