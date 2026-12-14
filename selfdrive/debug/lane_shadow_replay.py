"""Offline, open-loop EV6 lane gate comparison. Pass consecutive rlogs from a single drive in order.

The model trajectories and inputs are recorded, while the gate, dropout and retry counters are
recomputed with today's DesireHelper. Message log times approximate the model process receipt times.
Start a separate invocation after a recording gap. No CAN publication or vehicle parameters are used.
"""
import argparse
import csv
import math
from pathlib import Path
from contextlib import contextmanager
import sys
import time
from types import SimpleNamespace

from openpilot.selfdrive.controls.lib import desire_helper
from openpilot.selfdrive.controls.lib.desire_lib.lane_shadow import LaneShadowObserver, projected_gate
from openpilot.selfdrive.debug.atc_lane_change_replay import (
  CAR_CONTROL_MAX_AGE_NS, CAR_STATE_MAX_AGE_NS, GPS_MAX_AGE_NS, GPS_SERVICES, RECEIPT_MAX_AGE_NS,
  DictParams, lane_change_prob, read_events,
)

LIMITS = {"carState": CAR_STATE_MAX_AGE_NS, "carControl": CAR_CONTROL_MAX_AGE_NS,
          "radarState": RECEIPT_MAX_AGE_NS, "carrotMan": RECEIPT_MAX_AGE_NS}
FIELDS = ("file ns eof old new total candidates left right confidence reason change crossed tracked nav atc side " +
          "gate detail drops held mode projected lamp fsm overtake cpu_us left_edge right_edge").split()


@contextmanager
def replay_inputs(clock):
  # Restore the caller's clock and parameter provider even on malformed data.
  saved = desire_helper.Params, desire_helper.time, DictParams.values
  try:
    desire_helper.Params, desire_helper.time, DictParams.values = DictParams, clock, {}
    yield
  finally:
    desire_helper.Params, desire_helper.time, DictParams.values = saved


def compare(paths, emit, *, verify=False):
  latest = {}
  observer = LaneShadowObserver()
  wall = math.nan
  helpers = []
  now = 0
  clock = SimpleNamespace(monotonic_ns=lambda: now, time=lambda: wall + now * 1e-9)

  def fresh(key):
    return key in latest and latest[key].valid and 0 <= now - latest[key].logMonoTime < LIMITS.get(key, GPS_MAX_AGE_NS)

  def decisions(dh):
    return (dh.desire, dh.lane_change_state, dh.lane_change_direction, dh.lane_change_blocked,
            dh.atc_lane_gate, dh.atc_lane_gate_drops, dh.atc_blinker, dh.auto_overtake_state, dh.desireLog)

  with replay_inputs(clock):
    for path in paths:
      events = sorted((e for e in read_events(path) if e.which() in (*LIMITS, *GPS_SERVICES, "modelV2", "initData")), key=lambda e: e.logMonoTime)
      for event in events:
        name = event.which()
        if name == "initData":
          init = event.initData
          DictParams.values = {kv.key: bytes(kv.value) for kv in init.params.entries}
          wall = (init.wallTimeNanos - event.logMonoTime) * 1e-9 if init.wallTimeNanos else math.nan
          continue
        if name != "modelV2":
          latest[name] = event
          continue
        if not all(k in latest for k in LIMITS):
          continue
        if now and not 0 < event.logMonoTime - now < 1_000_000_000:
          raise ValueError("Model discontinuity. Replay consecutive segments separately.")
        now = event.logMonoTime
        if not helpers:
          helpers = [desire_helper.DesireHelper() for _ in range(2 if verify else 1)]
        md = event.modelV2
        cs, nav = latest["carState"].carState, latest["carrotMan"].carrotMan
        gps_name = next((key for key in GPS_SERVICES if key in latest), None)
        gps = getattr(latest[gps_name], gps_name) if gps_name else None
        car_ok, nav_ok = fresh("carState"), fresh("carrotMan")
        for dh in helpers:
          dh.update(cs, md, latest["carControl"].carControl.latActive, lane_change_prob(md), nav, latest["radarState"].radarState,
                    overtake_inputs_valid=all(fresh(k) for k in LIMITS), bsd_car_state_fresh=car_ok,
                    radar_state_fresh=fresh("radarState"), carrot_man_fresh=nav_ok, gps_location=gps,
                    gps_fresh=fresh(gps_name), now_unix_s=clock.time())
        dh = helpers[-1]
        start = time.thread_time_ns()
        r = observer.observe(md, cs, nav, dh, fresh=car_ok and event.valid, nav_fresh=nav_ok, emit=emit)
        us = (time.thread_time_ns() - start) / 1000
        if verify and decisions(helpers[0]) != decisions(dh):
          raise AssertionError(f"Unexpected decision change at {now}")
        yield (Path(path).name, now, md.timestampEof, dh.lane_context.physical_lane, r.physical, r.total,
               "/".join(map(str, r.possible)), r.left.source, r.right.source, r.confidence, r.reason, int(r.layout_changing),
               r.crossing, r.tracked,
               "stale" if not nav_ok else "stock" if nav.vehicleNaviAtcActive else "carrot" if nav.atcType not in ("", "none") else "idle",
               nav.atcType, dh.atc_gate_dropout.side,
               dh.atc_lane_gate[0] or ("open" if dh.atc_gate_dropout.side else ""), dh.atc_lane_gate[1], dh.atc_lane_gate_drops,
               int(dh.atc_gate_dropout.holding), dh.atcLaneCountGate, projected_gate(r, dh, nav_ok), dh.atc_blinker,
               str(dh.lane_change_state), dh.auto_overtake_state, round(us, 1), *r.outermost)


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlogs", type=Path, nargs="+")
  parser.add_argument("--verify", action="store_true", help="Check decisions against a second helper without the observer")
  args = parser.parse_args()
  writer = csv.writer(sys.stdout)
  writer.writerow(FIELDS)
  writer.writerows(compare(args.rlogs, lambda *a, **kw: None, verify=args.verify))
