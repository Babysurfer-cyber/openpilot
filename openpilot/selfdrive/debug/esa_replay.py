#!/usr/bin/env python3
"""Emergency Stop Assist on a logged drive: virtual remote requests, decisions only. Nothing is published or sent.

usage: selfdrive/debug/esa_replay.py rlog.zst [rlog2.zst ...] [--pretend-clear] [--quiet]

The raw CAN of the log goes through the current EV6 CarInterface (old logs lack today's carState fields); the logged
modelV2, liveTracks, carControl, selfdriveState and carrotNavi go through esad.Adapter and core.EmergencyStop as they
would in the car. The remote is pressed whenever no request runs and openpilot drives on an expressway, so a logged
pedal press shows as a cancel, followed by the next request. Printed: every state change with time and distance, the
places that passed all shoulder checks (candidate), the zones passed and how long each reason held the entry.

--pretend-clear answers "nobody and no debris on the shoulder", which no EV6 sensor can. It exists to exercise the
entry on logged geometry and must never be read as a safe place.

Open loop: the logged car did not follow the request, so it neither slowed down nor changed lanes. A state after the
first difference (lane change asked, entry started) shows that the request was made, not how it would have ended.
The log's settings are used for its car interface only and are not printed. No position, road name or sign text is read.
"""
import argparse
from collections import Counter, defaultdict
from dataclasses import replace
import sys

from openpilot.common import params
from openpilot.selfdrive.carrot.esa.const import ACTIVE, State, Zone
from openpilot.selfdrive.carrot.esa.core import EmergencyStop
from openpilot.selfdrive.carrot.esa.esad import Adapter, DriverInput
from openpilot.selfdrive.carrot.esa.output import NEUTRAL
from openpilot.selfdrive.debug.atc_lane_change_replay import DictParams

SERVICES = ('modelV2', 'carState', 'carControl', 'selfdriveState', 'liveTracks', 'carrotNavi')
FINGERPRINT_EVENTS = 300


def read_events(path):
  """Events of an rlog in time order; a log cut off in the middle of a message (power loss) ends there."""
  import capnp
  import zstandard
  from openpilot.cereal import log
  with open(path, 'rb') as f:
    data = f.read()
  if data[:4] == b'\x28\xb5\x2f\xfd':
    data = zstandard.ZstdDecompressor().stream_reader(data).read()
  events = []
  try:
    for event in log.Event.read_multiple_bytes(data):
      events.append(event)
  except capnp.KjException:
    print(f'{path}: cut off after {len(events)} events', file=sys.stderr)
  return sorted(events, key=lambda e: e.logMonoTime)


class LoggedMaster(dict):
  """The latest message of each service, with the log's own clock."""
  def __init__(self):
    from openpilot.cereal import messaging
    super().__init__({s: getattr(messaging.new_message(s), s) for s in SERVICES})
    self.seen, self.valid = dict.fromkeys(SERVICES, False), dict.fromkeys(SERVICES, False)
    self.recv_time = dict.fromkeys(SERVICES, 0.0)
    self.alive = self.seen

  def put(self, service, value, now, valid=True):
    self[service], self.seen[service], self.valid[service], self.recv_time[service] = value, True, valid, now


class LogParams(DictParams):
  """The logged car's own settings, in memory: neither read from nor written to the settings of this device."""
  values: dict[str, bytes] = {}

  def get(self, key, *_args, **_kwargs):
    value = self.values.get(key)
    return None if value is None else value.decode(errors='replace')

  def put(self, key, value, *_args, **_kwargs):
    self.values[key] = str(int(value) if isinstance(value, bool) else value).encode()

  put_int = put_float = put_bool = put_nonblocking = put_bool_nonblocking = put_int_nonblocking = put_float_nonblocking = put


def car_interface(events):
  LogParams.values = {entry.key: bytes(entry.value) for e in events if e.which() == 'initData' for entry in e.initData.params.entries}
  params.Params = LogParams   # before the car code is imported
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.values import CAR
  can_events = [e for e in events if e.which() == 'can'][:FINGERPRINT_EVENTS]
  fingerprint = defaultdict(dict)
  for event in can_events:
    for c in event.can:
      if c.src < 128:
        fingerprint[c.src][c.address] = len(c.dat)
  buses = {bus: fingerprint.get(bus, {}) for bus in range(8)}
  LogParams().put('FingerPrints', buses)
  LogParams().put('ControlsReady', True)
  return CarInterface(CarInterface.get_params(CAR.KIA_EV6, buses, [], True, False, docs=False))


def observations(paths):
  """(time, Observation) at every modelV2 frame. The button is left False."""
  adapter, driver, sm, interface = Adapter(), DriverInput(), LoggedMaster(), None
  for path in paths:
    events = read_events(path)
    if interface is None:
      interface = car_interface(events)
    for event in events:
      which, now = event.which(), event.logMonoTime * 1e-9
      if which == 'can':
        state = interface.update([(event.logMonoTime, [(c.address, bytes(c.dat), c.src) for c in event.can])])
        sm.put('carState', state, now)
        driver.add(state)
      elif which in SERVICES and which != 'carState':
        sm.put(which, getattr(event, which), now, event.valid)
        if which == 'modelV2':
          yield now, adapter.observe(sm, driver, now=now, setting_on=True, button=False, restarted=False, entering=False)


class Replay:
  def __init__(self, pretend_clear=False):
    self.core, self.pretend_clear = EmergencyStop(), pretend_clear
    self.t0 = self.last = None
    self.x = 0.0
    self.requests = self.cancels = self.leaks = self.lane_asks = self.entries = 0
    self.states, self.holds, self.lane_holds, self.zones = Counter(), Counter(), Counter(), Counter()
    self.highway_m = self.request_m = 0.0
    self.transitions, self.candidates = [], []
    self.zone, self.road, self.asking = Zone.none, None, False

  def step(self, now, o):
    if self.t0 is None:
      self.t0 = self.last = now
    moved = max(o.v_ego, 0.0) * max(0.0, min(now - self.last, 0.5))
    self.x, self.last = self.x + moved, now
    core = self.core
    press = core.state not in ACTIVE and core.state != State.canceled and self.road is not None and not core.refusal(o, self.road)
    d = core.update(replace(o, button=press, verified_clear=self.pretend_clear), now)
    self.road = d.zones
    if d.applied != NEUTRAL:
      self.leaks += 1
    self.lane_asks += d.command.lane_change_right and not self.asking
    self.asking = d.command.lane_change_right
    if d.zones.highway:
      self.highway_m += moved
    if d.zones.active != self.zone:
      if d.zones.active != Zone.none:
        self.zones[d.zones.active.name] += 1
      self.zone = d.zones.active
    if d.transition:
      self.transitions.append((now - self.t0, self.x, d.transition, d.cancel.name if d.state == State.canceled else ''))
      self.requests += d.transition.split('>')[1].startswith('requested')
      self.cancels += d.state == State.canceled
      self.entries += d.state == State.entering
    if core.state in ACTIVE:
      self.request_m += moved
      self.states[d.state.name] += moved
      for reason in d.entry_holds:
        self.holds[reason] += moved
      for reason in d.lane_holds:
        self.lane_holds[reason] += moved
      if d.candidate:
        s = d.shoulder
        if not self.candidates or self.x - self.candidates[-1]['to'] > 5.0:
          self.candidates.append({'t': now - self.t0, 'from': self.x, 'to': self.x, 'min': s.width_min, 'std': o.road.edge_std,
                                  'speed': o.v_ego * 3.6})
        place = self.candidates[-1]
        place.update(to=self.x, min=min(place['min'], s.width_min), std=max(place['std'], o.road.edge_std))
    return d

  def report(self, out, verbose=True):
    def ranked(counter):
      return ', '.join(f'{k} {v:.0f} m' for k, v in counter.most_common()) or '-'
    if verbose:
      for t, x, transition, cancel in self.transitions:
        print(f'  t={t:7.1f}s x={x:8.0f}m {transition}{f" ({cancel})" if cancel else ""}', file=out)
    print(f'expressway {self.highway_m / 1000:.1f} km, requested over {self.request_m / 1000:.1f} km, ' +
          f'requests {self.requests}, cancelled {self.cancels}', file=out)
    print('zones: ' + (', '.join(f'{k} {v}' for k, v in self.zones.items()) or '-'), file=out)
    print('states: ' + ranked(self.states), file=out)
    print('entry held by: ' + ranked(self.holds), file=out)
    print('lane change held by: ' + ranked(self.lane_holds), file=out)
    for c in self.candidates:
      print(f"  candidate t={c['t']:.1f}s x={c['from']:.0f}m, {c['to'] - c['from']:.0f} m, min width {c['min']:.2f} m, " +
            f"edge std <= {c['std']:.2f}, at {c['speed']:.0f} km/h", file=out)
    print(f'lane changes asked {self.lane_asks}, entries started {self.entries}, control output leaks {self.leaks}', file=out)


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('rlog', nargs='+')
  parser.add_argument('--pretend-clear', action='store_true')
  parser.add_argument('--quiet', action='store_true', help='summary only')
  args = parser.parse_args()
  replay = Replay(args.pretend_clear)
  for now, observation in observations(args.rlog):
    replay.step(now, observation)
  replay.report(sys.stdout, not args.quiet)


if __name__ == '__main__':
  main()
