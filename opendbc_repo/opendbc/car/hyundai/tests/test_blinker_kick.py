"""CanfdBlinkerKick (blinker_kick.py): SPAS frames, lever CRC, the parking ECU handshake paths, driver priority,
the parked test and the two hold modes, driven by a small simulated bus."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.hyundai import blinker_kick as bk
from opendbc.car.hyundai.blinker_kick import (APRK, APRK_RESPONSE, LEFT, LEVER, OFF, RIGHT, SPAS1, SPAS2, BlinkerKick,
                                              SignalHold, kick_compatible, lever_crc, lever_direction, spas_frame)
from opendbc.car.hyundai.values import HyundaiSafetyFlags

GearShifter = structs.CarState.GearShifter
DT = 0.01


class FakeParams:
  def __init__(self, **values):
    self.values = {bk.KICK_PARAM: 1, bk.MODE_PARAM: bk.MODE_AUTO, bk.HOLD_PARAM: bk.HOLD_CONTINUOUS, bk.TEST_PARAM: 0}
    self.values.update(values)

  def get_int(self, key):
    return int(self.values.get(key, 0))

  def put_int_nonblocking(self, key, value):
    self.values[key] = int(value)

  def put_nonblocking(self, key, value):
    self.values[key] = value

  def get(self, key):
    value = self.values.get(key)
    return None if value is None else str(value)


def make_cp(kick=True, param=1 | 16, flags=0):
  CP = structs.CarParams.new_message()
  CP.flags = flags
  cfg = structs.CarParams.SafetyConfig.new_message()
  cfg.safetyModel = structs.CarParams.SafetyModel.hyundaiCanfd
  cfg.safetyParam = param | (int(HyundaiSafetyFlags.CANFD_BLINKER_KICK) if kick else 0)
  CP.safetyConfigs = [cfg]
  return CP


def lever_frame(direction=0, counter=0):
  data = bytearray(8)
  data[1] = counter & 0x0F
  if direction & 1:
    data[3] |= 0x40
  if direction & 2:
    data[4] |= 0x01
  data[0] = lever_crc(data[1:])
  return bytes(data)


class LegacyProfileTestKick(BlinkerKick):
  """Exercise the retained alternative paths without exposing them through production Params."""

  def _refresh(self, now: float):
    previous = self.settings_at
    super()._refresh(now)
    if self.settings_at != previous:
      self.mode = self.params.get_int(bk.MODE_PARAM)
      self.hold_mode = self.params.get_int(bk.HOLD_PARAM)
      self.spas2_only = self.params.get_int(bk.SPAS2_ONLY_PARAM) == 1


class Sim:
  """ECAN 1 / ACAN 0 (stock HDA2 harness, 2022 EV6 HDA2) unless told otherwise."""
  def __init__(self, ecan=1, acan=0, kick=True, fixed_profile=False, **params):
    self.params = FakeParams(**params)
    kick_cls = BlinkerKick if fixed_profile else LegacyProfileTestKick
    self.kick = kick_cls(make_cp(kick), ecan, acan, self.params)
    self.ecan, self.acan = ecan, acan
    self.t = 100.
    self.frame = 0
    self.stock_on = True
    self.stock_counter = 0
    self.lever = 0
    self.lever_valid = True
    self.replies: list[bytes] = []
    self.lamp_source = None   # callable(t) -> (left, right) or None for "lit while our SPAS says so"
    self.lit_side = OFF
    self.lit_until = 0.
    self.sent: list[list] = []
    self.out = structs.CarState.new_message()
    self.out.gearShifter = GearShifter.drive
    self.out.vEgo = 15.
    self.out.canValid = True
    self.CS = NS(out=self.out)

  def lamps(self):
    if self.lamp_source is not None:
      return self.lamp_source(self.t)
    lit = self.lit_side if self.t < self.lit_until else OFF
    phase_on = (self.t % 0.8) < 0.4
    return (lit == LEFT and phase_on, lit == RIGHT and phase_on)

  def step(self, request=OFF, engaged=True, stopped=False, lamp_valid=True, driver_request=False):
    frames = []
    if self.frame % 2 == 0:
      if self.stock_on:
        self.stock_counter = (self.stock_counter + 1) % 256
        for address in (SPAS1, SPAS2):
          frames.append((address, spas_frame(address, self.stock_counter, OFF, self.ecan).dat, self.ecan))
      if self.lever_valid:
        frames.append((LEVER, lever_frame(self.lever, self.frame // 2), self.ecan))
    for reply in self.replies:
      frames.append((APRK_RESPONSE, reply, self.ecan))
    self.replies = []
    self.kick.observe([(int(self.t * 1e9), frames)])
    left, right = self.lamps()
    self.out.leftBlinker, self.out.rightBlinker = left, right
    out = self.kick.update(int(self.t * 1e9), self.frame, self.CS, request, engaged, stopped, (left, right, lamp_valid),
                           driver_request=driver_request)
    for f in out:
      if f.address == SPAS2 and f.dat[16] >> 5 in (LEFT, RIGHT):
        self.lit_side, self.lit_until = f.dat[16] >> 5, self.t + 0.5
    self.sent.append(out)
    self.frame += 1
    self.t += DT
    return out

  def run(self, seconds, **kw):
    out = []
    for _ in range(round(seconds / DT)):
      out += self.step(**kw)
    return out


def uds(frames, payload=None):
  return [f for f in frames if f.address == APRK and (payload is None or f.dat == payload)]


def spas(frames, address=SPAS2):
  return [f for f in frames if f.address == address]


def directions(frames):
  return [f.dat[16] >> 5 for f in spas(frames)]


# ---------------------------------------------------------------- frames and helpers

@pytest.mark.parametrize("bus", (0, 1))
def test_spas_frame_matches_the_dbc_packer(bus):
  packer = CANPacker("hyundai_canfd_generated")
  for counter in (0, 1, 77, 255):
    assert packer.make_can_msg("SPAS1", bus, {"COUNTER": counter})[1] == spas_frame(SPAS1, counter, LEFT, bus).dat
    for direction in (OFF, LEFT, RIGHT):
      msg = packer.make_can_msg("SPAS2", bus, {"COUNTER": counter, "BLINKER_CONTROL": direction})
      assert msg[1] == spas_frame(SPAS2, counter, direction, bus).dat


def test_lever_direction():
  assert [lever_direction(lever_frame(d)) for d in range(4)] == [0, 1, 2, 3]
  bad = bytearray(lever_frame(1))
  bad[0] ^= 0xFF
  assert lever_direction(bytes(bad)) is None
  assert lever_direction(lever_frame(1)[:7]) is None
  assert lever_crc(bytes(7)) == 0x65


def test_kick_compatible():
  good = {1: {SPAS1: 24, SPAS2: 32, LEVER: 8}, 0: {}}
  assert kick_compatible(good, 1)
  assert not kick_compatible(good, 0)
  assert not kick_compatible({1: {SPAS1: 24, SPAS2: 32}}, 1)               # no lever message
  assert not kick_compatible({1: {SPAS1: 24, SPAS2: 24, LEVER: 8}}, 1)     # wrong SPAS2 length
  assert not kick_compatible({1: {SPAS1: 24, SPAS2: 32, LEVER: 24}}, 1)    # EV4-style 0x3C1
  assert not kick_compatible({5: {SPAS1: 24, SPAS2: 32, LEVER: 8}}, 5)     # multi-panda offset
  assert not kick_compatible(None, 0)


def test_kick_unavailable_says_why():
  good = {1: {SPAS1: 24, SPAS2: 32, LEVER: 8}, 0: {}}
  assert bk.kick_unavailable(good, 1, 1) == ""
  assert bk.kick_unavailable(good, 0, 0) == "not_seen(0x165/24,0x16A/32,0x3C1/8)@ECAN0"
  assert bk.kick_unavailable({1: {SPAS1: 24, SPAS2: 24, LEVER: 8}}, 1, 1) == "not_seen(0x16A/32(len 24))@ECAN1"
  assert bk.kick_unavailable(good, 1, 0) == "bus(ECAN=1,panda=0)"
  assert bk.kick_unavailable({5: {SPAS1: 24, SPAS2: 32, LEVER: 8}}, 5, 1) == "bus(ECAN=5,panda=1)"
  assert bk.kick_unavailable(None, 1, 1) == "not_seen(0x165/24,0x16A/32,0x3C1/8)@ECAN1"


def test_nothing_without_the_panda_flag():
  s = Sim(kick=False)
  assert not s.kick.configured
  assert s.run(2., request=LEFT) == []
  assert s.params.values[bk.STATUS_PARAM].startswith("unavailable:")   # says why, sends nothing


# ---------------------------------------------------------------- the parking ECU handshake

def test_ev6_hda2_refuses_communication_control_then_piggyback():
  # 2022 EV6 HDA2: 10 03 -> 50 03, 28 83 01 -> 7F 28 22, the stock SPAS stream keeps running
  s = Sim()
  s.run(0.5)  # stock stream and lever admitted
  out = s.step(request=LEFT)
  assert uds(out, bk.UDS_EXTENDED) and {f.src for f in uds(out)} == {1, 0}
  s.replies.append(bytes((0x02, 0x50, 0x03, 0, 0, 0, 0, 0)))
  out = s.step(request=LEFT) + s.step(request=LEFT)
  assert uds(out, bk.UDS_COM_DISABLE)
  s.replies.append(bytes((0x03, 0x7F, 0x28, 0x22, 0, 0, 0, 0)))
  out = s.step(request=LEFT) + s.step(request=LEFT)
  assert uds(out, bk.UDS_DEFAULT), "the session is handed back at once"
  assert s.kick.aprk_path == "piggyback(refused)"
  out = s.run(1., request=LEFT)
  assert set(directions(out)) == {LEFT} and len(spas(out)) >= 99
  assert all(f.src == 1 for f in spas(out) + spas(out, SPAS1))
  assert not uds(out, bk.UDS_PRESENT), "no session is held while piggybacking"
  assert s.params.values[bk.STATUS_PARAM].startswith("active:left")
  # request ends: no more SPAS, nothing more to give back
  out = s.run(0.5, request=OFF)
  assert spas(out) == [] and uds(out) == []
  assert s.kick.ended == "request_ended"


def test_first_piggyback_frame_continues_the_stock_counter():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  out = s.step(request=RIGHT)
  assert uds(out) == []
  assert spas(out)[0].dat[2] == (s.stock_counter + 1) % 256
  assert directions(out) == [RIGHT]


def test_no_reply_falls_back_to_piggyback():
  s = Sim()
  s.run(0.5)
  out = s.run(bk.REPLY_FRAMES * DT - DT, request=LEFT)
  assert spas(out) == []
  out = s.run(0.2, request=LEFT)
  assert s.kick.aprk_path == "piggyback(no_reply)" and set(directions(out)) == {LEFT}
  assert {f.src for f in uds(out, bk.UDS_DEFAULT)} == {s.ecan, s.acan}
  assert s.kick.aprk_buses == ()
  assert not uds(s.run(2., request=LEFT), bk.UDS_PRESENT), "unanswered sessions must not be kept alive"


def test_silenced_ecu_gets_our_stream_and_tester_present():
  s = Sim()
  s.run(0.5)
  s.step(request=LEFT)
  s.replies.append(bytes((0x02, 0x50, 0x03, 0, 0, 0, 0, 0)))
  s.step(request=LEFT)
  s.stock_on = False  # the ECU confirms 28 03 01, then its stock stream stops
  s.replies.append(bytes((0x02, 0x68, 0x03, 0, 0, 0, 0, 0)))
  out = s.run(2.5, request=LEFT)
  assert s.kick.aprk_path == "silenced"
  assert set(directions(out)) == {LEFT}
  assert len(uds(out, bk.UDS_PRESENT)) >= 2 * 2  # once a second on both buses
  out = s.step(request=OFF) + s.step(request=OFF)
  assert uds(out, bk.UDS_DEFAULT) and spas(out) == []


def test_silenced_ecu_coming_back_switches_to_piggyback():
  s = Sim()
  s.run(0.5)
  s.step(request=LEFT)
  s.replies.append(bytes((0x02, 0x50, 0x03, 0, 0, 0, 0, 0)))
  s.step(request=LEFT)
  s.stock_on = False
  s.replies.append(bytes((0x02, 0x68, 0x03, 0, 0, 0, 0, 0)))
  s.run(0.5, request=LEFT)
  assert s.kick.aprk_path == "silenced"
  s.stock_on = True
  out = s.run(0.1, request=LEFT)
  assert s.kick.aprk_path == "piggyback(ecu_back)" and uds(out, bk.UDS_DEFAULT)


def test_ack_only_mode_never_piggybacks():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_ACK_ONLY})
  s.run(0.5)
  s.step(request=LEFT)
  s.replies.append(bytes((0x02, 0x50, 0x03, 0, 0, 0, 0, 0)))
  s.step(request=LEFT)
  s.replies.append(bytes((0x03, 0x7F, 0x28, 0x22, 0, 0, 0, 0)))
  out = s.run(1., request=LEFT)
  assert spas(out) == [] and uds(out, bk.UDS_DEFAULT)
  assert s.kick.ended == "aprk_failed"
  assert s.run(1., request=LEFT) == [], "a failed request is not retried until the request drops"


def _start_communication_control(s):
  s.run(0.5)
  s.step(request=LEFT)
  s.replies.append(bytes((0x02, 0x50, 0x03, 0, 0, 0, 0, 0)))
  frames = s.step(request=LEFT)
  assert {f.src for f in uds(frames, bk.UDS_COM_DISABLE)} == {s.ecan, s.acan}
  assert bk.UDS_COM_DISABLE == bytes((0x03, 0x28, 0x03, 0x01, 0, 0, 0, 0))
  assert s.kick.aprk == bk.APRK_WAIT_QUIET


def test_stock_loss_before_communication_control_returns_the_session():
  s = Sim()
  s.run(0.5)
  s.step(request=LEFT)
  s.stock_on = False
  assert spas(s.run(0.15, request=LEFT)) == []
  s.replies.append(bytes((0x02, 0x50, 0x03, 0, 0, 0, 0, 0)))
  frames = s.step(request=LEFT)
  assert not uds(frames, bk.UDS_COM_DISABLE) and not spas(frames)
  assert {f.src for f in uds(frames, bk.UDS_DEFAULT)} == {s.ecan, s.acan}
  assert s.kick.ended == "stock_lost" and not s.kick.side


def test_extended_session_ack_accepts_server_timing_parameters():
  s = Sim()
  s.run(0.5)
  s.step(request=LEFT)
  s.replies.append(bytes((0x06, 0x50, 0x03, 0x00, 0x32, 0x01, 0xF4, 0x00)))
  assert uds(s.step(request=LEFT), bk.UDS_COM_DISABLE)


def test_late_extended_session_ack_is_not_used_for_communication_control():
  s = Sim()
  s.run(0.5)
  s.step(request=LEFT)
  s.t += 0.5  # a scheduling gap must not turn an expired session response into approval
  s.replies.append(bytes((0x06, 0x50, 0x03, 0x00, 0x32, 0x01, 0xF4, 0x00)))
  assert not uds(s.step(request=LEFT), bk.UDS_COM_DISABLE)
  assert s.kick.ack_at == -float("inf")


def test_stock_silence_without_communication_ack_never_sends_direct():
  s = Sim()
  _start_communication_control(s)
  s.stock_on = False
  frames = s.run(0.6, request=LEFT)
  assert spas(frames) == [] and not s.kick.aprk_acked
  assert {f.src for f in uds(frames, bk.UDS_DEFAULT)} == {s.ecan, s.acan}
  assert s.kick.ended == "stock_lost"
  assert not uds(frames, bk.UDS_PRESENT)


@pytest.mark.parametrize("reply,bus", [
  (bytes((0x02, 0x68, 0x03, 0, 0, 0, 0, 0)), 0),  # other ECU bus cannot authorize the ECAN stock sender
  (bytes((0x03, 0x68, 0x03, 0, 0, 0, 0, 0)), 1),  # wrong ISO-TP length
  (bytes((0x02, 0x68, 0x83, 0, 0, 0, 0, 0)), 1),  # wrong control type
  (bytes((0x02, 0x68, 0x03)), 1),                   # incomplete CAN frame
])
def test_unrelated_or_malformed_communication_ack_cannot_authorize_direct(reply, bus):
  s = Sim()
  _start_communication_control(s)
  s.kick.observe([(int(s.t * 1e9), [(APRK_RESPONSE, reply, bus)])])
  s.stock_on = False
  frames = s.run(0.6, request=LEFT)
  assert spas(frames) == [] and not s.kick.aprk_acked
  assert s.kick.com_ack_at == -float("inf")


def test_positive_communication_ack_requires_the_stock_ecu_to_go_quiet():
  s = Sim()
  _start_communication_control(s)
  s.replies.append(bytes((0x02, 0x68, 0x03, 0, 0, 0, 0, 0)))
  frames = s.run(0.6, request=LEFT)
  assert not s.kick.aprk_acked and s.kick.aprk_path == "piggyback(refused)"
  assert uds(frames, bk.UDS_DEFAULT)
  assert set(directions(frames)) == {LEFT}, "a still-running stock stream only permits piggyback"
  assert not uds(s.run(1.1, request=LEFT), bk.UDS_PRESENT)


def test_negative_communication_reply_wins_over_positive_and_silence():
  s = Sim()
  _start_communication_control(s)
  s.stock_on = False
  s.run(0.1, request=LEFT)  # silence alone has not authorized a direct stream
  s.replies.extend([bytes((0x02, 0x68, 0x03, 0, 0, 0, 0, 0)),
                    bytes((0x03, 0x7F, 0x28, 0x22, 0, 0, 0, 0))])
  frames = s.run(0.5, request=LEFT)
  assert spas(frames) == [] and not s.kick.aprk_acked
  assert uds(frames, bk.UDS_DEFAULT)


def test_late_communication_ack_cannot_revive_a_timed_out_request():
  s = Sim()
  _start_communication_control(s)
  s.stock_on = False
  s.run(0.5, request=LEFT)
  s.replies.append(bytes((0x02, 0x68, 0x03, 0, 0, 0, 0, 0)))
  assert spas(s.run(0.5, request=LEFT)) == []
  assert not s.kick.aprk_acked


def test_live_mode_change_returns_a_silenced_ecu_before_piggyback_only():
  s = Sim()
  _start_communication_control(s)
  s.stock_on = False
  s.replies.append(bytes((0x02, 0x68, 0x03, 0, 0, 0, 0, 0)))
  s.run(0.2, request=LEFT)
  assert s.kick.aprk_acked
  s.params.values[bk.MODE_PARAM] = bk.MODE_PIGGYBACK
  frames = s.run(0.6, request=LEFT)
  assert s.kick.ended == "mode_changed" and not s.kick.side
  assert {f.src for f in uds(frames, bk.UDS_DEFAULT)} == {s.ecan, s.acan}
  assert spas(s.run(1., request=LEFT)) == [], "the previous request is consumed after changing modes"


# ---------------------------------------------------------------- start conditions and driver priority

@pytest.mark.parametrize("change,status", [
  (lambda s: setattr(s, "stock_on", False), "waiting:no_stock_spas"),
  (lambda s: setattr(s, "lever_valid", False), "waiting:lever_invalid"),
])
def test_missing_inputs_block_the_start(change, status):
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  change(s)
  assert s.run(1., request=LEFT) == []
  assert s.params.values[bk.STATUS_PARAM] == status


@pytest.mark.parametrize("setup", [
  lambda s: setattr(s.out, "gearShifter", GearShifter.reverse),
  lambda s: setattr(s.out, "canValid", False),
  lambda s: setattr(s, "lever", 1),
])
def test_no_start_outside_drive_or_with_the_lever_moved(setup):
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  setup(s)
  assert spas(s.run(1., request=LEFT)) == []


def test_not_engaged_never_signals():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  assert s.run(1., request=LEFT, engaged=False) == []


def test_disabled_setting_never_signals():
  s = Sim(**{bk.KICK_PARAM: 0, bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  assert s.run(1., request=LEFT) == []
  assert s.params.values[bk.STATUS_PARAM] == "off"


def test_driver_lever_ends_the_request_and_consumes_it():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  assert spas(s.run(0.5, request=LEFT))
  s.lever = 2
  s.run(0.1, request=LEFT)
  assert s.kick.ended == "driver"
  s.lever = 0
  assert spas(s.run(1., request=LEFT)) == [], "the same ATC request is not restarted after a driver override"
  s.run(0.1, request=OFF)
  assert set(directions(s.run(0.5, request=LEFT))) == {LEFT}, "a new request starts again"


def test_hazard_or_opposite_lamp_ends_the_request():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  s.run(0.5, request=LEFT)
  s.lamp_source = lambda t: (False, True)
  s.run(0.1, request=LEFT)
  assert s.kick.ended == "opposite_lamp" and not s.kick.side


def test_wrong_side_lamp_already_on_blocks_the_start():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.lamp_source = lambda t: (True, True)
  s.run(0.5)
  assert spas(s.run(1., request=LEFT)) == []


# ---------------------------------------------------------------- Bluetooth remote (driver_request)

def test_remote_request_needs_no_engagement_but_keeps_the_other_conditions():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  assert set(directions(s.run(1., request=LEFT, engaged=False, driver_request=True))) == {LEFT}
  s.lever = 2
  s.run(0.1, request=LEFT, engaged=False, driver_request=True)
  assert s.kick.ended == "driver"

  for change in ({"lever_valid": False}, {"stock_on": False}, {"gear": GearShifter.reverse}, {"lever": 1}):
    s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
    s.out.gearShifter = change.pop("gear", GearShifter.drive)
    for key, value in change.items():
      setattr(s, key, value)
    s.run(0.5)
    assert spas(s.run(1., request=LEFT, engaged=False, driver_request=True)) == []


@pytest.mark.parametrize("stopped,wheel", [(True, 0.), (False, 90.)])
def test_remote_signal_is_not_kept_after_its_request(stopped, wheel):
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  s.out.vEgo = 0. if stopped else 5.
  s.out.steeringAngleDeg = wheel
  assert spas(s.run(1., request=LEFT, stopped=stopped, driver_request=True))
  s.run(0.05, request=OFF, stopped=stopped)
  assert s.kick.ended == "request_ended"
  assert spas(s.run(2., request=OFF, stopped=stopped)) == []


def test_remote_side_change_waits_for_the_first_lamp_to_go_dark():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  dark_at = s.t + 1.5  # carState's blinker: the left lamp is reported until 0.5 s after its last flash
  s.lamp_source = lambda t: (100.6 <= t < dark_at, False)
  s.run(1., request=LEFT)
  assert s.kick.side == LEFT
  assert directions(s.run(dark_at - s.t - 0.05, request=RIGHT, driver_request=True)) == []
  assert set(directions(s.run(1., request=RIGHT, driver_request=True))) == {RIGHT}


@pytest.mark.parametrize("remote,atc,enabled,expected", [
  (0, 0, True, (OFF, True, False)), (0, 1, True, (LEFT, True, False)), (2, 1, True, (RIGHT, True, True)),
  (1, 0, False, (LEFT, False, True)), (0, 2, False, (RIGHT, False, False)),
])
def test_carcontroller_gives_the_remote_priority_over_atc(remote, atc, enabled, expected, monkeypatch):
  from opendbc.car.hyundai import carcontroller
  calls = []

  def update(_now, _frame, _cs, request, engaged, _stopped, _lamps, driver_request=False):
    calls.append((request, engaged, driver_request))
    return []
  monkeypatch.setattr(carcontroller, "read_blinker_feedback", lambda *_: (False, False, True, None))
  controller = NS(blinker_kick=NS(configured=True, update=update), frame=0)
  cs = NS(out=NS(vEgo=20.), MD=NS(meta=NS(remoteBlinker=remote, atcBlinker=atc)), MD_valid=True)
  carcontroller.CarController._update_blinker_kick(controller, NS(enabled=enabled, latActive=enabled), cs, 0)
  cs.MD_valid = False  # a stopped model requests nothing
  carcontroller.CarController._update_blinker_kick(controller, NS(enabled=enabled, latActive=enabled), cs, 0)
  assert calls == [expected, (OFF, enabled, False)]


# ---------------------------------------------------------------- SignalHold

def test_signal_hold_keeps_the_lamp_while_stopped_after_the_request_drops():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  s.out.vEgo = 0.
  s.run(0.5, request=LEFT, stopped=True)
  out = s.run(2., request=OFF, stopped=True)
  assert set(directions(out)) == {LEFT} and len(spas(out)) == 200
  s.out.vEgo = 5.
  out = s.run(0.5, request=OFF, stopped=False)
  assert s.kick.ended == "request_ended" and len(spas(out)) <= 1


def test_signal_hold_follows_a_still_turned_wheel():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  s.run(0.5, request=RIGHT)
  s.out.steeringAngleDeg = -90.
  assert set(directions(s.run(1., request=OFF))) == {RIGHT}
  s.out.steeringAngleDeg = 0.
  s.run(0.1, request=OFF)
  assert not s.kick.side


def test_signal_hold_never_starts_a_lamp():
  hold = SignalHold()
  assert hold.update(0., OFF, OFF, True, 90., False) == OFF
  assert hold.update(1., LEFT, OFF, True, 0., False) == LEFT
  assert hold.update(2., OFF, LEFT, True, 0., False) == OFF, "seed window passed"
  assert hold.update(3., LEFT, LEFT, False, 0., False) == LEFT
  assert hold.update(3.1, OFF, LEFT, False, 90., False) == LEFT
  assert hold.update(3.2, OFF, LEFT, False, 90., True) == OFF, "the driver ends it"


@pytest.mark.parametrize("stopped,wheel", [(True, 0.), (False, 90.)])
def test_signal_hold_cannot_seed_an_unlit_request_during_handshake(stopped, wheel):
  s = Sim()
  s.run(0.5)
  s.out.steeringAngleDeg = wheel
  s.lamp_source = lambda t: (False, False)
  initial = s.step(request=LEFT, stopped=stopped)
  assert uds(initial, bk.UDS_EXTENDED) and not spas(initial) and not s.kick.lamp_confirmed
  frames = s.run(1., request=OFF, stopped=stopped)
  assert spas(frames) == [] and not s.kick.side
  assert s.kick.signal_hold.held is None
  assert uds(frames, bk.UDS_DEFAULT)


def test_signal_hold_accepts_first_real_lamp_on_the_cancel_frame():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  s.lamp_source = lambda t: (False, False)
  s.step(request=LEFT)
  assert not s.kick.lamp_confirmed
  s.lamp_source = lambda t: (True, False)
  frames = s.step(request=OFF, stopped=True)
  assert directions(frames) == [LEFT]
  assert s.kick.lamp_confirmed and s.kick.signal_hold.held is not None


def test_signal_hold_keeps_confirmed_lamp_through_a_normal_dark_phase():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  # An already-lit lamp cannot start a request, so admit it before reporting ON.
  s.lamp_source = lambda t: (False, False)
  s.step(request=LEFT)
  s.lamp_source = lambda t: (True, False)
  s.step(request=LEFT)
  assert s.kick.lamp_confirmed
  s.lamp_source = lambda t: (False, False)
  assert directions(s.step(request=OFF, stopped=True)) == [LEFT]
  assert s.kick.signal_hold.held is not None


def test_cancelled_hold_does_not_restart_after_a_can_health_retry():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  s.run(0.9, request=LEFT)
  assert s.kick.lamp_confirmed
  s.run(0.1, request=OFF, stopped=True)
  assert s.kick.signal_hold.held is not None
  s.out.canValid = False
  s.step(request=OFF, stopped=True)
  assert s.kick.ended == "can_invalid" and s.kick.signal_hold.held is None
  s.out.canValid = True
  s.lamp_source = lambda t: (False, False)
  assert spas(s.run(2., request=OFF, stopped=True)) == []
  assert not s.kick.side


# ---------------------------------------------------------------- hold modes

class Ev6Flasher:
  """2022 EV6 HDA2 body controller as logged in a parked test: while SPAS asks, the lamp flashes 0.35 s on / 0.35 s
  off; a kick into a lamp dark for a whole period lights it at once, and one kick gives one flash.
  `latency`/`min_period`: a kick lights the lamp `latency` after its first frame and may start a flash `min_period`
  after the last one (rlog_33: 20..46 ms; whether the car waits out a whole period is not known)."""
  ON, PERIOD = 0.35, 0.70

  def __init__(self, sim, side=LEFT, latency=0., min_period=PERIOD):
    self.sim, self.side = sim, side
    self.latency, self.min_period = latency, min_period
    self.asked_at: float | None = None
    self.start: float | None = None
    self.on_edges: list[float] = []

  def __call__(self, t):
    s = self.sim
    asked = bool(s.sent) and self.side in directions(s.sent[-1])
    if not asked:
      self.asked_at = None
    elif self.asked_at is None:
      self.asked_at = t
    asked = asked and t - self.asked_at >= self.latency - 1e-6
    if asked and (self.start is None or t - self.start >= self.min_period - 1e-6):
      self.start = t
      self.on_edges.append(t)
    on = self.start is not None and t - self.start < self.ON
    return (on and self.side == LEFT, on and self.side == RIGHT)

  def periods(self):
    return [round(b - a, 3) for a, b in zip(self.on_edges, self.on_edges[1:], strict=False)]


def test_continuous_mode_sends_every_frame():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK, bk.HOLD_PARAM: bk.HOLD_CONTINUOUS})
  lamp = Ev6Flasher(s)
  s.lamp_source = lamp
  s.run(0.5)
  out = s.run(2., request=LEFT)
  assert len(spas(out)) == 200 and set(directions(out)) == {LEFT}
  assert all(abs(p - bk.LAMP_PERIOD) <= 0.015 for p in lamp.periods()), lamp.periods()


@pytest.mark.parametrize("latency,min_period", [(0., Ev6Flasher.PERIOD), (0.035, 0.5), (0.046, Ev6Flasher.PERIOD)])
def test_per_flash_mode_kicks_every_flash_on_the_stock_rhythm(latency, min_period):
  # 00000d91 / rlog_33, P at a standstill: one kick gives one flash. Every flash is kicked, timed so the lamp keeps the
  # stock 0.70 s period from the second flash on, with short kicks only (continuous SPAS made the MDPS / APRK react).
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK, bk.HOLD_PARAM: bk.HOLD_PER_FLASH})
  lamp = Ev6Flasher(s, latency=latency, min_period=min_period)
  s.lamp_source = lamp
  s.run(0.5)
  out = s.run(5., request=LEFT)
  periods = lamp.periods()
  assert len(lamp.on_edges) >= 7, periods
  # the kick leads the 0.70 s period by the measured latency (10 ms frames, one frame of feedback lag)
  rhythm = max(min_period, bk.RHYTHM_KICK + latency)
  assert all(bk.LAMP_PERIOD - 0.03 <= p <= rhythm + 0.025 for p in periods), periods
  assert s.kick.kick_count == len(lamp.on_edges)
  assert len(spas(out)) < 60, "short kicks only, not the continuous 500"
  assert set(directions(out)) == {LEFT}


def test_per_flash_mode_sends_nothing_between_kicks():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK, bk.HOLD_PARAM: bk.HOLD_PER_FLASH})
  lamp = Ev6Flasher(s)
  s.lamp_source = lamp
  s.run(0.5)
  s.run(0.2, request=LEFT)
  assert len(lamp.on_edges) == 1 and not s.kick.kicking
  # lit, then quiet until the next flash is due
  assert spas(s.run(bk.RHYTHM_KICK - 0.2 - 0.02, request=LEFT)) == []
  kick = directions(s.run(0.05, request=LEFT))
  assert kick and set(kick) == {LEFT}


def test_per_flash_mode_keeps_kicking_without_lamp_feedback():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK, bk.HOLD_PARAM: bk.HOLD_PER_FLASH})
  s.run(0.5)
  out = s.run(2., request=LEFT, lamp_valid=False)
  assert len(spas(out)) == 200


# ---------------------------------------------------------------- SPAS2 only (CanfdBlinkerKickSpas2Only)

@pytest.mark.parametrize("spas2_only,spas1_frames", [(0, 200), (1, 0)])
def test_spas2_only_leaves_spas1_out(spas2_only, spas1_frames):
  # 2022 EV6 HDA2: the MDPS echoes the stock SPAS1 mode in 0xEA byte 5 and reacted to continuous SPAS1+SPAS2;
  # 1 sends the lamp command (SPAS2) alone, so a P test can tell whether our SPAS1 is what it reacts to
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK, bk.HOLD_PARAM: bk.HOLD_CONTINUOUS, bk.SPAS2_ONLY_PARAM: spas2_only})
  s.lamp_source = Ev6Flasher(s)
  s.run(0.5)
  out = s.run(2., request=LEFT)
  assert len(spas(out, SPAS1)) == spas1_frames
  assert len(spas(out)) == 200 and set(directions(out)) == {LEFT}


def test_spas2_only_per_flash_kicks_send_no_spas1():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK, bk.HOLD_PARAM: bk.HOLD_PER_FLASH, bk.SPAS2_ONLY_PARAM: 1})
  lamp = Ev6Flasher(s)
  s.lamp_source = lamp
  s.run(0.5)
  out = s.run(3., request=LEFT)
  assert spas(out, SPAS1) == [] and 0 < len(spas(out)) < 60
  assert len(lamp.on_edges) >= 4


def test_spas2_only_also_behind_a_silenced_ecu():
  s = Sim(**{bk.SPAS2_ONLY_PARAM: 1})
  s.run(0.5)
  s.step(request=LEFT)
  s.replies.append(bytes((0x02, 0x50, 0x03, 0, 0, 0, 0, 0)))
  s.step(request=LEFT)
  s.stock_on = False
  s.replies.append(bytes((0x02, 0x68, 0x03, 0, 0, 0, 0, 0)))
  out = s.run(1., request=LEFT)
  assert s.kick.aprk_path == "silenced"
  assert spas(out, SPAS1) == [] and set(directions(out)) == {LEFT}


def test_spas2_only_is_latched_for_the_whole_request():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK, bk.SPAS2_ONLY_PARAM: 0})
  s.lamp_source = Ev6Flasher(s)
  s.run(0.5)
  s.run(0.5, request=LEFT)
  s.params.values[bk.SPAS2_ONLY_PARAM] = 1
  out = s.run(1., request=LEFT)
  assert len(spas(out, SPAS1)) == 100, "the running request keeps the shape it started with"
  s.run(0.5, request=OFF)
  s.lamp_source = Ev6Flasher(s, side=RIGHT)
  out = s.run(1., request=RIGHT)
  assert spas(out, SPAS1) == [] and set(directions(out)) == {RIGHT}


@pytest.mark.parametrize("spas2_only,name", [(0, "1+2"), (1, "2only")])
def test_parked_test_result_names_the_frames_it_sent(spas2_only, name):
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK, bk.SPAS2_ONLY_PARAM: spas2_only})
  parked(s)
  s.run(1.)
  start_test(s)
  out = s.run(bk.TEST_LENGTH, engaged=False)
  assert len(spas(out, SPAS1)) == (0 if spas2_only else len(spas(out)))
  status = s.params.values[bk.STATUS_PARAM]
  assert f"hold=0 spas={name}" in status, status


# ---------------------------------------------------------------- stationary test (P or D)

def parked(s, gear=GearShifter.park):
  s.out.gearShifter = gear
  s.out.vEgo = 0.
  s.out.standstill = True


def start_test(s, setting=1):
  s.params.values[bk.TEST_PARAM] = setting
  for _ in range(60):  # the setting is read every SETTINGS_PERIOD
    s.step(engaged=False)
    if s.kick.testing:
      return


@pytest.mark.parametrize("setting,side", [(1, LEFT), (2, RIGHT)])
def test_parked_test_lights_the_lamp_for_five_seconds(setting, side):
  s = Sim()
  parked(s)
  s.run(1.)
  s.params.values[bk.TEST_PARAM] = setting
  for _ in range(60):  # the setting is read every SETTINGS_PERIOD
    s.step(engaged=False)
    if s.kick.testing:
      break
  assert s.kick.testing and s.kick.side == side
  assert s.params.values[bk.TEST_PARAM] == 0, "one press, one test"
  s.replies.append(bytes((0x02, 0x50, 0x03, 0, 0, 0, 0, 0)))
  s.step(engaged=False)
  s.replies.append(bytes((0x03, 0x7F, 0x28, 0x22, 0, 0, 0, 0)))
  out = s.run(bk.TEST_LENGTH, engaged=False)
  assert set(directions(out)) == {side}
  assert not s.kick.testing and s.kick.ended == "test_done"
  status = s.params.values[bk.STATUS_PARAM]
  assert f"test_done:{bk.SIDE_NAME[side]} gear=P" in status and "lamp=ON" in status and "path=piggyback(refused)" in status
  assert "reply=7F 28 22" in status and "last_end" not in status and "vmax" not in status
  assert spas(s.run(1., engaged=False)) == []


@pytest.mark.parametrize("setup,reason", [
  (lambda s: None, "moving"),                                             # D at 54 km/h
  (lambda s: parked(s, GearShifter.reverse), "gear"),
  (lambda s: parked(s, GearShifter.neutral), "gear"),
  (lambda s: (parked(s, GearShifter.drive), setattr(s.out.cruiseState, "enabled", True)), "cruise_on"),
  (lambda s: (parked(s, GearShifter.drive), setattr(s.out, "vEgo", 0.3)), "moving"),
])
def test_test_refused_unless_stopped_in_p_or_d_with_cruise_off(setup, reason):
  s = Sim()
  setup(s)
  s.run(1.)
  s.params.values[bk.TEST_PARAM] = 1
  out = s.run(0.5 + bk.TEST_WAIT + 0.1, engaged=False)
  assert out == [] and not s.kick.side
  assert s.params.values[bk.TEST_PARAM] == 0
  assert f"test_refused:{reason}" in s.params.values[bk.STATUS_PARAM]


@pytest.mark.parametrize("setting,side", [(1, LEFT), (2, RIGHT)])
def test_d_gear_test_lights_the_lamp_and_survives_pulling_away(setting, side):
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  parked(s, GearShifter.drive)
  s.run(1.)
  start_test(s, setting)
  assert s.kick.testing and s.kick.side == side and s.kick.test_gear == "D"
  out = s.run(2., engaged=False)
  # the driver pulls away during the test: it keeps going to its end
  s.out.standstill = False
  s.out.vEgo = 4.
  out += s.run(bk.TEST_LENGTH, engaged=False)
  assert set(directions(out)) == {side}
  assert not s.kick.testing and s.kick.ended == "test_done"
  status = s.params.values[bk.STATUS_PARAM]
  assert f"test_done:{bk.SIDE_NAME[side]} gear=D lamp=ON" in status and "vmax=14km/h" in status


@pytest.mark.parametrize("change,reason", [
  (lambda s: setattr(s.out, "gearShifter", GearShifter.park), "gear_changed"),
  (lambda s: setattr(s.out, "gearShifter", GearShifter.reverse), "gear_changed"),
  (lambda s: setattr(s.out.cruiseState, "enabled", True), "cruise_on"),
  (lambda s: setattr(s, "lever", 1), "driver"),
])
def test_d_gear_test_ends_on_gear_change_cruise_or_lever(change, reason):
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  parked(s, GearShifter.drive)
  s.run(1.)
  start_test(s)
  s.run(1., engaged=False)
  assert s.kick.testing
  change(s)
  s.run(0.1, engaged=False)
  assert not s.kick.side and s.kick.ended == reason
  assert f"test_stopped:{reason}:left gear=D" in s.params.values[bk.STATUS_PARAM]


def test_parked_test_waits_for_the_stock_stream():
  s = Sim()
  parked(s)
  s.stock_on = False
  s.run(0.5)
  s.params.values[bk.TEST_PARAM] = 2
  s.run(0.55, engaged=False)
  s.stock_on = True  # appears within TEST_WAIT
  s.run(0.5, engaged=False)
  assert s.kick.testing and s.kick.side == RIGHT


def test_parked_test_ends_when_the_car_leaves_park():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  parked(s)
  s.run(1.)
  s.params.values[bk.TEST_PARAM] = 1
  s.run(1., engaged=False)
  s.out.gearShifter = GearShifter.drive
  s.run(0.1, engaged=False)
  assert s.kick.ended == "gear_changed" and "test_stopped:gear_changed:left gear=P" in s.params.values[bk.STATUS_PARAM]


def test_a_test_value_left_from_before_startup_is_not_run():
  s = Sim(**{bk.TEST_PARAM: 1})
  parked(s)
  assert s.run(2., engaged=False) == []
  assert s.params.values[bk.TEST_PARAM] == 0
  assert "test_refused:stale" in s.params.values[bk.STATUS_PARAM]


def test_a_stalled_can_stream_ends_the_request():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  assert spas(s.run(0.5, request=LEFT))
  s.stock_on = s.lever_valid = False  # nothing arrives any more; the controller clock keeps going
  out = s.run(0.5, request=LEFT)
  assert s.kick.ended == "stock_lost" and not s.kick.side  # stock expires before the lever's 350 ms TTL
  assert len(spas(out)) < 40


def test_old_panda_firmware_rejecting_our_frames_is_reported():
  # Discord, old EV6: the P test did not light until the panda firmware was updated. Old firmware refuses
  # 0x16A/0x7B1 and pandad hands the frames back on bus + 0xC0: stop and say so instead of failing silently.
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  parked(s)
  s.run(1.)
  s.params.values[bk.TEST_PARAM] = 1
  for _ in range(60):
    out = s.step(engaged=False)
    if s.kick.testing:
      break
  assert s.kick.testing and spas(out)
  rejected = [(f.address, f.dat, f.src + bk.REJECTED_OFFSET) for f in out]
  s.kick.observe([(int(s.t * 1e9), rejected)])
  s.run(0.1, engaged=False)
  assert not s.kick.side and s.kick.ended == "panda_rejected"
  status = s.params.values[bk.STATUS_PARAM]
  assert status.startswith("error:panda_rejected") and "test_stopped:panda_rejected" in status
  # our own echoes (returned, bus + 0x80) are not rejections
  s2 = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s2.run(0.5)
  out = s2.run(0.2, request=LEFT)
  s2.kick.observe([(int(s2.t * 1e9), [(f.address, f.dat, f.src + 0x80) for f in out])])
  s2.run(0.2, request=LEFT)
  assert s2.kick.side == LEFT and not s2.kick.panda_rejected


@pytest.mark.parametrize("fingerprint,setting,expected", (
  # the flag was withheld at start: the fingerprint saved for this start says why
  ({1: {SPAS1: 24, SPAS2: 32}}, 1, "unavailable:not_seen(0x3C1/8)@ECAN1"),
  # everything was there: the setting was turned on after the car started
  ({1: {SPAS1: 24, SPAS2: 32, LEVER: 8}}, 1, "unavailable:restart_car"),
  (None, 1, "unavailable:not_seen(0x165/24,0x16A/32,0x3C1/8)@ECAN1"),
  ({1: {}}, 0, "off"),
))
def test_parked_test_without_the_flag_is_answered(fingerprint, setting, expected):
  from opendbc.car.hyundai.values import HyundaiFlags
  params = FakeParams(**{bk.KICK_PARAM: setting})
  if fingerprint is not None:
    params.values["FingerPrints"] = str(fingerprint)
  kick = BlinkerKick(make_cp(kick=False, flags=int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_HDA2)), 1, 0, params)
  CS = NS(out=structs.CarState.new_message())
  t = 100.
  for _ in range(100):
    assert kick.update(int(t * 1e9), 0, CS, OFF, False, False, (False, False, True)) == []
    t += DT
  assert params.values[bk.STATUS_PARAM] == expected
  # the menu value is answered and cleared instead of sitting there unread
  params.values[bk.TEST_PARAM] = 2
  for _ in range(100):
    kick.update(int(t * 1e9), 0, CS, OFF, False, False, (False, False, True))
    t += DT
  assert params.values[bk.TEST_PARAM] == 0
  refused = "test_refused:unavailable" if setting else "test_refused:disabled"
  assert params.values[bk.STATUS_PARAM] == f"{expected} | {refused}"


@pytest.mark.parametrize("mode", [bk.MODE_AUTO, bk.MODE_PIGGYBACK])
def test_piggyback_stops_when_only_stock_spas_is_lost(mode):
  s = Sim(**{bk.MODE_PARAM: mode})
  s.run(0.5)
  assert spas(s.run(0.6, request=LEFT))
  s.stock_on = False
  frames = s.run(0.5, request=LEFT)
  assert s.kick.ended == "stock_lost" and not s.kick.side
  assert len(spas(frames)) <= 10
  assert s.kick.driver_valid(s.t) and s.out.canValid
  assert not s.kick.stock.stock_fresh(s.t)
  assert spas(s.run(1., request=LEFT)) == []


def test_piggyback_counter_jump_alone_does_not_cancel_a_fresh_stream():
  s = Sim(**{bk.MODE_PARAM: bk.MODE_PIGGYBACK})
  s.run(0.5)
  s.run(0.1, request=LEFT)
  s.stock_counter = (s.stock_counter + 3) % 256
  frames = s.run(0.1, request=LEFT)
  assert not s.kick.stock.stock_ready(s.t) and s.kick.stock.stock_fresh(s.t)
  assert s.kick.side == LEFT and len(spas(frames)) == 10


@pytest.mark.parametrize("legacy_mode,legacy_hold,legacy_spas2", [(0, 1, 0), (2, 1, 0), (99, 99, 99), (1, 0, 1)])
def test_production_profile_ignores_legacy_params(legacy_mode, legacy_hold, legacy_spas2):
  s = Sim(fixed_profile=True, **{bk.MODE_PARAM: legacy_mode, bk.HOLD_PARAM: legacy_hold, bk.SPAS2_ONLY_PARAM: legacy_spas2})
  s.run(0.5)
  assert (s.kick.mode, s.kick.hold_mode, s.kick.spas2_only) == (bk.MODE_AUTO, bk.HOLD_CONTINUOUS, True)
  out = s.run(1., request=LEFT)
  assert uds(out) and spas(out) and not spas(out, SPAS1)
  s.params.values.update({bk.MODE_PARAM: 2, bk.HOLD_PARAM: 1, bk.SPAS2_ONLY_PARAM: 0})
  out = s.run(1., request=LEFT)
  assert (s.kick.mode, s.kick.hold_mode, s.kick.spas2_only) == (bk.MODE_AUTO, bk.HOLD_CONTINUOUS, True)
  assert len(spas(out)) == 100 and not spas(out, SPAS1)
  s.lever = 2
  assert not spas(s.run(0.2, request=LEFT))
  assert s.kick.ended == "driver"


def test_production_profile_keeps_enable_switch_off():
  s = Sim(fixed_profile=True, **{bk.KICK_PARAM: 0, bk.MODE_PARAM: 2, bk.SPAS2_ONLY_PARAM: 0})
  assert s.run(1., request=LEFT) == []
  assert s.params.values[bk.STATUS_PARAM] == "off"
