"""CanfdBlinkerKick panda side: APRK UDS / SPAS shape checks and the SPAS piggyback (safety_rx_tx_hook).

Ported from ajouatom bin9208/carrot-rust-dev test_hyundai_canfd_spas_piggyback.py. While the parking ECU's own
SPAS1/SPAS2 stream is on ECAN, panda holds our frame and sends it right behind the next stock frame instead of
queueing it at a random moment next to the stock one (same-id collision, bus-off). SPAS2 continues the stock counter.
"""
import pytest

from opendbc.car.structs import CarParams
from opendbc.car.hyundai.blinker_kick import SPAS, SPAS1, SPAS2, APRK, APRK_RESPONSE, LEFT, RIGHT, OFF, UDS_EXTENDED, UDS_COM_DISABLE, \
                                            UDS_DEFAULT, UDS_PRESENT, spas_frame
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

KICK = int(HyundaiSafetyFlags.CANFD_BLINKER_KICK)
EV, LONG, CAM, HDA2 = 1, 4, 8, 16
# (param, ECAN, ACAN): camera-SCC harness / HDA1 -> ECAN 0, stock HDA2 harness (2022 EV6 HDA2) -> ECAN 1
CARS = (
  (EV | HDA2 | KICK, 1, 0),
  (EV | LONG | HDA2 | KICK, 1, 0),
  (EV | LONG | CAM | HDA2 | KICK, 0, 1),
  (EV | KICK, 0, 1),
)


class Device:
  def __init__(self, param: int, ecan: int):
    self.s = libsafety_py.libsafety
    assert self.s.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, param) == 0
    self.s.init_tests()
    self.ecan = ecan
    self.t = 1_000_000
    self.s.set_timer(self.t)

  def advance(self, us: int):
    self.t = (self.t + us) & 0xFFFFFFFF
    self.s.set_timer(self.t)

  def send(self, addr: int, data: bytes, bus: int):
    pkt = libsafety_py.make_CANPacket(addr, bus, data)
    self.s.safety_tx_buffered_for_fwd = False
    allowed = bool(self.s.safety_tx_hook(pkt))
    return allowed, bool(self.s.safety_tx_buffered_for_fwd)

  def tx(self, addr: int, counter: int, direction: int = LEFT, bus: int | None = None):
    bus = self.ecan if bus is None else bus
    return self.send(addr, spas_frame(addr, counter, direction, bus).dat, bus)

  def stock(self, addr: int, counter: int, data: bytes | None = None):
    """a stock frame arrives on ECAN: what panda sends right behind it, or None"""
    data = spas_frame(addr, counter, OFF, self.ecan).dat if data is None else data
    return self.receive(addr, data, self.ecan)

  def receive(self, addr: int, data: bytes, bus: int):
    pkt = libsafety_py.make_CANPacket(addr, bus, data)
    self.s.safety_rx_hook(pkt)
    out = libsafety_py.ffi.new("CANPacket_t *")
    if not self.s.safety_rx_tx_hook(pkt, out):
      return None
    assert out[0].addr == addr and out[0].bus == self.ecan
    return bytes(out[0].data)[:SPAS[addr]]

  def reply(self, data: bytes, bus: int | None = None):
    return self.receive(APRK_RESPONSE, data, self.ecan if bus is None else bus)

  def request_silence(self, ack: bool = True):
    self.stock(SPAS1, 1)
    self.stock(SPAS2, 1)
    assert self.send(APRK, UDS_EXTENDED, self.ecan) == (True, False)
    assert self.send(APRK, UDS_COM_DISABLE, self.ecan) == (True, False)
    if ack:
      assert self.reply(bytes((2, 0x68, 3, 0, 0, 0, 0, 0))) is None


@pytest.mark.parametrize("param,ecan,acan", CARS)
class TestBlinkerKick:
  def test_uds_allowlist(self, param, ecan, acan):
    d = Device(param, ecan)
    for data in (UDS_EXTENDED, UDS_COM_DISABLE, UDS_DEFAULT, UDS_PRESENT):
      for bus in (ecan, acan):
        assert d.send(APRK, data, bus) == (True, False)
      assert not d.send(APRK, data, 2)[0]
    # anything else on 0x7B1: other services, extra bytes, other lengths
    for data in (bytes((0x02, 0x10, 0x02, 0, 0, 0, 0, 0)), bytes((0x03, 0x28, 0x83, 0x01, 0, 0, 0, 0)),
                 bytes((0x02, 0x11, 0x01, 0, 0, 0, 0, 0)), bytes((0x04, 0x31, 0x01, 0xFF, 0x00, 0, 0, 0)),
                 bytes((0x02, 0x10, 0x03, 0, 0, 0, 0, 1)), UDS_EXTENDED + bytes(8)):
      assert not d.send(APRK, data, ecan)[0], data.hex()

  def test_spas_shape(self, param, ecan, acan):
    d = Device(param, ecan)
    for direction in (OFF, LEFT, RIGHT):
      assert d.tx(SPAS1, 3, direction)[0]
      assert d.tx(SPAS2, 3, direction)[0]
    assert not d.tx(SPAS2, 3, LEFT, bus=acan)[0]  # SPAS only on ECAN
    for blink in (1, 2, 5, 6, 7):
      bad = bytearray(32)
      bad[16] = blink << 5
      assert not d.send(SPAS2, bytes(bad), ecan)[0], blink
    for i in range(3, 32):
      if i == 16:
        continue
      bad = bytearray(spas_frame(SPAS2, 3, LEFT, ecan).dat)
      bad[i] = 0x01
      assert not d.send(SPAS2, bytes(bad), ecan)[0], i
    bad = bytearray(spas_frame(SPAS2, 3, LEFT, ecan).dat)
    bad[16] |= 0x01
    assert not d.send(SPAS2, bytes(bad), ecan)[0]
    for i in range(3, 24):
      bad = bytearray(24)
      bad[i] = 0x10
      assert not d.send(SPAS1, bytes(bad), ecan)[0], i
    for addr, length in ((SPAS2, 24), (SPAS1, 32)):  # wrong length
      assert not d.send(addr, bytes(length), ecan)[0]

  def test_missing_stock_never_grants_direct_transmission(self, param, ecan, acan):
    d = Device(param, ecan)
    assert d.tx(SPAS2, 10) == (True, True)  # accepted but no wire transmission without a stock frame
    d.stock(SPAS2, 1)
    d.advance(150_000)  # a lost stream is not an acknowledged ECU disable
    assert d.tx(SPAS2, 11) == (True, True)
    assert d.stock(SPAS2, 2) == spas_frame(SPAS2, 3, LEFT, ecan).dat

  def test_direct_requires_actual_communication_control_ack(self, param, ecan, acan):
    d = Device(param, ecan)
    d.request_silence(ack=False)
    d.advance(150_000)
    assert d.tx(SPAS2, 10) == (True, True)
    # An extended-session reply is not confirmation of communication control.
    assert d.reply(bytes((6, 0x50, 3, 0, 50, 1, 244, 0))) is None
    assert d.tx(SPAS2, 10) == (True, True)
    assert d.reply(bytes((2, 0x68, 3, 0, 0, 0, 0, 0))) is None
    assert d.tx(SPAS1, 10) == (True, False)
    assert d.tx(SPAS2, 10) == (True, False)

  @pytest.mark.parametrize("stock_kind", ("valid", "bad_crc", "bad_length"))
  def test_both_raw_stock_streams_must_be_quiet(self, param, ecan, acan, stock_kind):
    d = Device(param, ecan)
    d.request_silence()
    d.advance(50_000)
    data = bytearray(spas_frame(SPAS1, 2, OFF, ecan).dat)
    if stock_kind == "bad_crc":
      data[0] ^= 1
    elif stock_kind == "bad_length":
      data = bytearray(8)
    d.stock(SPAS1, 2, bytes(data))
    d.advance(50_000)
    assert d.tx(SPAS1, 10) == (True, True)
    assert d.tx(SPAS2, 10) == (True, True)
    d.advance(50_000)
    assert d.tx(SPAS1, 11) == (True, False)
    assert d.tx(SPAS2, 11) == (True, False)

  @pytest.mark.parametrize("case", ("no_request", "wrong_request_bus", "wrong_reply_bus", "wrong_pci", "wrong_control", "wrong_length", "late"))
  def test_unmatched_or_malformed_ack_cannot_grant_direct(self, param, ecan, acan, case):
    d = Device(param, ecan)
    d.stock(SPAS1, 1)
    d.stock(SPAS2, 1)
    if case != "no_request":
      request_bus = acan if case == "wrong_request_bus" else ecan
      assert d.send(APRK, UDS_COM_DISABLE, request_bus) == (True, False)
    if case == "late":
      d.advance(400_000)
    ack = bytearray((2, 0x68, 3, 0, 0, 0, 0, 0))
    if case == "wrong_pci":
      ack[0] = 3
    elif case == "wrong_control":
      ack[2] = 2
    elif case == "wrong_length":
      ack = bytearray((2, 0x68, 3, 0))
    d.reply(bytes(ack), acan if case == "wrong_reply_bus" else ecan)
    d.advance(150_000)
    assert d.tx(SPAS2, 10) == (True, True)

  @pytest.mark.parametrize("missing", (SPAS1, SPAS2, "stale"))
  def test_pre_disable_valid_stock_is_required(self, param, ecan, acan, missing):
    d = Device(param, ecan)
    for addr in (SPAS1, SPAS2):
      if addr != missing:
        d.stock(addr, 1)
    if missing == "stale":
      d.advance(100_000)
    assert d.send(APRK, UDS_COM_DISABLE, ecan) == (True, False)
    d.reply(bytes((2, 0x68, 3, 0, 0, 0, 0, 0)))
    d.advance(150_000)
    assert d.tx(SPAS2, 10) == (True, True)

  @pytest.mark.parametrize("reset", ("default", "new_session", "negative", "new_session_reply"))
  def test_session_end_or_rejection_revokes_direct(self, param, ecan, acan, reset):
    d = Device(param, ecan)
    d.request_silence()
    d.advance(150_000)
    assert d.tx(SPAS2, 10) == (True, False)
    if reset in ("default", "new_session"):
      data = UDS_DEFAULT if reset == "default" else UDS_EXTENDED
      assert d.send(APRK, data, ecan) == (True, False)
    else:
      data = bytes((3, 0x7F, 0x28, 0x22, 0, 0, 0, 0)) if reset == "negative" else bytes((6, 0x50, 1, 0, 50, 1, 244, 0))
      d.reply(data)
    # A delayed reply to the old request cannot reopen the permission.
    d.reply(bytes((2, 0x68, 3, 0, 0, 0, 0, 0)))
    assert d.tx(SPAS2, 11) == (True, True)

  @pytest.mark.parametrize("bad_stock", (False, True))
  def test_stock_return_permanently_revokes_direct_session(self, param, ecan, acan, bad_stock):
    d = Device(param, ecan)
    d.request_silence()
    d.advance(150_000)
    assert d.tx(SPAS2, 10) == (True, False)
    data = bytearray(spas_frame(SPAS2, 2, OFF, ecan).dat)
    if bad_stock:
      data[0] ^= 1
    assert d.stock(SPAS2, 2, bytes(data)) is None
    d.advance(150_000)
    # Quiet again is not a new authorization; it stays piggyback-only.
    assert d.tx(SPAS2, 11) == (True, True)

  def test_direct_lease_needs_timely_same_bus_tester_present(self, param, ecan, acan):
    d = Device(param, ecan)
    d.request_silence()
    d.advance(150_000)
    assert d.tx(SPAS2, 10) == (True, False)
    d.advance(1_000_000)
    assert d.send(APRK, UDS_PRESENT, ecan) == (True, False)
    d.advance(1_000_000)
    assert d.tx(SPAS2, 11) == (True, False)
    d.advance(1_000_000)  # two seconds after the last tester present
    assert d.tx(SPAS2, 12) == (True, True)
    assert d.send(APRK, UDS_PRESENT, ecan) == (True, False)
    assert d.tx(SPAS2, 13) == (True, True)  # a late keepalive cannot revive an expired session

  def test_other_bus_tester_present_cannot_renew_direct(self, param, ecan, acan):
    d = Device(param, ecan)
    d.request_silence()
    d.advance(1_000_000)
    assert d.tx(SPAS2, 10) == (True, False)
    assert d.send(APRK, UDS_PRESENT, acan) == (True, False)
    d.advance(1_000_000)
    assert d.tx(SPAS2, 11) == (True, True)

  def test_positive_ack_timeout_and_timer_wrap(self, param, ecan, acan):
    d = Device(param, ecan)
    d.t = 0xFFFF0000
    d.s.set_timer(d.t)
    d.request_silence(ack=False)
    d.advance(399_999)  # wrap uint32 timer, still within the ACK window
    d.reply(bytes((2, 0x68, 3, 0, 0, 0, 0, 0)))
    assert d.tx(SPAS2, 10) == (True, False)
    d.advance(2_000_000)
    assert d.tx(SPAS2, 11) == (True, True)

  def test_held_and_sent_right_behind_the_next_stock_frame(self, param, ecan, acan):
    d = Device(param, ecan)
    d.stock(SPAS2, 1)
    d.advance(7_000)
    assert d.tx(SPAS2, 10) == (True, True)  # accepted, but held instead of queued
    d.advance(13_000)
    assert d.stock(SPAS2, 2) == spas_frame(SPAS2, 3, LEFT, ecan).dat  # our payload, stock counter + 1
    assert d.stock(SPAS2, 3) is None  # sent once
    # newest frame wins while held; SPAS1 has its own slot
    d.tx(SPAS2, 11, LEFT)
    assert d.tx(SPAS2, 12, RIGHT) == (True, True)
    assert d.tx(SPAS1, 5) == (True, True)  # no stock SPAS1 seen yet: held, never direct
    d.stock(SPAS1, 1)
    assert d.tx(SPAS1, 6) == (True, True)
    assert d.stock(SPAS2, 4) == spas_frame(SPAS2, 5, RIGHT, ecan).dat
    assert d.stock(SPAS1, 2) == spas_frame(SPAS1, 6, LEFT, ecan).dat  # SPAS1 keeps the host counter

  def test_a_stale_held_frame_is_dropped(self, param, ecan, acan):
    d = Device(param, ecan)
    d.stock(SPAS2, 1)
    assert d.tx(SPAS2, 10) == (True, True)
    d.advance(60_000)  # longer than HYUNDAI_SPAS_PB_HOLD_US: the host stopped sending
    assert d.stock(SPAS2, 2) is None

  def test_bad_stock_frame_cannot_release_a_pending_command(self, param, ecan, acan):
    d = Device(param, ecan)
    d.stock(SPAS2, 1)
    assert d.tx(SPAS2, 10) == (True, True)
    bad = bytearray(spas_frame(SPAS2, 2, OFF, ecan).dat)
    bad[0] ^= 1
    for data in (bytes(8), bytes(bad)):
      assert d.stock(SPAS2, 2, data) is None
    assert d.stock(SPAS2, 2) == spas_frame(SPAS2, 3, LEFT, ecan).dat

  def test_stock_frames_on_other_buses_are_ignored(self, param, ecan, acan):
    d = Device(param, ecan)
    d.stock(SPAS2, 1)
    assert d.tx(SPAS2, 10) == (True, True)
    for bus in (acan, 2):
      pkt = libsafety_py.make_CANPacket(SPAS2, bus, spas_frame(SPAS2, 2, OFF, bus).dat)
      out = libsafety_py.ffi.new("CANPacket_t *")
      assert not d.s.safety_rx_tx_hook(pkt, out)
    assert d.stock(SPAS2, 2) == spas_frame(SPAS2, 3, LEFT, ecan).dat

  def test_invalid_frames_are_neither_sent_nor_held(self, param, ecan, acan):
    d = Device(param, ecan)
    d.stock(SPAS2, 1)
    bad = bytearray(spas_frame(SPAS2, 10, LEFT, ecan).dat)
    bad[20] = 0x55
    assert d.send(SPAS2, bytes(bad), ecan) == (False, False)
    assert d.stock(SPAS2, 2) is None

  def test_spas2_continues_the_stock_counter(self, param, ecan, acan):
    d = Device(param, ecan)
    for stock_counter in (1, 254, 255):
      d.stock(SPAS2, stock_counter)
      d.advance(7_000)
      assert d.tx(SPAS2, 10) == (True, True)
      d.advance(13_000)
      nxt = (stock_counter + 1) % 256
      assert d.stock(SPAS2, nxt) == spas_frame(SPAS2, (nxt + 1) % 256, LEFT, ecan).dat  # wraps 255 -> 0, CRC redone

  def test_only_frames_the_allowlist_accepts_are_held(self, param, ecan, acan):
    # The rx_tx hook sends a held frame without another allowlist check, so a frame the outer hook rejects must never
    # be held: a zero frame of the wrong length passes the Kick shape check but not the allowlist.
    d = Device(param, ecan)
    for addr, length in ((SPAS2, 24), (SPAS1, 32)):
      d.stock(addr, 1)
      assert d.send(addr, bytes(length), ecan) == (False, False)
      assert d.stock(addr, 2) is None


@pytest.mark.parametrize("param,ecan", [(EV | HDA2, 1), (EV | LONG | CAM | HDA2, 0), (EV, 0), (0, 0)])
def test_nothing_without_the_kick_flag(param, ecan):
  # without CANFD_BLINKER_KICK, 0x7B1/0x165/0x16A are outside the allowlist: rejected, never held or sent
  d = Device(param, ecan)
  for bus in (0, 1):
    for data in (UDS_EXTENDED, UDS_COM_DISABLE, UDS_DEFAULT, UDS_PRESENT):
      assert d.send(APRK, data, bus) == (False, False)
  for addr in (SPAS1, SPAS2):
    d.stock(addr, 1)
    d.advance(7_000)
    assert d.tx(addr, 10) == (False, False)
    d.advance(13_000)
    assert d.stock(addr, 2) is None
