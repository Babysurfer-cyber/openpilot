"""CanfdBlinkerKick: Hyundai/Kia CAN-FD turn signal through the parking ECU's SPAS2 BLINKER_CONTROL.

Ported for this branch from ajouatom/openpilot bin9208/carrot-rust-dev
  rust/crates/card/src/brands/hyundai/spas.rs   frame/checksum, stock contract, SignalHold
  rust/crates/card/src/brands/hyundai/kick.rs   Kick: lever priority, parked test, aprk_blinkers
  opendbc/safety/safety/safety_hyundai_canfd.h  CANFD_BLINKER_KICK, piggyback rx_tx hook
and its Python ancestor carrot-wip (opendbc/car/hyundai/spas.py, carcontroller.aprk_blinkers).
The test (CanfdBlinkerKickTest) runs here in P or in D, with the car stopped.

How the lamp is lit (2022 EV6 HDA2: the parking ECU answers 10 03 but refuses 28 83 01 with 7F 28 22 and keeps
its own SPAS1/SPAS2 stream running):
  1. Ask the parking ECU (APRK, 0x7B1) for an extended session and to go quiet (CanfdBlinkerKickMode 0/1).
     Request 28 03 01 with a response: only an explicit ECAN 68 03 reply followed by stock silence permits direct SPAS.
  2. Refused or unanswered (mode 1), or no UDS at all (mode 2): send SPAS1/SPAS2 with BLINKER_CONTROL 3/4 every
     control frame. Panda holds each frame and sends it right behind the next stock frame with the stock counter + 1
     (SPAS2), so the body controller takes it as the next frame and the same id never starts twice at once.
  3. Keep the lamp on: CanfdBlinkerKickHoldMode 0 keeps sending SPAS for the whole request (reference behaviour);
     mode 1 kicks only until the lamp is seen ON, then hands the lamp to ADRV_0x1ea LEFT/RIGHT_BLINK_HOLD. After
     every lit flash the hold gets the next one first; only if it does not light it in time (HOLD_WAIT) is that
     flash kicked, and the hold takes over again. On the 2022 EV6 HDA2 the hold kept a lever one-touch flashing
     (driving, 40..53 km/h) but lit no flash after a kick in P at a standstill (nor, as reported, during an ATC turn
     while driving). Once the hold has missed a flash without lighting any in this request, every further flash is
     kicked on the stock rhythm (RHYTHM_KICK) instead of after HOLD_WAIT, so the lamp does not flash slowly.

The driver always wins: a lever input (0x3C1, CRC checked), hazard, opposite lamp, or loss of fresh inputs ends the
request at once. No vehicle-name allowlist: the exact ECAN SPAS contract (0x165/24, 0x16A/32) and the lever
message (0x3C1/8) must be present at fingerprint time, and ten advancing CRC-valid stock frames are required before
a request starts. This module has no sockets or threads; Params are read through the object handed in.
"""
import ast
import math
from dataclasses import dataclass

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.crc import CRC16_XMODEM

GearShifter = structs.CarState.GearShifter

SPAS1, SPAS2 = 0x165, 0x16A
SPAS = {SPAS1: 24, SPAS2: 32}
LEVER = 0x3C1
APRK = 0x7B1
APRK_RESPONSE = 0x7B9

# UDS on the parking ECU: extended session, communication control off with an explicit response, default session,
# tester present (no response). Panda admits exactly these four payloads on 0x7B1.
UDS_EXTENDED = bytes((0x02, 0x10, 0x03, 0, 0, 0, 0, 0))
UDS_COM_DISABLE = bytes((0x03, 0x28, 0x03, 0x01, 0, 0, 0, 0))
UDS_DEFAULT = bytes((0x02, 0x10, 0x01, 0, 0, 0, 0, 0))
UDS_PRESENT = bytes((0x02, 0x3E, 0x80, 0, 0, 0, 0, 0))

# SPAS2 BLINKER_CONTROL values (byte 16 bits 5..7)
OFF, LEFT, RIGHT = 0, 3, 4
SIDE_NAME = {OFF: "off", LEFT: "left", RIGHT: "right"}

# CanfdBlinkerKickMode
MODE_ACK_ONLY = 0   # light only behind a silenced parking ECU (acknowledged handshake)
MODE_AUTO = 1       # handshake first, piggyback behind the stock stream when refused/unanswered (reference default)
MODE_PIGGYBACK = 2  # no UDS: piggyback behind the stock stream only

# CanfdBlinkerKickHoldMode
HOLD_CONTINUOUS = 0  # SPAS for the whole request (reference behaviour)
HOLD_LAMP = 1        # a kick lights the lamp, then the ADRV_0x1ea blink hold keeps it; kick only a flash the hold missed
                     # (needs ADRV_0x1ea: camera-SCC harness with openpilot long; otherwise as HOLD_CONTINUOUS)

KICK_PARAM = "CanfdBlinkerKick"
MODE_PARAM = "CanfdBlinkerKickMode"
HOLD_PARAM = "CanfdBlinkerKickHoldMode"
TEST_PARAM = "CanfdBlinkerKickTest"
STATUS_PARAM = "CanfdBlinkerKickStatus"

SETTINGS_PERIOD = 0.5
STOCK_TTL = 0.1          # stock SPAS frames 50 Hz
LEVER_TTL = 0.35         # 0x3C1 is 10..50 Hz
PRESS_GUARD = 0.2        # a lever press keeps the kick off this long after release
REPLY_FRAMES = 40        # 0.4 s at 100 Hz to answer 10 03 / 28 83 01
QUIET_FRAMES = 10
APRK_QUIET = 0.1         # the stock SPAS stream must stay off the bus this long before direct sending
PRESENT_FRAMES = 100     # tester present once a second while a session is held
REQUEST_MAX = 300.       # no request is kept longer
REJECTED_OFFSET = 0xC0   # pandad: a frame panda's safety refused comes back on its bus + 0xC0 (CAN_REJECTED_BUS_OFFSET)
RETRY_AFTER = 1.0        # after a health loss, a continuing request may start again this much later
# HOLD_LAMP flash timing, from 2022 EV6 HDA2 logs: the flasher runs 0.35 s on / 0.35 s off; the blink hold kept a
# lever one-touch flashing at 0.688..0.712 s ON-to-ON (00000d92, driving); a kick lights the lamp 24..43 ms after
# its first SPAS frame. In P at a standstill one kick gave one flash and the hold started no further flash (00000d91).
LAMP_PERIOD = 0.70       # stock flasher period
HOLD_WAIT = 0.75         # HOLD_LAMP: the hold gets this long after an ON edge to light the next flash, else kick it
                         # (a hold that works lights it by 0.71 s; a missed flash comes about 0.08 s late)
KICK_LEAD = 0.035        # a kick lights the lamp 20..46 ms (mean 35) after its first SPAS frame (rlog_33, P, piggyback)
RHYTHM_KICK = LAMP_PERIOD - KICK_LEAD  # HOLD_LAMP, the hold lit none of this request's flashes and missed one: kick
                                       # each flash this long after the last ON edge (0.70 s ON-to-ON, not 0.80)
TEST_LENGTH = 5.0        # stationary test length
TEST_WAIT = 1.0          # a test request waits this long for its conditions before it is refused
TEST_STOPPED_SPEED = 0.1  # m/s: a test starts only with the car stopped, in P or D

# SignalHold (spas.rs): a turn lamp outlives the ATC desire while the wheel is still turned this far toward it,
# as a lever self-cancels only once the wheel comes back, or while the car waits at a standstill.
HOLD_WHEEL_DEG = 45.
HOLD_STOP_SPEED = 1.5
HOLD_STOP_MAX = 120.
HOLD_SEED_GRACE = 0.3


def spas_checksum(address: int, data) -> int:
  crc = 0
  for b in bytes(data[2:]) + address.to_bytes(2, 'little'):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ b]) & 0xFFFF
  return crc ^ (0x819D if len(data) == 24 else 0x9F5B)


def spas_frame(address: int, counter: int, direction: int, bus: int) -> CanData:
  """All-zero SPAS1/SPAS2 frame, the shape panda admits: only checksum, counter and BLINKER_CONTROL."""
  data = bytearray(SPAS[address])
  data[2] = counter & 0xFF
  if address == SPAS2 and direction in (LEFT, RIGHT):
    data[16] = direction << 5
  data[0:2] = spas_checksum(address, data).to_bytes(2, 'little')
  return CanData(address, bytes(data), bus)


def lever_crc(body) -> int:
  """CRC-8 (poly 0x1D, xor 0x65) of the 0x3C1 lever message bytes 1..7."""
  value = 0
  for byte in body:
    value ^= byte
    for _ in range(8):
      value = ((value << 1) & 0xFF) ^ (0x1D if value & 0x80 else 0)
  return value ^ 0x65


def lever_direction(data) -> int | None:
  """0 neutral, 1 left, 2 right (3: both, invalid) from a CRC-valid 0x3C1 frame; None when invalid."""
  if len(data) != 8 or data[0] != lever_crc(data[1:]):
    return None
  return int(bool(data[3] & 0x40)) | (int(bool(data[4] & 0x01)) << 1)


def kick_unavailable(fingerprint, ecan: int, panda_ecan: int) -> str:
  """Why this car cannot take the Kick flag ("" when it can): stock SPAS1/SPAS2 with their exact lengths and the
  independent lever message on ECAN, which must be the bus panda derives from HDA2/CAMERA_SCC (no multi-panda offset)."""
  if ecan not in (0, 1) or ecan != panda_ecan:
    return f"bus(ECAN={ecan},panda={panda_ecan})"
  msgs = fingerprint.get(ecan, {}) if isinstance(fingerprint, dict) else {}
  missing = [f"0x{address:X}/{size}" + (f"(len {msgs[address]})" if address in msgs else "")
             for address, size in (*SPAS.items(), (LEVER, 8)) if msgs.get(address) != size]
  return f"not_seen({','.join(missing)})@ECAN{ecan}" if missing else ""


def kick_compatible(fingerprint, ecan: int) -> bool:
  return not kick_unavailable(fingerprint, ecan, ecan)


@dataclass
class Stock:
  stamp: float = -math.inf
  counter: int = -1
  consecutive: int = 0


class StockMonitor:
  """Receive-only CRC/counter admission of the stock SPAS stream; never sends anything."""
  def __init__(self, bus: int):
    self.bus = bus
    self.stock = {address: Stock() for address in SPAS}

  def observe(self, address: int, bus: int, data, now: float):
    if bus != self.bus or address not in SPAS:
      return
    st = self.stock[address]
    if len(data) != SPAS[address] or int.from_bytes(data[:2], 'little') != spas_checksum(address, data):
      st.consecutive = 0
      return
    advancing = 0 <= now - st.stamp < STOCK_TTL and data[2] == (st.counter + 1) % 256
    st.consecutive = min(20, st.consecutive + 1) if advancing else 1
    st.stamp, st.counter = now, data[2]

  def stock_fresh(self, now: float) -> bool:
    return all(0 <= now - s.stamp < STOCK_TTL for s in self.stock.values())

  def stock_ready(self, now: float) -> bool:
    return self.stock_fresh(now) and all(s.consecutive >= 10 for s in self.stock.values())

  def next_counters(self) -> list[int]:
    return [(self.stock[address].counter + 1) % 256 for address in (SPAS1, SPAS2)]


class SignalHold:
  """Keeps a lit ATC lamp on after the request drops while the maneuver is not over (spas.rs SignalHold).

  The car stopped at a light in the turn lane, or the wheel is still turned into the turn after the navigation's
  turn point has passed. Never starts a lamp on its own: a hold may begin only within HOLD_SEED_GRACE of the
  request last being seen, and only for the side being lit.
  """
  def __init__(self):
    self.held: tuple[int, float] | None = None
    self.seed_until = -math.inf

  def reset(self):
    self.held = None
    self.seed_until = -math.inf

  def update(self, now: float, request: int, lit: int, stopped: bool, wheel: float, driver: bool) -> int:
    if driver:
      self.reset()
      return request
    if request:
      self.held = None
      self.seed_until = now + HOLD_SEED_GRACE
      return request
    seed = (lit, now) if lit and now < self.seed_until else None
    current = self.held or seed
    if current is None:
      return OFF
    side, since = current
    if now - since >= HOLD_STOP_MAX:
      self.reset()
      return OFF
    turned = wheel > HOLD_WHEEL_DEG if side == LEFT else wheel < -HOLD_WHEEL_DEG
    if stopped or turned:
      self.held = (side, since)
      return side
    self.held = None
    return OFF


APRK_IDLE, APRK_ASK, APRK_WAIT_QUIET, APRK_ACTIVE, APRK_FAILED = range(5)
APRK_NAME = {APRK_IDLE: "idle", APRK_ASK: "ask", APRK_WAIT_QUIET: "wait_quiet", APRK_ACTIVE: "active", APRK_FAILED: "failed"}


class BlinkerKick:
  """Per-car Kick output. `observe` gets every received CAN packet, `update` runs once per control frame."""

  def __init__(self, CP, ecan: int, acan: int, params=None):
    from opendbc.car.hyundai.values import HyundaiSafetyFlags
    self.configured = bool(CP is not None and any(cfg.safetyParam & HyundaiSafetyFlags.CANFD_BLINKER_KICK
                                                  for cfg in CP.safetyConfigs))
    self.CP_flags = int(CP.flags) if CP is not None else None
    self.ecan, self.acan = ecan, acan
    self.params = params
    self.unavailable: str | None = None   # setting on but the flag withheld at this start: why (see _withheld_reason)
    self.stock = StockMonitor(ecan)
    self.can_at = -math.inf
    self.stock_at = -math.inf
    self.ack_at = self.com_ack_at = self.nack_at = -math.inf
    self.last_reply = ""
    # panda refused our SPAS/UDS frames: old panda firmware without CanfdBlinkerKick, or relay malfunction
    self.rejected_at = -math.inf
    self.panda_rejected = False
    # driver lever (0x3C1)
    self.driver_direction: int | None = None
    self.driver_stamp = -math.inf
    self.driver_pressed_at = -math.inf
    # settings
    self.settings_at = -math.inf
    self.setting = False
    self.mode = MODE_AUTO
    self.session_mode = MODE_AUTO
    self.hold_mode = HOLD_CONTINUOUS
    self.lamp_hold = False   # HOLD_LAMP selected and ADRV_0x1ea available on this car
    self.test_setting = 0
    self.test_seen = False   # the first read of the test setting: a value left from before startup is never run
    self.test_armed = False
    self.test_side = OFF
    self.test_wait_until = -math.inf
    self.test_gear = ""      # "P" or "D": the gear the running test started in, and must stay in
    self.test_vmax = 0.      # D: the car may pull away during the test; the top speed goes into the result
    # request session
    self.side = OFF
    self.started = 0.
    self.testing = False
    self.test_until = 0.
    self.consumed = OFF
    self.retry_after = -math.inf
    self.ended = ""
    self.ended_test = False
    self.signal_hold = SignalHold()
    # lamp feedback
    self.lamp_prev = False
    self.lamp_edges = 0
    self.last_on_edge = -math.inf
    self.lamp_confirmed = False
    self.kicking = True
    self.kick_at = -math.inf
    self.kick_count = 0
    self.held_flashes = 0       # HOLD_LAMP: flashes the blink hold lit by itself (no kick) in this request
    self.spas_sent = 0
    # parking ECU handshake
    self.aprk = APRK_IDLE
    self.aprk_frame = 0
    self.aprk_at = -math.inf
    self.aprk_acked = False
    self.aprk_buses: tuple[int, ...] = ()
    self.aprk_path = ""
    self.counters = [0, 0]
    # outputs
    self.hold = OFF
    self.status = ""
    self.status_written = None
    self.test_result = ""

  # ---------------------------------------------------------------- inputs
  def observe(self, can_packets):
    """Raw CAN: stock SPAS contract on ECAN, APRK replies on ECAN/ACAN and the driver's lever on ECAN."""
    if not self.configured:
      return
    for stamp_nanos, frames in can_packets:
      stamp = stamp_nanos * 1e-9
      self.can_at = max(self.can_at, stamp)
      for address, data, src in frames:
        if src == self.ecan and address in SPAS:
          self.stock_at = max(self.stock_at, stamp)
          self.stock.observe(address, src, data, stamp)
        elif address == APRK_RESPONSE and src in (self.ecan, self.acan) and len(data) == 8:
          if 0x02 <= data[0] <= 0x07 and data[1:3] == bytes((0x50, 0x03)):
            # DiagnosticSessionControl may include the server's P2/P2* timing parameters.
            if self.aprk == APRK_ASK and 0 <= stamp - self.aprk_at < REPLY_FRAMES / 100:
              self.ack_at = max(self.ack_at, stamp)
              self.last_reply = "50 03"
          elif data[0] == 0x02 and data[1:3] == bytes((0x68, 0x03)):
            # Only the ECU on the stock SPAS bus can authorize replacing that stream.
            # An unrelated ACAN reply, or a reply outside this request's 400 ms window, cannot do so.
            if (src == self.ecan and self.aprk == APRK_WAIT_QUIET and src in self.aprk_buses
                and 0 <= stamp - self.aprk_at < REPLY_FRAMES / 100):
              self.com_ack_at = max(self.com_ack_at, stamp)
              self.last_reply = "68 03"
          elif data[0] == 0x03 and data[1:3] == bytes((0x7F, 0x28)) and stamp >= self.aprk_at:
            self.nack_at = max(self.nack_at, stamp)
            self.last_reply = f"7F 28 {data[3]:02X}"
        elif address == LEVER and src == self.ecan:
          self._observe_lever(data, stamp)
        elif (address in SPAS and src == self.ecan + REJECTED_OFFSET) or \
             (address == APRK and src in (self.ecan + REJECTED_OFFSET, self.acan + REJECTED_OFFSET)):
          self.rejected_at = max(self.rejected_at, stamp)
          if not self.panda_rejected:
            print("CanfdBlinkerKick: panda rejected our frame: panda firmware not updated or relay malfunction")
          self.panda_rejected = True

  def _observe_lever(self, data, stamp: float):
    direction = lever_direction(data)
    if direction is None:
      self.driver_direction, self.driver_stamp = None, -math.inf
      return
    # Establish neutral after startup, loss or an invalid frame before accepting a press.
    if self.driver_direction is not None:
      if direction in (1, 2) and not self.driver_direction & direction:
        self.driver_pressed_at = stamp
      self.driver_direction = direction
    elif direction == 0:
      self.driver_direction = 0
    self.driver_stamp = stamp

  def _refresh(self, now: float):
    if self.params is None or now - self.settings_at < SETTINGS_PERIOD:
      return
    self.settings_at = now
    try:
      self.setting = self.params.get_int(KICK_PARAM) > 0
      self.mode = self.params.get_int(MODE_PARAM)
      self.hold_mode = self.params.get_int(HOLD_PARAM)
      self.test_setting = self.params.get_int(TEST_PARAM)
    except Exception:
      self.setting = False
    if self.mode not in (MODE_ACK_ONLY, MODE_AUTO, MODE_PIGGYBACK):
      self.mode = MODE_AUTO
    if self.hold_mode not in (HOLD_CONTINUOUS, HOLD_LAMP):
      self.hold_mode = HOLD_CONTINUOUS

  # ---------------------------------------------------------------- state
  @property
  def enabled(self) -> bool:
    return self.configured and self.setting

  def driver_valid(self, now: float) -> bool:
    return self.driver_direction is not None and 0 <= now - self.driver_stamp < LEVER_TTL

  def driver_active(self, now: float, lever: int) -> bool:
    return bool(self.driver_direction not in (None, 0) or 0 <= now - self.driver_pressed_at < PRESS_GUARD or lever)

  def _start(self, side: int, now: float, testing: bool):
    self.side = side
    self.started = now
    self.session_mode = self.mode
    self.testing = testing
    self.test_until = now + TEST_LENGTH if testing else 0.
    self.lamp_prev = False
    self.lamp_edges = 0
    self.last_on_edge = now
    self.lamp_confirmed = False
    self.kicking = True
    self.kick_at = now
    self.kick_count = 1
    self.held_flashes = 0
    self.spas_sent = 0
    self.ended = ""
    self.aprk_path = ""
    print(f"CanfdBlinkerKick: start {SIDE_NAME[side]}{f' (test in {self.test_gear})' if testing else ''}")

  def _end(self, reason: str, now: float, consume: bool):
    if consume:
      self.consumed = self.side
    else:
      self.retry_after = now + RETRY_AFTER
    if self.testing:
      lamp = "ON" if self.lamp_confirmed else "none"
      outcome = "done" if reason == "test_done" else f"stopped:{reason}"
      reply = f" reply={self.last_reply}" if self.last_reply else ""
      vmax = f" vmax={self.test_vmax * 3.6:.0f}km/h" if self.test_vmax >= 0.5 else ""
      held = f" held={self.held_flashes}" if self.lamp_hold else ""
      self.test_result = " ".join((f"test_{outcome}:{SIDE_NAME[self.side]}", f"gear={self.test_gear}", f"lamp={lamp}",
                                   f"flashes={self.lamp_edges}", f"kicks={self.kick_count}",
                                   f"path={self.aprk_path or '-'}")) + held + vmax + reply
      self._reset_test_param()
    print(f"CanfdBlinkerKick: end {SIDE_NAME[self.side]} ({reason}) lamp_edges={self.lamp_edges} kicks={self.kick_count}",
          f"held={self.held_flashes}",
          f"path={self.aprk_path or '-'} spas_sent={self.spas_sent}")
    self.ended = reason
    self.ended_test = self.testing   # a test reports its own end in test_result
    self.side = OFF
    self.testing = False
    self.test_until = 0.
    self.signal_hold.reset()
    self.lamp_confirmed = False

  def _reset_test_param(self):
    self.test_setting = 0
    if self.params is not None:
      try:
        self.params.put_int_nonblocking(TEST_PARAM, 0)
      except Exception:
        pass

  # ---------------------------------------------------------------- update
  def update(self, now_nanos: int, frame: int, CS, request: int, engaged: bool, stopped: bool,
             lamps: tuple[bool, bool, bool], hold_available: bool = False) -> list[CanData]:
    """`request`: OFF/LEFT/RIGHT from the ATC policy. `engaged`: openpilot may signal for itself now.
    `stopped`: engaged and slow enough to be waiting. `lamps`: raw (left, right, valid) lamp feedback.
    `hold_available`: this car sends ADRV_0x1ea (camera-SCC harness, openpilot long), so HOLD_LAMP can work;
    without it HOLD_LAMP falls back to HOLD_CONTINUOUS.
    Returns the frames to send; `self.hold` is the ADRV_0x1ea blink hold side (OFF/LEFT/RIGHT)."""
    self.hold = OFF
    if not self.configured:
      self._update_unavailable(now_nanos * 1e-9)
      return []
    # card's clock (monotonic, like the CAN timestamps): a stalled CAN stream then ages out its own inputs
    now = max(now_nanos * 1e-9, self.can_at)
    self._refresh(now)
    self.lamp_hold = self.hold_mode == HOLD_LAMP and hold_available
    out = CS.out
    lever = int(getattr(out, "blinkerLever", 0) or 0)
    left_on, right_on = bool(out.leftBlinker), bool(out.rightBlinker)
    hazard = left_on and right_on
    driver_valid = self.driver_valid(now)
    driver_active = self.driver_active(now, lever)
    stock_ready = self.stock.stock_ready(now)
    can_valid = bool(out.canValid)
    gear = out.gearShifter
    gear_name = "P" if gear == GearShifter.park else "D" if gear == GearShifter.drive else ""
    cruise = bool(out.cruiseState.enabled)
    car_stopped = bool(out.standstill) and abs(out.vEgo) < TEST_STOPPED_SPEED

    # stationary test: starts on the setting's edge (1 left, 2 right) once its conditions hold, within TEST_WAIT.
    # P or D, stopped, cruise off: D checks that the body controller takes the command outside P as well.
    if not self.test_seen and self.params is not None and math.isfinite(self.settings_at):
      self.test_seen = True
      if self.test_setting in (1, 2):
        self.test_result = "test_refused:stale"
        self._reset_test_param()
    if self.test_setting not in (1, 2):
      self.test_armed = True
      self.test_side = OFF
    elif self.test_armed and self.test_seen:
      self.test_armed = False
      self.test_side = LEFT if self.test_setting == 1 else RIGHT
      self.test_wait_until = now + TEST_WAIT
    if self.test_side:
      reason = ("disabled" if not self.setting else "gear" if not gear_name else "moving" if not car_stopped else
                "cruise_on" if cruise else "can_invalid" if not can_valid else "busy" if self.side else
                "lamp_on" if (left_on or right_on) else "lever_invalid" if not driver_valid else
                "driver" if driver_active else "no_stock_spas" if not stock_ready else "")
      if not reason:
        self.test_gear, self.test_vmax = gear_name, 0.
        self._start(self.test_side, now, testing=True)
        self.test_side = OFF
        self._reset_test_param()  # one press, one test: a new value set while it runs is refused as busy
      elif now >= self.test_wait_until:
        self.test_result = f"test_refused:{reason}"
        print(f"CanfdBlinkerKick: test refused ({reason})")
        self.test_side = OFF
        self._reset_test_param()

    # ATC request, kept through a stop or a still-turned wheel (never started by the hold itself)
    want = OFF
    if not self.testing:
      model = request if (request in (LEFT, RIGHT) and engaged) else OFF
      # Seed only a lamp seen ON in this session. Keep that confirmation through normal blink-dark phases;
      # a request still in its UDS handshake has not lit a lamp and must not survive its cancellation.
      lamp_on = bool(lamps[2] and ((self.side == LEFT and lamps[0]) or (self.side == RIGHT and lamps[1])))
      confirmed_side = self.side if lamps[2] and (self.lamp_confirmed or lamp_on) else OFF
      want = self.signal_hold.update(now, model, confirmed_side, stopped, float(out.steeringAngleDeg),
                                     driver_active or hazard)
      if want == OFF:
        self.consumed = OFF

    # end the running request
    if self.testing:
      self.test_vmax = max(self.test_vmax, float(out.vEgo))
    if self.side:
      opposite = right_on if self.side == LEFT else left_on
      reason, consume = "", True
      if not self.enabled:
        reason, consume = "disabled", False
      elif driver_active:
        reason = "driver"
      elif hazard:
        reason = "hazard"
      elif opposite:
        reason = "opposite_lamp"
      elif not can_valid:
        reason, consume = "can_invalid", False
      elif not driver_valid:
        reason, consume = "lever_lost", False
      elif self.mode != self.session_mode:
        # A live switch to piggyback-only must not inherit an already-silenced ECU session.
        reason = "mode_changed"
      elif self.aprk == APRK_FAILED:
        reason = "aprk_failed"
      elif self.rejected_at >= self.started:
        reason = "panda_rejected"
      elif self.testing:
        # D: pulling away does not end it (5 s at most, the lever cancels it at any time)
        if now >= self.test_until:
          reason = "test_done"
        elif gear_name != self.test_gear:
          reason = "gear_changed"
        elif cruise:
          reason = "cruise_on"
      elif want != self.side:
        reason = "request_ended"
      elif gear != GearShifter.drive:
        reason = "gear"
      elif now - self.started >= REQUEST_MAX:
        reason = "limit"
      if reason:
        self._end(reason, now, consume)

    # start a new request
    if not self.side and want in (LEFT, RIGHT) and want != self.consumed and now >= self.retry_after:
      if (self.enabled and gear == GearShifter.drive and can_valid and driver_valid and not driver_active
          and stock_ready and not (left_on or right_on)):
        self._start(want, now, testing=False)

    self._update_lamp(now, lamps)
    frames = self._aprk_blinkers(now, frame, lamps)
    if self.side and self.lamp_hold and self.lamp_confirmed:
      self.hold = self.side
    self._update_status(now, driver_valid, driver_active, stock_ready)
    return frames

  def _update_lamp(self, now: float, lamps):
    if not self.side:
      self.lamp_prev = False
      return
    left, right, valid = lamps
    lamp = bool(valid and (left if self.side == LEFT else right))
    if lamp and not self.lamp_prev:
      if self.lamp_hold and self.lamp_confirmed and not self.kicking:
        # a flash nobody kicked: the blink hold keeps the lamp going on this car right now
        self.held_flashes += 1
      self.lamp_edges += 1
      self.last_on_edge = now
      self.lamp_confirmed = True
    self.lamp_prev = lamp

  def _want_spas(self, now: float, lamps) -> bool:
    """Whether this frame carries the direction: always in HOLD_CONTINUOUS; HOLD_LAMP kicks until an ON edge, then
    leaves the lamp to the blink hold and kicks only a flash the hold did not light within HOLD_WAIT. A hold that has
    lit none of this request's flashes and already missed one is not waited for again: each flash is then kicked on
    the stock rhythm."""
    if not self.lamp_hold or not lamps[2]:
      self.kicking = True
      return True
    if self.kicking:
      # an ON edge since this kick began: this flash is lit, the blink hold has the next one
      if self.lamp_confirmed and self.last_on_edge >= self.kick_at:
        self.kicking = False
    elif not self.lamp_prev and now - self.last_on_edge >= (RHYTHM_KICK if self.kick_count > 1 and not self.held_flashes
                                                            else HOLD_WAIT):
      # the hold did not light the next flash: kick this one, then hand the lamp back to the hold
      self.kicking = True
      self.kick_at = now
      self.kick_count += 1
    return self.kicking

  def _uds(self, data: bytes, buses) -> list[CanData]:
    return [CanData(APRK, data, bus) for bus in buses]

  def _give_back(self, failed: bool) -> list[CanData]:
    ret = self._uds(UDS_DEFAULT, self.aprk_buses)
    self.aprk = APRK_FAILED if failed else APRK_IDLE
    self.aprk_buses = ()
    self.aprk_acked = False
    self.com_ack_at = -math.inf
    return ret

  def _aprk_blinkers(self, now: float, frame: int, lamps) -> list[CanData]:
    """carcontroller.aprk_blinkers / kick.rs aprk_blinkers, every control frame."""
    if not self.side:
      if self.aprk != APRK_IDLE or self.aprk_buses:
        return self._give_back(failed=False)
      return []

    ret: list[CanData] = []
    if self.aprk == APRK_IDLE:
      if self.mode == MODE_PIGGYBACK:
        self._activate(now, frame, acked=False, path="piggyback")
      else:
        self.aprk_buses = (self.ecan, self.acan)
        self.com_ack_at = -math.inf
        ret += self._uds(UDS_EXTENDED, self.aprk_buses)
        self.aprk, self.aprk_frame, self.aprk_at = APRK_ASK, frame, now
        return ret
    elif self.aprk == APRK_ASK:
      if self.ack_at >= self.aprk_at:
        # A session response does not explain a stream already missing before communication control.
        if not self.stock.stock_fresh(now):
          self._end("stock_lost", now, consume=False)
          return self._give_back(failed=False)
        ret += self._uds(UDS_COM_DISABLE, self.aprk_buses)
        self.aprk, self.aprk_frame, self.aprk_at = APRK_WAIT_QUIET, frame, now
        return ret
      if frame - self.aprk_frame < REPLY_FRAMES:
        return ret
      if self.mode == MODE_ACK_ONLY:
        return self._give_back(failed=True)
      # An unanswered session may still have been accepted by the ECU: return it before piggybacking.
      ret += self._give_back(failed=False)
      self._activate(now, frame, acked=False, path="piggyback(no_reply)")
    elif self.aprk == APRK_WAIT_QUIET:
      # Negative replies take priority even if a positive reply and silence were also observed.
      if self.nack_at >= self.aprk_at or frame - self.aprk_frame >= REPLY_FRAMES:
        if self.mode == MODE_ACK_ONLY:
          return self._give_back(failed=True)
        # The ECU took the session but refused to go quiet (EV6 HDA2: 7F 28 22) or kept sending: hand the session
        # back now and send behind the stock frames, as when it never answers.
        ret += self._give_back(failed=False)
        self._activate(now, frame, acked=False, path="piggyback(refused)")
      elif (self.com_ack_at >= self.aprk_at and frame - self.aprk_frame >= QUIET_FRAMES
            and now - self.stock_at >= APRK_QUIET):
        self._activate(now, frame, acked=True, path="silenced")
      else:
        return ret
    elif self.aprk == APRK_FAILED:
      return ret

    # APRK_ACTIVE
    if self.aprk_acked and self.nack_at >= self.aprk_at:
      return ret + self._give_back(failed=True)
    if self.aprk_acked and self.stock_at > self.aprk_at:
      # The ECU came back: never write over its own stream directly.
      if self.mode == MODE_ACK_ONLY:
        return ret + self._give_back(failed=True)
      ret += self._give_back(failed=False)
      self._activate(now, frame, acked=False, path="piggyback(ecu_back)")
    # A piggyback needs fresh CRC-valid frames from both stock senders, including on its transition frame.
    # Counter re-admission is a start condition; a single advancing-counter discontinuity is not a stream loss.
    if not self.aprk_acked and not self.stock.stock_fresh(now):
      self._end("stock_lost", now, consume=False)
      return ret + self._give_back(failed=False)
    if self.aprk_buses and frame % PRESENT_FRAMES == 0:
      ret += self._uds(UDS_PRESENT, self.aprk_buses)
    kick = self._want_spas(now, lamps)
    # Behind a silenced ECU our stream replaces the stock one and must not stop; behind a live stock stream frames
    # are only needed while kicking (the stock frames carry BLINKER_CONTROL 0 in between).
    if kick or self.aprk_acked:
      direction = self.side if kick else OFF
      for i, address in enumerate((SPAS1, SPAS2)):
        ret.append(spas_frame(address, self.counters[i], direction, self.ecan))
        self.counters[i] = (self.counters[i] + 1) % 256
      self.spas_sent += 1
    return ret

  def _activate(self, now: float, frame: int, acked: bool, path: str):
    self.aprk, self.aprk_frame, self.aprk_at, self.aprk_acked = APRK_ACTIVE, frame, now, acked
    self.aprk_path = path
    self.counters = self.stock.next_counters()

  def _withheld_reason(self) -> str:
    """The fingerprint card saved for this start, checked as get_params checked it."""
    from opendbc.car.hyundai.values import HyundaiFlags
    flags = self.CP_flags
    panda_ecan = 1 if (flags & HyundaiFlags.CANFD_HDA2 and not flags & HyundaiFlags.CANFD_CAMERA_SCC) else 0
    try:
      fingerprint = ast.literal_eval(self.params.get("FingerPrints") or "{}")
    except Exception:
      fingerprint = None
    reason = kick_unavailable(fingerprint, self.ecan, panda_ecan) if isinstance(fingerprint, dict) else "no_fingerprint"
    # everything was there: the setting was turned on after the car started
    return reason or "restart_car"

  def _update_unavailable(self, now: float):
    """No Kick flag on this start: say why, and refuse the test instead of leaving it unanswered."""
    if self.params is None or self.CP_flags is None:
      return
    refreshed = self.settings_at
    self._refresh(now)
    if self.settings_at == refreshed:
      return
    if self.setting and self.unavailable is None:
      self.unavailable = self._withheld_reason()
      print(f"CanfdBlinkerKick: unavailable on this start ({self.unavailable})")
    if self.test_setting in (1, 2):
      self.test_result = f"test_refused:{'unavailable' if self.setting else 'disabled'}"
      self._reset_test_param()
    status = f"unavailable:{self.unavailable}" if self.setting else "off"
    if self.test_result:
      status = f"{status} | {self.test_result}"
    if status != self.status_written:
      self.status_written = status
      try:
        self.params.put_nonblocking(STATUS_PARAM, status)
      except Exception:
        pass

  def _update_status(self, now: float, driver_valid: bool, driver_active: bool, stock_ready: bool):
    if not self.setting:
      status = "off"
    elif self.side:
      status = f"{'test' if self.testing else 'active'}:{SIDE_NAME[self.side]}:{APRK_NAME[self.aprk]}"
      if self.aprk_path:
        status += f":{self.aprk_path}"
    elif not driver_valid:
      status = "waiting:lever_invalid"
    elif not stock_ready:
      status = "waiting:no_stock_spas"
    elif driver_active:
      status = "waiting:driver"
    else:
      status = "ready"
    if self.test_result and not self.side:
      status = f"{status} | {self.test_result}"
    if self.ended and not self.side and not self.ended_test:
      status = f"{status} | last_end={self.ended}"
    if self.panda_rejected:
      status = f"error:panda_rejected(update panda firmware) | {status}"
    self.status = status
    if self.params is not None and status != self.status_written:
      self.status_written = status
      try:
        self.params.put_nonblocking(STATUS_PARAM, status)
      except Exception:
        pass
