"""Single-use host model of a parked APRK diagnostic session exchange."""

from collections.abc import Iterable
from typing import Literal

from opendbc.car.can_definitions import CanData


APRK_REQUEST = 0x7B1
APRK_RESPONSE = 0x7B9
EXTENDED_SESSION = b"\x02\x10\x03\x00\x00\x00\x00\x00"
DEFAULT_SESSION = b"\x02\x10\x01\x00\x00\x00\x00\x00"
RESPONSE_TIMEOUT_NS = 400_000_000

ProbePhase = Literal["idle", "await_extended", "await_default", "finished"]
ProbeResult = Literal["ack", "negative", "timeout", "guard_lost", "blocked", "not_sent", "clock_invalid"]


class AprkSessionProbe:
  """Advance the exchange using recorded times, a permission signal, and native RX.

  The caller must supply only physical RX frames with their receive timestamps.
  Returned intents are CAN packets for the caller to evaluate. This model has
  no clock, transport, retry, or communication-control action.
  """

  def __init__(self, bus: int):
    if type(bus) is not int or bus not in (0, 4):
      raise ValueError("expected the vehicle's camera-SCC ECAN bus")
    self.bus = bus
    self.phase: ProbePhase = "idle"
    self.extended_result: ProbeResult | None = None
    self.default_result: ProbeResult | None = None
    self._last_update_ns: int | None = None
    self._request_ns: int | None = None

  @property
  def recovery_required(self) -> bool:
    """An extended request was produced and default recovery is unconfirmed."""
    return self._request_ns is not None and self.default_result != "ack"

  def _stop_unconfirmed(self, reason: ProbeResult) -> None:
    if self.phase == "await_default":
      self.default_result = reason
    else:
      self.extended_result = reason
      self.default_result = "not_sent"
    self.phase = "finished"

  def _response(self, now_ns: int, subfunction: int, responses: Iterable[tuple[int, CanData]]) -> ProbeResult | None:
    assert self._request_ns is not None
    deadline = self._request_ns + RESPONSE_TIMEOUT_NS
    for stamp, packet in sorted(responses, key=lambda item: item[0]):
      if not self._request_ns < stamp < deadline or stamp > now_ns:
        continue
      if packet.src != self.bus or packet.address != APRK_RESPONSE or len(packet.dat) != 8:
        continue
      length, service, first, second = packet.dat[:4]
      if 2 <= length <= 7 and service == 0x50 and first == subfunction:
        return "ack"
      if length == 3 and service == 0x7F and first == 0x10 and second != 0x78:
        return "negative"
    return "timeout" if now_ns >= deadline else None

  def update(self, now_ns: int, *, permitted: bool, trigger: bool = False,
             responses: Iterable[tuple[int, CanData]] = ()) -> CanData | None:
    if self.phase == "finished":
      return None
    if type(now_ns) is not int or now_ns < 0 or (self._last_update_ns is not None and now_ns < self._last_update_ns):
      self._stop_unconfirmed("clock_invalid")
      return None
    self._last_update_ns = now_ns

    if self.phase == "idle":
      if trigger is not True:
        return None
      if permitted is not True:
        self._stop_unconfirmed("blocked")
        return None
      self.phase = "await_extended"
      self._request_ns = now_ns
      return CanData(APRK_REQUEST, EXTENDED_SESSION, self.bus)

    if permitted is not True:
      self._stop_unconfirmed("guard_lost")
      return None
    if self.phase == "await_extended":
      result = self._response(now_ns, 3, responses)
      if result is not None:
        self.extended_result = result
        self.phase = "await_default"
        self._request_ns = now_ns
        return CanData(APRK_REQUEST, DEFAULT_SESSION, self.bus)
    else:
      result = self._response(now_ns, 1, responses)
      if result is not None:
        self.default_result = result
        self.phase = "finished"
    return None
