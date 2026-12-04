import pytest

from cereal import log
from opendbc.can import CANPacker
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags
from openpilot.tools.ev6_kick_preflight import audit_kick_preflight


def _event(service, stamp, payload):
  return log.Event.new_message(logMonoTime=stamp, valid=True, **{service: payload}).as_reader()


def _frames(stamp, bus, packets, *, service="can"):
  return _event(service, stamp, [{"address": address, "dat": data, "src": bus} for address, data in packets])


def _boot(*, camera_scc=True, panda_index=0, active=True):
  flags = HyundaiFlags.CANFD | HyundaiFlags.CANFD_HDA2 | HyundaiFlags.EV
  safety_param = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_LKA_STEERING | HyundaiSafetyFlags.LONG
  if camera_scc:
    flags |= HyundaiFlags.CAMERA_SCC
    safety_param |= HyundaiSafetyFlags.CAMERA_SCC
  config = {"safetyModel": "hyundaiCanfd", "safetyParam": int(safety_param)}
  can_off = [{"safetyModel": "noOutput", "safetyParam": 0}] * panda_index
  init = [
    _event("carParams", 1, {"brand": "hyundai", "carFingerprint": str(CAR.KIA_EV6), "flags": int(flags),
                           "safetyConfigs": [*can_off, config]}),
    _event("pandaStates", 2, [*can_off, {"safetyModel": "elm327", "safetyParam": 1}]),
  ]
  if active:
    init.append(_event("pandaStates", 20, [*can_off, config]))
  return init


def _stock(bus):
  packer = CANPacker("hyundai_canfd_generated")
  return [(address, data) for address, data, _ in
          (packer.make_can_msg(name, bus, {}) for name in ("SPAS1", "SPAS2", "BLINKER_STALKS"))]


def _diagnostic(stamp, bus, address, payload, *, service="can"):
  packet = bytes.fromhex(payload).ljust(8, b"\0")
  return _frames(stamp, bus, [(address, packet)], service=service)


@pytest.mark.parametrize(("panda_index", "bus"), [(0, 0), (1, 4)])
def test_active_camera_scc_uses_native_stock_on_selected_ecan(panda_index, bus):
  events = _boot(panda_index=panda_index)
  events.append(_frames(21, bus, _stock(bus)))
  report = audit_kick_preflight(list(reversed(events)))
  assert report["kick_fingerprint_compatible"] is True
  assert report["camera_scc"] is True
  assert report["ecan_bus"] == bus
  assert report["ecan_lengths"] == {"0x165": [24], "0x16a": [32], "0x3c1": [8]}


def test_stock_packets_cannot_replace_required_camera_scc_configuration():
  events = _boot(camera_scc=False)
  events.extend(_frames(21 + bus, bus, _stock(bus)) for bus in (0, 1))
  report = audit_kick_preflight(events)
  assert report["camera_scc"] is False
  assert report["kick_fingerprint_compatible"] is False


def test_wrong_stock_dlc_is_incompatible():
  packets = _stock(0)
  address, data = packets[0]
  packets[0] = address, data[:16]
  report = audit_kick_preflight([*_boot(), _frames(21, 0, packets)])
  assert report["ecan_lengths"]["0x165"] == [16]
  assert report["kick_fingerprint_compatible"] is False


def test_boot_frames_side_bus_and_echoes_do_not_satisfy_fingerprint():
  stock = _stock(0)
  events = [*_boot(), _frames(3, 0, stock), _frames(21, 2, stock), _frames(22, 128, stock), _frames(23, 192, stock)]
  report = audit_kick_preflight(events)
  assert report["kick_fingerprint_compatible"] is False
  assert not any(report["ecan_lengths"].values())


def test_missing_active_recorded_safety_profile_is_rejected():
  with pytest.raises(ValueError, match=r"(?i)panda|safety"):
    audit_kick_preflight([*_boot(active=False), _frames(21, 0, _stock(0))])


def test_stale_panda_state_does_not_confirm_active_safety_evidence():
  stale_time = 250_000_021
  events = [*_boot(), _frames(stale_time, 0, _stock(0)), _diagnostic(stale_time + 1, 0, 0x7B9, "025003")]
  report = audit_kick_preflight(events)
  assert not report["kick_fingerprint_compatible"]
  assert report["aprk_diagnostics"]["active_safety"]["native_responses"] == {}
  assert report["aprk_diagnostics"]["unconfirmed_after_active_safety"]["native_responses"] == {"extended_session": 1}


def test_boot_read_and_tester_present_do_not_count_as_active_handoff():
  events = [
    *_boot(),
    _diagnostic(3, 0, 0x7B1, "0322f110", service="sendcan"),
    _diagnostic(4, 0, 0x7B9, "0462f110aa"),
    _diagnostic(5, 0, 0x7B1, "023e00", service="sendcan"),
    _diagnostic(6, 0, 0x7B9, "027e00"),
    _diagnostic(7, 0, 0x7B9, "037f2231"),
    _frames(21, 0, _stock(0)),
    _diagnostic(22, 128, 0x7B9, "025003"),
    _diagnostic(23, 192, 0x7B9, "026803"),
    _diagnostic(24, 2, 0x7B9, "026803"),
    _diagnostic(25, 2, 0x7B1, "021003", service="sendcan"),
    _diagnostic(26, 0, 0x7B1, "021003"),
  ]
  diagnostics = audit_kick_preflight(events)["aprk_diagnostics"]
  assert diagnostics["before_active_safety"] == {
    "host_requests": {"read_data": 1, "tester_present": 1},
    "native_responses": {"read_data": 1, "tester_present": 1, "negative": 1},
  }
  assert diagnostics["active_safety"] == {"host_requests": {}, "native_responses": {}}


def test_active_host_diagnostics_are_classified_separately_from_native_replies():
  controls = [
    ("extended_session", "021003", "025003"),
    ("disable_communication", "03280301", "026803"),
    ("enable_communication", "03280001", "026800"),
    ("default_session", "021001", "025001"),
  ]
  events = _boot()
  for i, (_, request, response) in enumerate(controls):
    stamp = 22 + i * 2
    events.extend([
      _diagnostic(stamp, 0, 0x7B1, request, service="sendcan"),
      _diagnostic(stamp + 1, 0, 0x7B9, response),
    ])
  assert audit_kick_preflight(events)["aprk_diagnostics"]["active_safety"] == {
    "host_requests": {kind: 1 for kind, _, _ in controls},
    "native_responses": {kind: 1 for kind, _, _ in controls},
  }
