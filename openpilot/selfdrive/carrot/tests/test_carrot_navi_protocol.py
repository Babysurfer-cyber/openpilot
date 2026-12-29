"""Real WebSocket v2 navigation sessions reach the native typed control parser."""
import asyncio
import json
from contextlib import asynccontextmanager
from pathlib import Path
from types import SimpleNamespace

from aiohttp import WSMsgType
from aiohttp.test_utils import TestClient, TestServer
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.carrot import carrot_navi as protocol
from openpilot.selfdrive.carrot.carrot_navi_cereal import build_carrot_navi_payload
from openpilot.selfdrive.carrot.carrot_navi_control import parse_carrot_navi_control


JSON_NAMES = (
  "vehicle", "guidance_current", "guidance_next", "lane_current", "lane_ahead", "speed",
  "traffic_signal", "crossroad", "route", "navigation_status", "app_status", "camera_state", "composition_state",
)
IMAGE_NAMES = (
  "tbt_current_compact", "tbt_current_full", "tbt_next", "traffic_signal", "lane_top", "lane_bottom",
  "safety_primary", "safety_secondary", "safety_section", "crossroad_minimized", "crossroad_expanded",
  "center_tbt_icon", "center_tbt_text", "center_tbt_fee",
)
CATALOG = tuple(("json", name) for name in JSON_NAMES) + tuple(("image", name) for name in IMAGE_NAMES) + (("render", "map_main"),)


@pytest.mark.parametrize('targets', [
  (("192.168.50.154", "192.168.50.255"),),
  (("192.168.50.154", "192.168.50.255"), ("10.0.0.8", "10.0.0.255")),
])
def test_navigation_discovery_preserves_carrotman_udp_destination(monkeypatch, targets):
  """CarrotMan treats a missing port as zero on the shared discovery channel."""
  sockets = []

  class Datagram:
    def __init__(self, family, kind):
      assert family == protocol.socket.AF_INET and kind == protocol.socket.SOCK_DGRAM
      self.options = []
      self.bound = self.sent = None
      self.closed = False
      sockets.append(self)

    def setsockopt(self, *option):
      self.options.append(option)

    def bind(self, address):
      self.bound = address

    def sendto(self, body, address):
      self.sent = json.loads(body), address

    def close(self):
      self.closed = True

  monkeypatch.setattr(protocol, 'discovery_targets', lambda _: targets)
  monkeypatch.setattr(protocol.socket, 'socket', Datagram)
  protocol.CarrotNaviDiscoveryBeacon().broadcast_once()

  assert len(sockets) == len(targets)
  for sock, (source_ip, broadcast_ip) in zip(sockets, targets, strict=True):
    payload, destination = sock.sent
    assert payload['ip'] == source_ip and payload['navi_debug'] == 0
    assert payload.get('port', 0) == 7706
    assert destination == (broadcast_ip, 7705)
    assert sock.bound == (source_ip, 0) and sock.closed
    assert (protocol.socket.SOL_SOCKET, protocol.socket.SO_BROADCAST, 1) in sock.options
  assert protocol.DEFAULT_PORT == 7714


def requirements():
  return {
    "type": "requirements_query", "protocol_version": 2, "catalog_revision": 1,
    "timestamp_ms": 1_783_920_000_000, "app_version": "11.2.3.3740",
    "limits": {"max_binary_frame_bytes": 8 * 1024 * 1024, "max_total_bitrate_kbps": 12_000},
    "streams": [{"kind": kind, "name": name, "schema_version": 1} for kind, name in CATALOG],
  }


def update(manifest, name, value, *, sequence=1, present=True, reason="source_absent", **changes):
  stream = next(item for item in manifest["streams"] if item["kind"] == "json" and item["name"] == name)
  result = {
    "type": "item_update", "protocol_version": 2, "session_id": manifest["session_id"],
    "manifest_revision": manifest["revision"], "schema_version": 1,
    "kind": "json", "name": name, "stream_handle": stream["stream_handle"],
    "sequence": sequence, "source_timestamp_ms": 1_783_920_000_000,
    "sent_at_ms": 1_783_920_000_001, "present": present, "value": value,
  }
  if not present:
    result["reason"] = reason
  result.update(changes)
  return result


async def until(predicate):
  async def wait():
    while not predicate():
      await asyncio.sleep(.001)
  await asyncio.wait_for(wait(), timeout=2.)


@asynccontextmanager
async def receiver_client():
  receiver = protocol.CarrotNaviReceiver()
  client = TestClient(TestServer(protocol.create_app(receiver)))
  try:
    await client.start_server()
    yield receiver, client
  finally:
    await client.close()


async def negotiate(client):
  control = await client.ws_connect("/api/navi/ws/v2/control/11.2.3.3740")
  await control.send_json(requirements())
  manifest = await control.receive_json(timeout=2.)
  assert manifest["type"] == "subscription_manifest"
  await control.send_json({
    "type": "manifest_applied", "protocol_version": 2, "session_id": manifest["session_id"],
    "revision": manifest["revision"], "timestamp_ms": 1_783_920_000_010,
  })
  return control, manifest


async def renegotiate(control):
  await control.send_json(requirements())
  return await control.receive_json(timeout=2.)


async def open_item(client, manifest, name):
  return await client.ws_connect(f"/api/navi/ws/v2/json/{manifest['session_id']}/{name}")


async def send_item(receiver, socket, message):
  count = receiver.health()["received_count"]
  await socket.send_json(message)
  await until(lambda: receiver.health()["received_count"] > count)


def typed_control(receiver, *, publish_ns=None):
  payload = build_carrot_navi_payload(receiver.cereal_snapshot(), publish_mono_ns=publish_ns)
  event = log.Event.new_message(valid=True)
  event.init("carrotNavi")
  event.carrotNavi = payload
  with log.Event.from_bytes(event.to_bytes()) as received:
    return received.carrotNavi.to_dict(), parse_carrot_navi_control(received.carrotNavi)


async def rejected(socket, *, code="json_stream_error"):
  error = await socket.receive_json(timeout=2.)
  assert error["type"] == "protocol_error"
  assert error["protocol_version"] == 2
  assert error["code"] == code
  closing = await socket.receive(timeout=2.)
  assert closing.type in (WSMsgType.CLOSE, WSMsgType.CLOSED)
  return error


def test_websocket_manifest_has_complete_catalog_with_json_and_cluster_media_subscriptions():
  # ms-xy1.0: ms-xy subscribed to JSON only. carrot-wip's cluster and web map consume the media streams (all images
  # except lane_top, and the rendered map), so they stay enabled here.
  async def scenario():
    async with receiver_client() as (receiver, client):
      _, manifest = await negotiate(client)
      streams = manifest["streams"]
      assert manifest["protocol_version"] == 2 and manifest["revision"] >= 1
      assert 8 <= len(manifest["session_id"]) <= 64
      assert len(streams) == 28
      assert {(item["kind"], item["name"]) for item in streams} == set(CATALOG)
      assert len({item["stream_handle"] for item in streams}) == 28
      assert all(item["stream_handle"] > 0 and item["schema_version"] == 1 for item in streams)
      expected = ({("json", name) for name in JSON_NAMES} | {("image", name) for name in IMAGE_NAMES if name != "lane_top"}
                  | {("render", "map_main")})
      assert {(item["kind"], item["name"]) for item in streams if item["enabled"]} == expected
      for item in streams:
        if item["kind"] == "json":
          assert item["params"]["delivery_mode"] == "on_change_with_heartbeat"
          assert item["params"]["interval_ms"] == 1000
      # Negotiated only: the session is open, but it is no navigation connection before the first item.
      health = await (await client.get("/health")).json()
      assert health["control_connected"] and health["session_id"] == manifest["session_id"]
      assert not health["connected"] and not receiver.cereal_snapshot()["connected"]
      socket = await open_item(client, manifest, "speed")
      await send_item(receiver, socket, update(manifest, "speed", {"road_limit_kph": 80}))
      health = await (await client.get("/health")).json()
      assert health["connected"] and receiver.cereal_snapshot()["connected"] and receiver.dashboard_snapshot()["connected"]
  asyncio.run(scenario())


@pytest.mark.parametrize("defect", ("missing", "duplicate", "schema", "revision"))
def test_incomplete_or_unsupported_catalog_cannot_create_a_session(defect):
  async def scenario():
    async with receiver_client() as (receiver, client):
      control = await client.ws_connect("/api/navi/ws/v2/control/11.2.3.3740")
      query = requirements()
      if defect == "missing":
        query["streams"].pop()
      elif defect == "duplicate":
        query["streams"][-1] = dict(query["streams"][0])
      elif defect == "schema":
        query["streams"][0]["schema_version"] = 2
      else:
        query["catalog_revision"] = 2
      await control.send_json(query)
      error = await control.receive_json(timeout=2.)
      assert error["type"] == "protocol_error" and error["code"] == "invalid_control_message"
      assert receiver.cereal_snapshot()["session_id"] == ""
      await control.send_json(requirements())
      assert (await control.receive_json(timeout=2.))["type"] == "subscription_manifest"
  asyncio.run(scenario())


def test_all_json_item_streams_reach_native_cereal_and_navigation_control():
  async def scenario():
    values = {
      "vehicle": {"lat": 37.5, "lon": 127.1, "heading_deg": 92., "speed_kph": 57.5, "road_name": "판교로"},
      "guidance_current": {"distance_m": 120, "turn_type": 12, "main_text": "판교", "near_direction": "서울", "far_direction": "부산"},
      "guidance_next": {"distance_m": 450, "turn_type": 1, "main_text": "다음 안내"},
      "lane_current": {"count": 3, "current_lane": 1, "available": [0, 1, 1], "road_category": 1},
      "lane_ahead": [{"count": 2, "distance_m": 500, "available": [1, 0]}],
      "speed": {"current_kph": 57.5, "road_limit_kph": 80,
                "sdi": {"type": 7, "distance_m": 210, "speed_limit_kph": 60},
                "sdi_secondary": {"type": 22, "distance_m": 350, "speed_limit_kph": 30},
                "section": {"active": True, "speed_limit_kph": 70, "remaining_distance_m": 1000.}},
      "traffic_signal": {"visible": True, "distance_m": 85, "source": "its", "lights": {"red": {"on": True, "remain_sec": 7}}},
      "crossroad": {"visible": True, "distance_m": 85, "image_code": 12},
      "route": {"remain_distance_m": 1500, "remain_time_sec": 180,
                "polyline": [{"lat": 37.5, "lon": 127.1}, {"lat": 37.51, "lon": 127.11}]},
      "navigation_status": {"mode": "guidance", "guidance_active": True, "off_route": False, "route_present": True},
      "app_status": {"foreground": True}, "camera_state": {}, "composition_state": {},
    }
    async with receiver_client() as (receiver, client):
      _, manifest = await negotiate(client)
      for name in JSON_NAMES:
        socket = await open_item(client, manifest, name)
        await send_item(receiver, socket, update(manifest, name, values[name]))
      assert receiver.health()["received_count"] == 13
      payload, parsed = typed_control(receiver)
      assert parsed is not None and parsed.session_id == manifest["session_id"]
      assert parsed.vehicle.present and (parsed.vehicle.latitude, parsed.vehicle.longitude) == (37.5, 127.1)
      assert parsed.vehicle.speed_kph == 57.5 and parsed.vehicle.road_name == "판교로"
      assert parsed.current.present and (parsed.current.distance_m, parsed.current.turn_type) == (120, 12)
      assert parsed.current.main_text == "판교" and parsed.next.distance_m == 450
      assert parsed.speed.present and parsed.speed.road_limit_kph == 80
      assert parsed.speed.sdi_present and (parsed.speed.sdi_type, parsed.speed.sdi_distance_m, parsed.speed.sdi_speed_limit_kph) == (7, 210, 60)
      assert payload["speed"]["secondarySdiPresent"] and payload["speed"]["secondarySdiType"] == 22
      assert not parsed.speed.secondary_sdi_present and parsed.speed.secondary_sdi_type == -1
      assert parsed.speed.section_active and parsed.speed.section_remaining_distance_m == 1000
      assert parsed.route.present and parsed.route.polyline == ((37.5, 127.1), (37.51, 127.11))
      assert parsed.traffic.present and parsed.traffic.lamp == "red" and parsed.traffic.remain_sec == 7
      assert parsed.guidance_active and not parsed.off_route and parsed.road_category == 1
      assert payload["laneAhead"][0]["count"] == 2 and payload["crossroad"]["imageCode"] == 12
  asyncio.run(scenario())


@pytest.mark.parametrize("name", ("speed", "guidance_current", "route", "traffic_signal"))
def test_explicit_absence_removes_previous_typed_value_without_reusing_it(name):
  async def scenario():
    async with receiver_client() as (receiver, client):
      _, manifest = await negotiate(client)
      socket = await open_item(client, manifest, name)
      await send_item(receiver, socket, update(manifest, name, {"road_limit_kph": 80, "distance_m": 120, "visible": True}))
      await send_item(receiver, socket, update(manifest, name, None, sequence=2, present=False))
      snapshot = receiver.cereal_snapshot()["items"][name]
      assert not snapshot["present"] and snapshot["value"] is None and snapshot["sequence"] == 2
      _, parsed = typed_control(receiver)
      item = {"speed": parsed.speed, "guidance_current": parsed.current, "route": parsed.route, "traffic_signal": parsed.traffic}[name]
      assert not item.present and item.sequence == 2
      if name == "speed":
        assert item.road_limit_kph is None and not item.sdi_present
      elif name == "guidance_current":
        assert item.distance_m == 0 and item.turn_type == -1
      elif name == "route":
        assert item.polyline == ()
      else:
        assert item.lamp == "" and not item.visible
  asyncio.run(scenario())


@pytest.mark.parametrize("sequence", (-1, True, "invalid", "2", 1.5, 2 ** 64, 0, 1))
def test_invalid_or_repeated_item_sequence_is_rejected_without_mutating_navigation(sequence):
  async def scenario():
    async with receiver_client() as (receiver, client):
      _, manifest = await negotiate(client)
      socket = await open_item(client, manifest, "speed")
      await send_item(receiver, socket, update(manifest, "speed", {"road_limit_kph": 80}))
      count = receiver.health()["received_count"]
      await socket.send_json(update(manifest, "speed", {"road_limit_kph": 30}, sequence=sequence))
      await rejected(socket)
      assert receiver.health()["received_count"] == count
      assert typed_control(receiver)[1].speed.road_limit_kph == 80
      replacement = await open_item(client, manifest, "speed")
      await send_item(receiver, replacement, update(manifest, "speed", {"road_limit_kph": 60}, sequence=2))
      assert typed_control(receiver)[1].speed.road_limit_kph == 60
  asyncio.run(scenario())


@pytest.mark.parametrize("defect", ("session", "revision", "handle", "absent_value", "absent_reason", "missing_value"))
def test_mismatched_envelopes_and_malformed_tombstones_do_not_replace_valid_data(defect):
  async def scenario():
    async with receiver_client() as (receiver, client):
      _, manifest = await negotiate(client)
      socket = await open_item(client, manifest, "speed")
      await send_item(receiver, socket, update(manifest, "speed", {"road_limit_kph": 80}))
      bad = update(manifest, "speed", {"road_limit_kph": 30}, sequence=2)
      if defect == "session":
        bad["session_id"] = "obsolete-session"
      elif defect == "revision":
        bad["manifest_revision"] += 1
      elif defect == "handle":
        bad["stream_handle"] = 999
      elif defect == "absent_value":
        bad.update(present=False, reason="source_absent")
      elif defect == "absent_reason":
        bad.update(present=False, value=None)
      else:
        del bad["value"]
      await socket.send_json(bad)
      await rejected(socket)
      assert typed_control(receiver)[1].speed.road_limit_kph == 80
  asyncio.run(scenario())


def test_control_close_invalidates_items_and_reconnect_uses_a_fresh_session():
  async def scenario():
    async with receiver_client() as (receiver, client):
      control, first = await negotiate(client)
      old = await open_item(client, first, "speed")
      await send_item(receiver, old, update(first, "speed", {"road_limit_kph": 80}, sequence=100))
      await control.close()
      await until(lambda: not receiver.cereal_snapshot()["connected"])
      assert receiver.cereal_snapshot()["session_id"] == ""
      assert typed_control(receiver)[1] is None
      _, second = await negotiate(client)
      assert second["session_id"] != first["session_id"]
      assert typed_control(receiver)[1] is None
      socket = await open_item(client, second, "speed")
      await send_item(receiver, socket, update(second, "speed", {"road_limit_kph": 60}, sequence=1))
      await old.send_json(update(first, "speed", {"road_limit_kph": 30}, sequence=101))
      await rejected(old)
      assert typed_control(receiver)[1].speed.road_limit_kph == 60
  asyncio.run(scenario())


def test_second_phone_cannot_replace_active_control_owner_or_its_session():
  async def scenario():
    async with receiver_client() as (receiver, client):
      _, manifest = await negotiate(client)
      socket = await open_item(client, manifest, "speed")
      await send_item(receiver, socket, update(manifest, "speed", {"road_limit_kph": 80}))
      challenger = await client.ws_connect("/api/navi/ws/v2/control/other-phone")
      await challenger.send_json(requirements())
      await rejected(challenger, code="receiver_busy")
      assert receiver.cereal_snapshot()["connected"]
      assert typed_control(receiver)[1].session_id == manifest["session_id"]
      assert typed_control(receiver)[1].speed.road_limit_kph == 80
  asyncio.run(scenario())


def test_pending_second_control_socket_cannot_keep_disconnected_owners_data_alive():
  async def scenario():
    async with receiver_client() as (receiver, client):
      owner, manifest = await negotiate(client)
      socket = await open_item(client, manifest, "speed")
      await send_item(receiver, socket, update(manifest, "speed", {"road_limit_kph": 80}))
      pending = await client.ws_connect("/api/navi/ws/v2/control/pending-phone")
      await owner.close()
      await until(lambda: not receiver.cereal_snapshot()["connected"])
      assert receiver.cereal_snapshot()["session_id"] == ""
      assert typed_control(receiver)[1] is None
      await pending.send_json(requirements())
      next_manifest = await pending.receive_json(timeout=2.)
      assert next_manifest["type"] == "subscription_manifest"
      assert next_manifest["session_id"] != manifest["session_id"]
      assert typed_control(receiver)[1] is None
  asyncio.run(scenario())


def test_session_without_data_is_not_connected_and_is_asked_to_reconnect(monkeypatch):
  monkeypatch.setattr(protocol, "FIRST_ITEM_TIMEOUT_S", .1)

  async def scenario():
    async with receiver_client() as (receiver, client):
      logged = []
      receiver.item_log = lambda event, fields: logged.append((event, fields))
      control, empty = await negotiate(client)
      assert not receiver.cereal_snapshot()["connected"] and typed_control(receiver)[1] is None
      closing = await control.receive(timeout=2.)
      assert closing.type == WSMsgType.CLOSE and closing.data == 1012
      await until(lambda: not receiver.health()["control_connected"])
      assert ("carrot_navi_stream_error", {"name": "control", "error": "no navigation data after manifest"}) in logged
      # The phone comes back with a fresh session and its data makes the connection.
      control, manifest = await negotiate(client)
      assert manifest["session_id"] != empty["session_id"]
      socket = await open_item(client, manifest, "speed")
      await send_item(receiver, socket, update(manifest, "speed", {"road_limit_kph": 60}))
      assert receiver.cereal_snapshot()["connected"] and typed_control(receiver)[1].speed.road_limit_kph == 60
      # Only the start is watched: a session that had data stays open while its streams are quiet.
      await asyncio.sleep(.3)
      assert not control.closed and receiver.cereal_snapshot()["connected"]
  asyncio.run(scenario())


def test_new_manifest_on_the_same_socket_restarts_the_wait_for_data(monkeypatch):
  monkeypatch.setattr(protocol, "FIRST_ITEM_TIMEOUT_S", .4)
  monkeypatch.setattr(protocol, "SESSION_CHANGE_HOLD_S", 0.)

  async def scenario():
    async with receiver_client() as (receiver, client):
      control, _ = await negotiate(client)
      await asyncio.sleep(.25)
      manifest = await renegotiate(control)
      assert not receiver.cereal_snapshot()["connected"]
      await asyncio.sleep(.25)  # longer than the first wait would have allowed
      assert receiver.health()["control_connected"]
      socket = await open_item(client, manifest, "speed")
      await send_item(receiver, socket, update(manifest, "speed", {"road_limit_kph": 70}))
      await asyncio.sleep(.3)
      assert receiver.cereal_snapshot()["connected"] and not control.closed
      # A malformed item is no data.
      manifest = await renegotiate(control)
      bad = await open_item(client, manifest, "speed")
      await bad.send_json(update(manifest, "speed", {"road_limit_kph": 70}, kind="image"))
      await rejected(bad)
      assert not receiver.cereal_snapshot()["connected"]
      assert (await control.receive(timeout=2.)).data == 1012
  asyncio.run(scenario())


def test_session_change_while_sending_keeps_the_connection_for_a_moment_only(monkeypatch):
  monkeypatch.setattr(protocol, "SESSION_CHANGE_HOLD_S", .3)

  async def scenario():
    async with receiver_client() as (receiver, client):
      control, first = await negotiate(client)
      socket = await open_item(client, first, "speed")
      await send_item(receiver, socket, update(first, "speed", {"road_limit_kph": 80}))
      second = await renegotiate(control)
      # Connected as before, but nothing of the old session is left.
      assert receiver.cereal_snapshot()["connected"] and receiver.cereal_snapshot()["items"] == {}
      parsed = typed_control(receiver)[1]
      assert parsed.session_id == second["session_id"] and not parsed.speed.present
      # A phone that keeps asking without ever sending does not extend it.
      await asyncio.sleep(.2)
      await renegotiate(control)
      await until(lambda: not receiver.cereal_snapshot()["connected"])
      assert receiver.health()["control_connected"]
      # A closed connection ends it at once.
      manifest = await renegotiate(control)
      socket = await open_item(client, manifest, "speed")
      await send_item(receiver, socket, update(manifest, "speed", {"road_limit_kph": 70}))
      await renegotiate(control)
      assert receiver.cereal_snapshot()["connected"]
      await control.close()
      await until(lambda: not receiver.health()["control_connected"])
      assert not receiver.cereal_snapshot()["connected"]
      await negotiate(client)
      assert not receiver.cereal_snapshot()["connected"]
  asyncio.run(scenario())


def test_local_receipt_expiry_is_not_extended_by_fresh_publishes_and_preserves_wire_sequence(monkeypatch):
  clock = SimpleNamespace(ns=10_000_000_000)
  monkeypatch.setattr(protocol.time, "monotonic_ns", lambda: clock.ns)

  async def scenario():
    async with receiver_client() as (receiver, client):
      _, manifest = await negotiate(client)
      socket = await open_item(client, manifest, "speed")
      await send_item(receiver, socket, update(manifest, "speed", {"road_limit_kph": 80, "sdi": {"type": 7}}, sequence=8))
      for age_s in (1., 2., 2.999):
        clock.ns = 10_000_000_000 + int(age_s * 1e9)
        if age_s == 1.:
          vehicle = await open_item(client, manifest, "vehicle")
          await send_item(receiver, vehicle, update(manifest, "vehicle", {"lat": 37.5, "lon": 127.1}))
        payload, parsed = typed_control(receiver, publish_ns=clock.ns)
        assert parsed.speed.present and parsed.speed.road_limit_kph == 80
        assert payload["speed"]["meta"]["receivedMonoTimeNanos"] == 10_000_000_000
      original_generation = receiver.cereal_snapshot()["generation"]
      clock.ns = 13_001_000_000
      payload, parsed = typed_control(receiver, publish_ns=clock.ns)
      assert payload["connected"] and not parsed.speed.present and parsed.speed.road_limit_kph is None
      assert not parsed.speed.sdi_present and parsed.speed.sequence == 8
      assert parsed.vehicle.present  # Each item expires from its own receipt.
      expired = receiver.cereal_snapshot()
      assert expired["generation"] > original_generation
      assert expired["items"]["speed"]["value"] is None
      assert receiver.cereal_snapshot()["generation"] == expired["generation"]
      # The next app packet increments the original wire sequence, even though
      # the receiver emitted an absence when the previous local receipt aged out.
      await send_item(receiver, socket, update(manifest, "speed", {"road_limit_kph": 60}, sequence=9))
      assert typed_control(receiver)[1].speed.road_limit_kph == 60
  asyncio.run(scenario())

def test_optional_route_traffic_sections_survive_websocket_and_cereal_roundtrip():
  async def scenario():
    async with receiver_client() as (receiver, client):
      control, manifest = await negotiate(client)
      route_ws = await open_item(client, manifest, "route")
      status_ws = await open_item(client, manifest, "navigation_status")
      await send_item(receiver, status_ws, update(manifest, "navigation_status", {
        "guidance_active": True, "off_route": False, "route_present": True,
      }))
      await send_item(receiver, route_ws, update(manifest, "route", {
        "total_distance_m": 20_000, "remain_distance_m": 12_600,
        "traffic_source": "naver_route",
        "traffic_sections": [
          {"start_distance_m": 0, "length_m": 5000, "congestion": "good"},
          {"start_distance_m": 5000, "length_m": 3000, "congestion": "bad"},
          {"start_distance_m": 8000, "length_m": 4000, "congestion": "very_bad"},
          {"start_distance_m": 12000, "length_m": 8000, "congestion": "good"},
        ],
      }))
      raw, parsed = typed_control(receiver)
      assert parsed is not None and parsed.guidance_active
      assert raw["route"]["trafficPresent"] is True
      assert raw["route"]["trafficSections"] == [
        {"startDistanceM": 0, "lengthM": 5000, "congestionCode": 1},
        {"startDistanceM": 5000, "lengthM": 3000, "congestionCode": 2},
        {"startDistanceM": 8000, "lengthM": 4000, "congestionCode": 3},
        {"startDistanceM": 12000, "lengthM": 8000, "congestionCode": 1},
      ]
      # A fresh reroute without traffic must immediately clear old colors.
      await send_item(receiver, route_ws, update(manifest, "route", {
        "total_distance_m": 25_000, "remain_distance_m": 18_000,
      }, sequence=2))
      raw, parsed = typed_control(receiver)
      assert parsed is not None and parsed.route.present
      assert raw["route"]["trafficPresent"] is False
      assert raw["route"]["trafficSections"] == []
      await control.close()
  asyncio.run(scenario())


def test_invalid_route_traffic_is_not_published_as_live_congestion():
  async def scenario():
    async with receiver_client() as (receiver, client):
      control, manifest = await negotiate(client)
      route_ws = await open_item(client, manifest, "route")
      await send_item(receiver, route_ws, update(manifest, "route", {
        "total_distance_m": 20_000, "remain_distance_m": 15_000,
        "traffic_sections": [
          {"start_distance_m": 1000, "length_m": 3000, "congestion": "good"},
          {"start_distance_m": 2000, "length_m": 3000, "congestion": "very_bad"},
        ],
      }))
      raw, _ = typed_control(receiver)
      assert raw["route"]["trafficPresent"] is False
      assert raw["route"]["trafficSections"] == []
      await control.close()
  asyncio.run(scenario())



def test_safe_preview_explicit_marker_and_invalid_provenance():
  def record(value):
    return {"present": True, "value": value, "sequence": 1,
            "received_mono_ns": 1_000_000_000}
  route = {"safe_guidance_ahead": True, "source": "naver_safe_guidance_ahead",
           "traffic_source": "naver_traffic_status", "total_distance_m": 1000,
           "remain_distance_m": 800, "moved_distance_m": 200,
           "traffic_sections": [{"start_distance_m": 400, "length_m": 200, "congestion": "bad"}]}
  status = {"mode": "guidance", "guidance_active": True,
            "off_route": False, "route_present": False}
  vehicle = {"lat": 37.0, "lon": 127.0, "virtual_gps": False}
  snapshot = {"connected": True, "session_id": "safe", "items": {
    "route": record(route), "navigation_status": record(status), "vehicle": record(vehicle)}}
  payload = build_carrot_navi_payload(snapshot)
  assert payload["route"]["safeGuidanceAhead"] is True
  assert payload["route"]["trafficPresent"] is True
  assert payload["navigationStatus"]["routePresent"] is False
  for key, bad in (("source", "other"), ("traffic_source", "none"),
                   ("moved_distance_m", 199), ("safe_guidance_ahead", False)):
    original = route[key]
    route[key] = bad
    assert build_carrot_navi_payload(snapshot)["route"]["trafficPresent"] is False
    route[key] = original
  vehicle["virtual_gps"] = True
  assert build_carrot_navi_payload(snapshot)["route"]["trafficPresent"] is False
  vehicle["virtual_gps"] = False
  status["mode"] = "simulation"
  assert build_carrot_navi_payload(snapshot)["route"]["trafficPresent"] is False


@pytest.mark.parametrize("trusted_target", (80., 110.))
def test_safe_preview_websocket_and_native_cereal_drive_one_shot_cap(trusted_target):
  import time

  from openpilot.selfdrive.carrot.route_congestion_cruise import RouteCongestionCruiseCap

  class NaviSM(dict):
    seen = alive = valid = {"carrotNavi": True}

  async def scenario():
    async with receiver_client() as (receiver, client):
      control, manifest = await negotiate(client)
      for name, value in (
        ("vehicle", {"lat": 37., "lon": 127., "virtual_gps": False}),
        ("navigation_status", {"mode": "guidance", "guidance_active": True,
                               "off_route": False, "route_present": False}),
      ):
        socket = await open_item(client, manifest, name)
        await send_item(receiver, socket, update(manifest, name, value))

      route_socket = await open_item(client, manifest, "route")
      cap = RouteCongestionCruiseCap()

      def evaluate(target=110., *, clear=trusted_target, manual=False, stale_status=False):
        event = log.Event.new_message(valid=True)
        event.init("carrotNavi")
        payload = build_carrot_navi_payload(receiver.cereal_snapshot())
        if stale_status:
          payload["navigationStatus"]["meta"]["receivedMonoTimeNanos"] -= 4_000_000_000
        event.carrotNavi = payload
        with log.Event.from_bytes(event.to_bytes()) as received:
          nav = received.carrotNavi
          assert nav.route.safeGuidanceAhead and nav.route.trafficPresent
          assert not nav.navigationStatus.routePresent
          now = time.monotonic()
          sm = NaviSM(carrotNavi=nav)
          sm.recv_time = {"carrotNavi": now}
          return cap.update(target, 100., sm, engaged=True, manual_speed_change=manual,
                            clear_target_kph=clear, now_s=now)

      async def action(sequence, progress, target=110., **conditions):
        await send_item(receiver, route_socket, update(manifest, "route", {
          "safe_guidance_ahead": True, "source": "naver_safe_guidance_ahead",
          "traffic_source": "naver_traffic_status", "total_distance_m": 1000,
          "remain_distance_m": 1000 - progress, "moved_distance_m": progress,
          "traffic_sections": [
            {"start_distance_m": 0, "length_m": 300, "congestion": "good"},
            {"start_distance_m": 300, "length_m": 200, "congestion": "very_bad"},
            {"start_distance_m": 500, "length_m": 300, "congestion": "bad"},
            {"start_distance_m": 800, "length_m": 200, "congestion": "good"},
          ],
        }, sequence=sequence))
        return evaluate(target, **conditions)

      # SafeGuiding uses the same two distinct-message confirmation as a route.
      assert await action(1, 100) == (110., "")
      assert evaluate() == (110., "")
      assert evaluate() == (110., "")
      assert await action(2, 110) == (70., "jam")
      assert await action(3, 120) == (110., "")  # No sticky cap after one action.
      sequences = iter(range(4, 200))
      for progress in range(130, 500, 10):
        assert await action(next(sequences), progress, 70.) == (70., "")

      # No jam -> slow restoration for manual input, an unknown/nonfinite
      # trusted target, or stale navigation. None may consume the return.
      assert await action(next(sequences), 500, 70., manual=True) == (70., "")
      assert await action(next(sequences), 510, 70., clear=None) == (70., "")
      assert await action(next(sequences), 520, 70., clear=float("nan")) == (70., "")
      assert await action(next(sequences), 530, 70., stale_status=True) == (70., "")
      assert await action(next(sequences), 540, 70.) == (70., "")
      assert evaluate(70.) == (70., "")
      slow_target = min(trusted_target, 90.)
      assert await action(next(sequences), 550, 70.) == (slow_target, "slow_restore")
      assert await action(next(sequences), 560, 100.) == (100., "")
      for progress in range(570, 800, 10):
        assert await action(next(sequences), progress, slow_target) == (slow_target, "")

      # After leaving slow traffic, restore only the supplied trusted target;
      # repeat reads of one message and later observations never restore twice.
      assert await action(next(sequences), 800, slow_target) == (slow_target, "")
      assert evaluate(slow_target) == (slow_target, "")
      assert await action(next(sequences), 810, slow_target) == (trusted_target, "clear")
      assert await action(next(sequences), 820, 95.) == (95., "")
      await control.close()

  asyncio.run(scenario())


# ───────────── route/status diagnostics: why SafeGuiding congestion disappears ─────────────

SAFE_STATUS = {"mode": "guidance", "guidance_active": True, "off_route": False, "route_present": False}


def safe_route(progress=100, sections=True):
  value = {"safe_guidance_ahead": True, "source": "naver_safe_guidance_ahead",
           "traffic_source": "naver_traffic_status", "total_distance_m": 1000,
           "remain_distance_m": 1000 - progress, "moved_distance_m": progress}
  if sections:
    value["traffic_sections"] = [{"start_distance_m": 0, "length_m": 1000, "congestion": "bad"}]
  return value


def recording(receiver):
  events = []
  receiver.item_log = lambda event, fields: events.append((event, dict(fields)))
  return events


def test_route_and_status_diagnostics_are_logged_on_state_changes_only():
  async def scenario():
    async with receiver_client() as (receiver, client):
      events = recording(receiver)
      control, manifest = await negotiate(client)
      status_ws = await open_item(client, manifest, "navigation_status")
      route_ws = await open_item(client, manifest, "route")
      speed_ws = await open_item(client, manifest, "speed")
      await send_item(receiver, status_ws, update(manifest, "navigation_status", SAFE_STATUS))
      for sequence in range(1, 21):  # 20 identical-state route updates: one event
        await send_item(receiver, route_ws, update(manifest, "route", safe_route(100 + sequence), sequence=sequence))
      await send_item(receiver, speed_ws, update(manifest, "speed", {"road_limit_kph": 80}))  # not a logged item
      await send_item(receiver, route_ws, update(manifest, "route", safe_route(130, sections=False), sequence=21))
      items = [fields for event, fields in events if event == "carrot_navi_item"]
      assert [(f["name"], f["cause"]) for f in items] == [
        ("navigation_status", "update"), ("route", "update"), ("route", "update")]
      assert items[0]["mode"] == "guidance" and items[0]["route_present"] is False
      assert items[1]["safe_guidance_ahead"] and items[1]["traffic_sections"] and items[1]["sequence"] == 1
      assert items[2]["safe_guidance_ahead"] and not items[2]["traffic_sections"] and items[2]["gap_s"] is not None
      # No coordinates or road names: only presence, marker, source tag and section presence.
      assert all(set(f) <= {"name", "cause", "present", "sequence", "reason", "gap_s", "safe_guidance_ahead", "source",
                            "traffic_sections", "mode", "guidance_active", "off_route", "route_present"} for f in items)
      await control.close()
      await until(lambda: not receiver.cereal_snapshot()["connected"])
      causes = [(f["name"], f["cause"], f["present"]) for e, f in events if e == "carrot_navi_item"][3:]
      assert sorted(causes) == [("navigation_status", "control_disconnected", False), ("route", "control_disconnected", False)]
  asyncio.run(scenario())


def test_rejected_route_stream_and_expiry_reproduce_safe_congestion_loss_while_connected(monkeypatch):
  """A route stream the receiver closes (here a repeated sequence) is not reopened by itself: the last
  route expires after 3 s, SafeGuiding congestion disappears while the control session stays connected,
  and both steps are logged. The receiver never extends the old route."""
  clock = SimpleNamespace(ns=10_000_000_000)
  monkeypatch.setattr(protocol.time, "monotonic_ns", lambda: clock.ns)

  async def scenario():
    async with receiver_client() as (receiver, client):
      events = recording(receiver)
      control, manifest = await negotiate(client)
      sockets = {}
      for name, value in (("vehicle", {"lat": 37., "lon": 127., "virtual_gps": False}),
                          ("navigation_status", SAFE_STATUS)):
        sockets[name] = await open_item(client, manifest, name)
        await send_item(receiver, sockets[name], update(manifest, name, value))
      route_ws = await open_item(client, manifest, "route")
      await send_item(receiver, route_ws, update(manifest, "route", safe_route(100), sequence=5))
      raw, _ = typed_control(receiver, publish_ns=clock.ns)
      assert raw["route"]["safeGuidanceAhead"] and raw["route"]["trafficPresent"] and raw["route"]["trafficSections"]

      await route_ws.send_json(update(manifest, "route", safe_route(110), sequence=5))
      await rejected(route_ws)
      assert ("carrot_navi_stream_error", {"name": "route", "error": "stale v2 sequence"}) in events

      clock.ns += 2_900_000_000  # still the last valid route
      raw, _ = typed_control(receiver, publish_ns=clock.ns)
      assert raw["route"]["trafficPresent"]
      # The app keeps sending its status and position: only the route stream is gone.
      for sequence, (name, value) in enumerate((("vehicle", {"lat": 37., "lon": 127., "virtual_gps": False}),
                                                ("navigation_status", SAFE_STATUS)), start=2):
        await send_item(receiver, sockets[name], update(manifest, name, value, sequence=sequence))
      clock.ns += 200_000_000  # 3.1 s after the last accepted route
      raw, parsed = typed_control(receiver, publish_ns=clock.ns)
      assert raw["connected"] and parsed is not None and parsed.guidance_active
      assert raw["navigationStatus"]["guidanceActive"] and not raw["navigationStatus"]["routePresent"]
      assert not raw["route"]["safeGuidanceAhead"] and not raw["route"]["trafficPresent"]
      assert raw["route"]["trafficSections"] == []
      expired = [f for e, f in events if e == "carrot_navi_item" and f["cause"] == "expired"]
      assert len(expired) == 1 and expired[0]["name"] == "route" and not expired[0]["present"]
      assert expired[0]["reason"] == "expired" and expired[0]["gap_s"] == 3.1 and expired[0]["sequence"] == 5
      await control.close()
  asyncio.run(scenario())


def test_traffic_events_ride_in_navigation_status_and_never_reach_control():
  """The collector's list arrives inside navigation_status (no new catalog item), survives the
  WebSocket and cereal round trip, and an older APK without it publishes an empty, invalid list."""
  fixture = json.loads((Path(__file__).parent / "fixtures" / "traffic_events_collector_v1.jsonl").read_text(encoding="utf-8").splitlines()[0])
  status = {"mode": "guidance", "guidance_active": True, "off_route": False, "route_present": True}

  async def scenario():
    async with receiver_client() as (receiver, client):
      control, manifest = await negotiate(client)
      status_ws = await open_item(client, manifest, "navigation_status")
      vehicle_ws = await open_item(client, manifest, "vehicle")
      await send_item(receiver, vehicle_ws, update(manifest, "vehicle", {"lat": 37.5, "lon": 127.0, "virtual_gps": False}))
      await send_item(receiver, status_ws, update(manifest, "navigation_status", status))
      raw, parsed = typed_control(receiver)
      assert raw["trafficEvents"]["received"] is False and raw["trafficEvents"]["valid"] is False
      assert raw["trafficEvents"].get("events", []) == []
      without = parsed
      await send_item(receiver, status_ws, update(manifest, "navigation_status",
                                                  dict(status, traffic_events=fixture), sequence=2))
      raw, parsed = typed_control(receiver)
      events = raw["trafficEvents"]
      assert events["valid"] is True and events["path"] == "route"
      assert [(e["eventId"], e["category"], e["distanceM"]) for e in events["events"]] == [
        (101, 1, 700), (102, 2, 2500), (107, 4, 3500), (108, 5, 3750)]
      # Display only: the typed navigation control is identical with and without events.
      assert parsed == without
      await control.close()
  asyncio.run(scenario())
