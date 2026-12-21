"""Forward traffic events (돌발정보) from CarrotNM's navigation_status.traffic_events.

fixtures/traffic_events_collector_v1.jsonl is the exact JSON the APK collector
(io.carrot.naver.TrafficEvents, v132-traffic-events.1) produced in its desktop
harness against fake Naver classes: a mixed route list, the same list after
passing an event, SafeGuiding, the invalid states, a U-turn path, the 10-event
cap, a reroute and a cleared event. Synthetic coordinates, no recorded drives.
"""
import copy
import json
import os
import unittest  # noqa: TID251 -- standalone CI intentionally uses the standard library.
from pathlib import Path

from openpilot.selfdrive.carrot import navi_traffic_events as te
from openpilot.selfdrive.carrot.carrot_navi_cereal import CarrotNaviCerealPublisher, build_carrot_navi_payload

FIXTURES = [json.loads(line) for line in
            (Path(__file__).parent / "fixtures" / "traffic_events_collector_v1.jsonl").read_text(encoding="utf-8").splitlines()]
MIXED, MIXED_AFTER_PASS, SAFE, ROUTE_OFF, OFF_PATH, NOT_GUIDING, NO_PATH, ERROR, UTURN, CAPPED, REROUTED, CLEARED = FIXTURES

ROUTE_STATUS = {"mode": "guidance", "guidance_active": True, "off_route": False, "route_present": True}
SAFE_STATUS = {"mode": "guidance", "guidance_active": True, "off_route": False, "route_present": False}
VEHICLE = {"lat": 37.5, "lon": 127.0, "virtual_gps": False}


def snapshot(traffic_events=None, status=None, vehicle=None, *, connected=True, status_present=True):
  status = dict(ROUTE_STATUS if status is None else status)
  if traffic_events is not None:
    status["traffic_events"] = copy.deepcopy(traffic_events)
  def record(value, present=True):
    return {"present": present, "value": value if present else None, "sequence": 1,
            "received_mono_ns": 1_000_000_000, "reason": "" if present else "expired"}
  return {"connected": connected, "session_id": "s", "items": {
    "navigation_status": record(status, status_present), "vehicle": record(VEHICLE if vehicle is None else vehicle)}}


def events_of(*args, **kwargs):
  return build_carrot_navi_payload(snapshot(*args, **kwargs))["trafficEvents"]


class TestCategory(unittest.TestCase):
  def test_naver_codes_map_to_hud_categories(self):
    # (EventCode, restricted) -> category, following Naver's TrafficEvent.getIconType order:
    # public-transport notices first, then the restriction flag, then the code.
    table = {
      (1, False): te.ACCIDENT, (2, False): te.CONSTRUCTION, (3, False): te.DISASTER, (4, False): te.CEREMONY,
      (5, False): te.CONTROL, (10, False): te.DISASTER, (99, False): te.OTHER, (0, False): te.OTHER,
      (-1, False): te.OTHER, (12, False): te.OTHER,
      (1, True): te.CONTROL, (2, True): te.CONTROL, (4, True): te.CONTROL, (10, True): te.CONTROL,
    }
    for code in (6, 7, 8, 9, 11):
      table[(code, False)] = te.OTHER
      table[(code, True)] = te.OTHER
    for (code, restricted), category in table.items():
      self.assertEqual(te.category_for(code, restricted), category, (code, restricted))


class TestBuild(unittest.TestCase):
  def test_route_list_from_the_collector(self):
    events = events_of(MIXED)
    self.assertTrue(events["received"] and events["valid"] and events["meta"]["present"])
    self.assertEqual((events["reason"], events["path"], events["source"], events["collector"]),
                     ("ok", "route", "naver_route_accidents", "v132-traffic-events.1"))
    self.assertEqual([(e["eventId"], e["category"], e["distanceM"]) for e in events["events"]],
                     [(101, te.ACCIDENT, 700), (102, te.CONSTRUCTION, 2500), (107, te.CONTROL, 3500), (108, te.DISASTER, 3750)])
    self.assertEqual((events["onPathTotal"], events["aheadTotal"], events["passedCount"], events["unverifiedCount"],
                      events["expiredCount"], events["offPathCount"]), (9, 4, 1, 1, 1, 1))
    first, second, closed, disaster = events["events"]
    self.assertEqual((first["sectionLengthM"], first["updateTimeMillis"], first["eventCodeName"], first["roadName"],
                      first["description"]), (50, 1765599940000, "사고", "테스트로", "2차로 사고 처리 중"))
    # Fields the collector could not get stay empty: nothing is invented.
    self.assertEqual((first["startTimeMillis"], first["endTimeMillis"], first["title"]), (0, 0, ""))
    self.assertEqual((second["sectionLengthM"], second["startTimeMillis"], second["endTimeMillis"]),
                     (0, 1765513600000, 1765603600000))
    self.assertTrue(closed["restricted"])
    self.assertEqual((closed["eventCode"], closed["category"]), (1, te.CONTROL))
    self.assertEqual((disaster["eventSubCode"], disaster["eventSubCodeName"], disaster["updateTimeMillis"]),
                     (28, "호우특보", 0))

  def test_safe_guiding_list_and_route_fixtures(self):
    events = events_of(SAFE, SAFE_STATUS)
    self.assertTrue(events["valid"])
    self.assertEqual((events["path"], events["source"]), ("safe", "naver_safe_path_accidents"))
    self.assertEqual(events["events"][0]["eventId"], 101)
    self.assertEqual([e["eventId"] for e in events_of(MIXED_AFTER_PASS)["events"]], [102, 101, 107, 108])
    self.assertEqual([e["distanceM"] for e in events_of(UTURN)["events"]], [1894])
    self.assertEqual(len(events_of(CAPPED)["events"]), te.MAX_EVENTS)
    self.assertEqual([e["eventId"] for e in events_of(REROUTED)["events"]], [401])
    cleared = events_of(CLEARED)
    self.assertTrue(cleared["valid"])
    self.assertEqual(cleared["events"], [])

  def test_invalid_states_and_which_may_hold(self):
    for fixture, reason, transient in ((ROUTE_OFF, "route_off", False), (OFF_PATH, "vehicle_off_path", True),
                                       (NOT_GUIDING, "not_guiding", False), (NO_PATH, "no_path", True),
                                       (ERROR, "error", True)):
      events = events_of(fixture)
      self.assertEqual((events["received"], events["valid"], events["reason"], events["transient"], events["events"]),
                       (True, False, reason, transient, []), reason)

  def test_old_apk_absent_status_and_inconsistent_status(self):
    old = events_of(None)
    self.assertEqual((old["received"], old["valid"], old["reason"], old["events"]), (False, False, "not_received", []))
    absent = events_of(MIXED, status_present=False)
    self.assertEqual((absent["meta"]["present"], absent["valid"], absent["reason"]), (False, False, "no_status"))
    off_route = events_of(MIXED, dict(ROUTE_STATUS, off_route=True))
    self.assertEqual((off_route["valid"], off_route["reason"], off_route["events"]), (False, "status_inactive", []))
    inactive = events_of(MIXED, dict(ROUTE_STATUS, guidance_active=False))
    self.assertEqual((inactive["valid"], inactive["reason"]), (False, "status_inactive"))
    simulated = events_of(MIXED, vehicle=dict(VEHICLE, virtual_gps=True))
    self.assertEqual((simulated["valid"], simulated["reason"]), (False, "no_real_gps"))
    no_vehicle = events_of(MIXED, vehicle={"virtual_gps": False})
    self.assertEqual((no_vehicle["valid"], no_vehicle["reason"]), (False, "no_real_gps"))

  def test_malformed_lists_and_events(self):
    for change in ({"version": 2}, {"version": True}, {"valid": 1}, {"path": "map"}, {"source": "naver_map"},
                   {"events": {}}):
      events = events_of(dict(MIXED, **change))
      self.assertFalse(events["valid"], change)
      self.assertEqual(events["events"], [], change)
    good = MIXED["events"][0]
    bad_events = [dict(good, event_id=True), dict(good, event_id="101"), dict(good, distance_m=-1),
                  dict(good, distance_m=float("nan")), dict(good, distance_m=3_000_000), dict(good, lat=0.0, lon=0.0),
                  dict(good, lat=91.0), dict(good, restriction=2), dict(good, event_code=None), "x",
                  {k: v for k, v in good.items() if k != "grade"}]
    events = events_of(dict(MIXED, events=bad_events + [dict(good, event_id=5, distance_m=900.4)]))
    self.assertTrue(events["valid"])
    self.assertEqual([(e["eventId"], e["distanceM"]) for e in events["events"]], [(5, 900)])

  def test_duplicates_keep_the_nearest_and_order_is_stable(self):
    good = MIXED["events"][0]
    items = [dict(good, event_id=1, distance_m=800), dict(good, event_id=2, distance_m=400),
             dict(good, event_id=1, distance_m=300), dict(good, event_id=3, distance_m=400)]
    events = events_of(dict(MIXED, events=items))
    self.assertEqual([(e["eventId"], e["distanceM"]) for e in events["events"]], [(1, 300), (2, 400), (3, 400)])

  def test_text_is_bounded(self):
    good = dict(MIXED["events"][0], description="가" * 500, road_name=" 도로 ", title=7)
    event = events_of(dict(MIXED, events=[good]))["events"][0]
    self.assertEqual((len(event["description"]), event["roadName"], event["title"]), (te.MAX_TEXT, "도로", ""))


class TestLog(unittest.TestCase):
  def test_state_changes_only_with_removal_reasons(self):
    log = te.TrafficEventLog()
    first = log.update(events_of(MIXED), "update")
    self.assertEqual((first["event_id"], first["category"], first["distance_m"], first["count"], first["path"]),
                     (101, "accident", 700, 4, "route"))
    self.assertNotIn("removal_reason", first)
    # Only the distance changed: nothing is logged.
    closer = copy.deepcopy(MIXED)
    closer["events"][0]["distance_m"] = 120
    self.assertIsNone(log.update(events_of(closer), "update"))
    # 101 at 120 m is gone from the next list: passed.
    passed = log.update(events_of(MIXED_AFTER_PASS), "update")
    self.assertEqual((passed["removed_id"], passed["removal_reason"], passed["event_id"]), (101, "passed", 102))
    # Rerouting: the collector reports route_off.
    off = log.update(events_of(ROUTE_OFF), "update")
    self.assertEqual((off["removed_id"], off["removal_reason"], off["valid"]), (102, "route_off", False))
    self.assertNotIn("event_id", off)
    log.update(events_of(REROUTED), "update")
    cleared = log.update(events_of(CLEARED), "update")
    self.assertEqual((cleared["removed_id"], cleared["removal_reason"]), (401, "cleared"))
    log.update(events_of(MIXED), "update")
    nearer = copy.deepcopy(MIXED)
    nearer["events"].insert(0, dict(MIXED["events"][1], event_id=900, distance_m=300))
    newer = log.update(events_of(nearer), "update")
    self.assertEqual((newer["removed_id"], newer["removal_reason"], newer["event_id"]), (101, "new_event", 900))
    mode = log.update(events_of(SAFE, SAFE_STATUS), "update")
    self.assertEqual((mode["removed_id"], mode["removal_reason"], mode["path"]), (900, "mode_change", "safe"))
    timeout = log.update(None, "expired")
    self.assertEqual((timeout["removed_id"], timeout["removal_reason"], timeout["valid"]), (101, "timeout", False))
    self.assertIsNone(log.update(None, "expired"))
    log.update(events_of(MIXED), "update")
    self.assertEqual(log.update(None, "control_disconnected")["removal_reason"], "disconnect")

  def test_logged_fields_carry_no_coordinates_or_text(self):
    fields = te.TrafficEventLog().update(events_of(MIXED), "update")
    self.assertFalse({"lat", "lon", "latitude", "longitude", "road_name", "description", "title"} & set(fields))

  def test_publisher_logs_through_its_hook(self):
    class Receiver:
      def __init__(self):
        self.snapshot = snapshot(MIXED)
      def cereal_snapshot(self):
        return self.snapshot
      def record_cereal_publish(self, error=None):
        pass

    class Message:
      def __init__(self):
        self.carrotNavi = None

    class Messaging:
      class PubMaster:
        def __init__(self, services):
          self.sent = []
        def send(self, name, message):
          self.sent.append((name, message))
      @staticmethod
      def new_message(name, valid=True):
        return Message()

    receiver = Receiver()
    publisher = CarrotNaviCerealPublisher(receiver, Messaging)
    logged = []
    publisher.event_log = lambda event, fields: logged.append((event, fields))
    publisher.publish_once()
    publisher.publish_once()
    receiver.snapshot = snapshot(MIXED, connected=False)
    publisher.publish_once()
    self.assertEqual([(e, f.get("event_id"), f.get("removal_reason")) for e, f in logged],
                     [("carrot_navi_traffic_events", 101, None), ("carrot_navi_traffic_events", None, "disconnect")])
    self.assertEqual(publisher.pm.sent[0][1].carrotNavi["trafficEvents"]["events"][0]["eventId"], 101)


class TestCereal(unittest.TestCase):
  def test_payload_round_trips_through_the_schema(self):
    try:
      from openpilot.cereal import log
    except ImportError as exc:  # stdlib-only CI step; the pycapnp step sets REQUIRE_CEREAL=1
      if os.environ.get("REQUIRE_CEREAL") == "1":
        raise
      self.skipTest(f"cereal unavailable: {exc}")
    payload = build_carrot_navi_payload(snapshot(MIXED))
    event = log.Event.new_message(valid=True)
    event.init("carrotNavi")
    event.carrotNavi = payload
    with log.Event.from_bytes(event.to_bytes()) as received:
      events = received.carrotNavi.trafficEvents
      self.assertTrue(events.valid and events.received and events.meta.present)
      self.assertEqual(events.path, "route")
      self.assertEqual([(e.eventId, e.category, e.distanceM) for e in events.events],
                       [(101, 1, 700), (102, 2, 2500), (107, 4, 3500), (108, 5, 3750)])
      self.assertEqual(events.events[0].description, "2차로 사고 처리 중")
      self.assertEqual(events.events[0].updateTimeMillis, 1765599940000)
    old = build_carrot_navi_payload(snapshot(None))
    event = log.Event.new_message(valid=True)
    event.init("carrotNavi")
    event.carrotNavi = old
    with log.Event.from_bytes(event.to_bytes()) as received:
      self.assertFalse(received.carrotNavi.trafficEvents.received)
      self.assertEqual(len(received.carrotNavi.trafficEvents.events), 0)


if __name__ == "__main__":
  unittest.main()
