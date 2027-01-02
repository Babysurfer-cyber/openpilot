"""Guards the fields the settings UI now reads straight from the catalogue.

Display units and control kinds used to live in hardcoded tables inside
web/js/pages/setting.js, so adding a parameter meant editing two places and
forgetting one was silent. They are declared per parameter now; these tests
keep the declarations well formed.
"""
import json
from pathlib import Path

import pytest

from openpilot.selfdrive.carrot.server.services.settings import (
  build_menu_categories,
  current_vehicle_brand,
  current_vehicle_settings_context,
  filter_settings_catalog_for_brand,
  group_index,
  with_vehicle_gap_limits,
)

SETTINGS_PATH = Path(__file__).resolve().parents[3] / "carrot_settings.json"
PARAMS_KEYS_PATH = Path(__file__).resolve().parents[4] / "common" / "params_keys.h"

# Mirrors SETTING_DISPLAY_UNIT_TYPES / SETTING_CONTROL_KINDS in setting.js.
KNOWN_DISPLAY_UNITS = {"raw", "speedKph", "speedSelected", "distanceM", "distanceCm", "timeSec", "timeMs", "timeMin", "percent", "degree"}
KNOWN_CONTROL_KINDS = {"toggle", "segmented", "select", "slider"}
KNOWN_RISK_LEVELS = {"high", "medium"}


@pytest.fixture(scope="module")
def settings():
  with SETTINGS_PATH.open(encoding="utf-8") as f:
    return json.load(f)


@pytest.fixture(scope="module")
def params(settings):
  return settings["params"]


def test_the_catalogue_is_readable_and_populated(params):
  assert len(params) > 100
  assert all(isinstance(p.get("name"), str) and p["name"] for p in params)


def test_localized_setting_summaries_and_related_controls(params):
  by_name = {p["name"]: p for p in params}
  for name, item in by_name.items():
    for key in ("descr", "edescr", "cdescr"):
      assert item[key].strip(), (name, key)
    assert not any(word in item["descr"] for word in ("니다.", "세요.")), name
    related = item.get("related", [])
    assert isinstance(related, list) and len(related) == len(set(related)), name
    assert all(target in by_name and target != name for target in related), name

  atc = by_name["AutoTurnControl"]
  for key in ("descr", "edescr", "cdescr"):
    assert [line.split(": ", 1)[0] for line in atc[key].splitlines()] == ["0", "1", "2", "3"]
  # ms-xy1.0: the ms-xy ATC has no right lane change distance, and the lever/indicator
  # helpers of the carrot-wip blinker tool are not part of the ms-xy lane change.
  for removed in ("AutoTurnControlRightLaneChange", "VehicleNaviAtcRightLaneChange", "ManualLaneChangeIndicator",
                  "ManualTurnIndicator", "ModelDesireIndicator", "ModelPathIndicator", "LaneChangeLeverWait",
                  "BlinkerLatchedTurn", "AlwaysLateral"):
    assert removed not in by_name


def test_tesla_switches_are_not_offered_on_the_ev6_build(settings):
  # ms-xy1.0: the build targets the EV6 HDA2 only, so the Tesla browser group is gone.
  _, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  driving = next(category for category in categories if category["id"] == "DRIVING")
  assert not any(group["id"] == "TESLA" for group in driving["groups"])
  assert not any(name.startswith("Tesla") for name in by_name)


@pytest.mark.parametrize("maximum", (3, 4))
def test_gap_cycle_catalog_uses_vehicle_maximum_without_mutating_cache(settings, maximum):
  groups, by_name, groups_list = group_index(settings)
  original = by_name["CruiseGapLevels"]
  data, adapted_groups, adapted_names, _ = with_vehicle_gap_limits((settings, groups, by_name, groups_list), maximum)
  selected = adapted_names["CruiseGapLevels"]
  assert (selected["min"], selected["max"], selected["default"]) == (2, maximum, 3)
  assert all(len(options) == maximum - 1 for options in selected["options"].values())
  from openpilot.selfdrive.carrot.server.services.params import clamp_numeric
  assert clamp_numeric(4, selected) == maximum
  assert clamp_numeric(1, selected) == 2
  assert next(p for p in data["params"] if p["name"] == "CruiseGapLevels") is selected
  assert next(p for p in adapted_groups[selected["group"]] if p["name"] == "CruiseGapLevels") is selected
  assert (original["max"], original["default"]) == (4, 3)
  assert all(len(options) == 3 for options in original["options"].values())


@pytest.mark.parametrize("maximum,stored,expected", ((3, 4, 3), (4, 4, 4), (3, 2, 2), (4, 3, 3), (3, 0, 3)))
def test_gap_cycle_read_matches_vehicle_limit(monkeypatch, maximum, stored, expected):
  from openpilot.selfdrive.carrot.server.services import params as service
  class FakeParams:
    def get_int(self, key):
      return maximum
  monkeypatch.setattr(service, "HAS_PARAMS", True)
  monkeypatch.setattr(service, "Params", FakeParams)
  monkeypatch.setattr(service, "_read_param_value", lambda params, name, default: stored)
  assert service.get_param_values(["CruiseGapLevels"], {"CruiseGapLevels": maximum}) == {"CruiseGapLevels": expected}


def test_gap_cycle_setting_is_registered_and_in_gap_menu(settings):
  assert '{"CruiseGapLevels", {PERSISTENT, INT, "3"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  groups, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  section = next(section for category in categories for group in category["groups"] for section in group["sections"]
                 if "TFollowGap1" in section["items"])
  assert section["items"].index("CruiseGapLevels") < section["items"].index("TFollowGap1")


def test_onnx_vision_toggle_uses_existing_runtime_flag_and_first_steering_section(settings, params):
  by_name = {p["name"]: p for p in params}
  vision = by_name["ShareData"]
  assert (vision["control"], vision["min"], vision["max"], vision["default"]) == ("toggle", 0, 1, 0)
  assert vision["risk"] == "high"
  assert '{"ShareData", {PERSISTENT, INT, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  steering = next(group for group in driving["groups"] if group["id"] == "STEER")
  onnx = steering["groups"][0]
  lane_change = next(group for group in steering["groups"] if group["id"] == "STEER_LANECHANGE")
  assert onnx["id"] == "STEER_ONNX"
  detail_names = [
    "OnnxBsdEnabled",
    "OnnxLaneThreshold", "OnnxLaneIntervalMs", "OnnxBsdThreshold",
    "OnnxBsdSmoothingMs", "OnnxBsdIntervalMs",
  ]
  assert onnx["params"] == ["ShareData", *detail_names]
  assert "ShareData" not in lane_change["params"]
  for name in detail_names:
    assert by_name[name]["detail_parent"] == "ShareData"
    assert by_name[name]["detail_section"] in ("lane", "bsd")
    assert f'{{"{name}", {{PERSISTENT, INT,' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  bsd_enabled = by_name["OnnxBsdEnabled"]
  assert (bsd_enabled["control"], bsd_enabled["min"], bsd_enabled["max"], bsd_enabled["default"]) == ("toggle", 0, 1, 0)
  for title in ("title", "etitle", "ctitle"):
    assert "ONNX" in vision[title]


def test_ms_xy_lead_response_settings_stay_in_long_tuning(settings, params):
  # ms-xy1.0: the ms-xy longitudinal planner still reads both lead response settings.
  kept = ("JLeadFactor3", "RadarReactionFactor")
  by_name = {p["name"]: p for p in params}
  assert (by_name["JLeadFactor3"]["default"], by_name["RadarReactionFactor"]["default"]) == (0, 100)
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  cruise = next(group for group in driving["groups"] if group["id"] == "CRUISE")
  longtune = next(group for group in cruise["groups"] if group["id"] == "CRUISE_LONGTUNE")
  assert longtune["params"][-2:] == list(kept)
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"JLeadFactor3", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"RadarReactionFactor", {PERSISTENT, INT, "100"}}' in params_keys


def test_automatic_driving_mode_exposes_manual_normal_and_eco_choices(params):
  by_name = {p["name"]: p for p in params}
  automatic = by_name["MyDrivingModeAuto"]
  assert (automatic["min"], automatic["max"], automatic["default"]) == (0, 2, 0)
  assert "1: 일반 ↔ 안전" in automatic["descr"]
  assert "2: 에코 ↔ 안전" in automatic["descr"]


def test_longitudinal_comfort_settings_use_driver_facing_language(params):
  by_name = {p["name"]: p for p in params}

  # ms-xy1.0: ms-xy keeps the dynamic following gap setting.
  assert (by_name["DynamicTFollow"]["min"], by_name["DynamicTFollow"]["max"], by_name["DynamicTFollow"]["default"]) == (0, 100, 0)

  # ms-xy1.0: the ms-xy longitudinal planner has no lead acceleration response or speed TF factor.
  for removed_name in ("LeadAccelResponse", "LeadAccelResponseTF1", "LeadAccelResponseTF2", "LeadAccelResponseTF3",
                       "LeadAccelResponseTF4", "SpeedTFFactor"):
    assert removed_name not in by_name

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"LeadAccelResponse",' not in params_keys
  assert '{"DynamicTFollow", {PERSISTENT, INT, "0"}}' in params_keys

  lane_change = by_name["DynamicTFollowLC"]
  assert lane_change["default"] == 100
  assert "100: 추가 완화 없음" in lane_change["descr"]

  driving_mode = by_name["MyDrivingMode"]
  assert "ComfortBrake" not in driving_mode["descr"]
  assert "멀리서부터 천천히 감속" in driving_mode["descr"]


def test_deceleration_gap_margin_defaults_match_registry(params):
  decel_margin = next(p for p in params if p["name"] == "TFollowDecelBoost")
  assert decel_margin["default"] == 10
  assert "목표 간격" in decel_margin["descr"]
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"TFollowDecelBoost", {PERSISTENT, INT, "10"}}' in params_keys


def test_longitudinal_pid_defaults_match_registry(params):
  by_name = {p["name"]: p for p in params}
  assert tuple(by_name[name]["default"] for name in (
    "LongTuningKpV", "LongTuningKiV", "LongTuningKf",
  )) == (100, 0, 100)
  for name in ("LongTuningKpV", "LongTuningKiV", "LongTuningKf"):
    assert by_name[name]["hidden_brands"] == ["hyundai", "toyota"]
    assert "Toyota/Lexus" in by_name[name]["edescr"]
    assert "현대·기아·제네시스" in by_name[name]["descr"]
    assert "hidden and ignored" in by_name[name]["edescr"].lower()

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name, default in (
    ("LongTuningKpV", 100),
    ("LongTuningKiV", 0),
    ("LongTuningKf", 100),
  ):
    assert f'{{"{name}", {{PERSISTENT, INT, "{default}"}}}}' in params_keys


@pytest.mark.parametrize("brand", ["hyundai", "toyota"])
def test_fixed_tuning_catalog_hides_longitudinal_pid_settings(settings, brand):
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  hidden = {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"}

  filtered_groups, filtered_groups_list, filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, brand,
  )
  visible_names = {item["name"] for items in filtered_groups.values() for item in items}
  menu_names = {
    name
    for category in filtered_categories
    for group in category["groups"]
    for section in group["sections"]
    for name in section["items"]
  }

  assert hidden_names == hidden
  assert hidden.isdisjoint(visible_names)
  assert hidden.isdisjoint(menu_names)
  assert all(
    group["count"] == sum(1 for item in filtered_groups[group["group"]]
                          if not item.get("detail_parent") and not item.get("search_only"))
    for group in filtered_groups_list
  )


def test_other_brands_keep_longitudinal_pid_settings(settings):
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  filtered_groups, _filtered_groups_list, _filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, "gm",
  )
  visible_names = {item["name"] for items in filtered_groups.values() for item in items}

  assert hidden_names == set()
  assert {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"} <= visible_names


@pytest.mark.parametrize("car_name", [
  b"HYUNDAI_IONIQ_5_PE",
  "KIA_EV6",
  "GENESIS_G80_2ND_GEN_FL",
])
def test_vehicle_brand_falls_back_to_hkg_car_name(car_name):
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": None, "CarName": car_name}.get(name)

  assert current_vehicle_brand(FakeParams()) == "hyundai"


def test_vehicle_brand_does_not_hide_settings_for_other_car_name():
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": None, "CarName": "TOYOTA_RAV4"}.get(name)

  assert current_vehicle_brand(FakeParams()) == ""


@pytest.mark.parametrize("fingerprint,pedal,longitudinal,expected", [
  ("KIA_RAY_EV", True, True, False),  # the Ray EV pedal interceptor is not part of the EV6 HDA2 build
  ("KIA_RAY_EV", False, True, False),
  ("KIA_RAY_EV", True, False, False),
  ("HYUNDAI_CASPER_EV", True, True, False),
])
def test_ray_pedal_catalog_uses_identified_capability(settings, fingerprint, pedal, longitudinal, expected):
  from openpilot.cereal import car
  from opendbc.car.hyundai.values import HyundaiFlags
  cp = car.CarParams.new_message(brand="hyundai", carFingerprint=fingerprint,
                                openpilotLongitudinalControl=longitudinal)
  cp.flags = int(HyundaiFlags.CC_ONLY_CAR | (HyundaiFlags.PEDAL_INTERCEPTOR if pedal else 0))
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": cp.to_bytes(), "CarName": fingerprint,
              "CommaPedalEnabled": b"1"}.get(name)
  brand, active_pedal = current_vehicle_settings_context(FakeParams())
  assert (brand, active_pedal) == ("hyundai", expected)
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  filtered, counts, menu, hidden = filter_settings_catalog_for_brand(
    groups, groups_list, categories, brand, ray_pedal_control=active_pedal)
  tuning = {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"}
  visible = {item["name"] for items in filtered.values() for item in items}
  menu_names = {name for category in menu for group in category["groups"]
                for section in group["sections"] for name in section["items"]}
  assert (tuning <= visible) == expected
  assert (tuning <= menu_names) == expected
  assert tuning <= {item["name"] for items in groups.values() for item in items}
  assert all(group["count"] == sum(not item.get("detail_parent") and not item.get("search_only")
                                  for item in filtered[group["group"]]) for group in counts)
  assert hidden == (set() if expected else tuning)


@pytest.mark.parametrize("car_params", [None, b"invalid"])
def test_pending_pedal_toggle_alone_keeps_fixed_brand_catalog(car_params):
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": car_params, "CarName": "KIA_RAY_EV", "CommaPedalEnabled": b"1"}.get(name)
  assert current_vehicle_settings_context(FakeParams()) == ("hyundai", False)


def test_settings_catalog_and_snapshot_follow_ray_capability_changes(monkeypatch, settings):
  import importlib.util
  import sys
  import types
  # Load the real settings feature independently of unrelated device/IPC routes.
  package = "openpilot.selfdrive.carrot.server.features"
  directory = Path(__file__).resolve().parents[1] / "features"
  namespace = types.ModuleType(package)
  namespace.__path__ = [str(directory)]
  monkeypatch.setitem(sys.modules, package, namespace)
  spec = importlib.util.spec_from_file_location(package + ".settings", directory / "settings.py")
  feature = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(feature)
  groups, by_name, groups_list = group_index(settings)
  parts = settings, groups, by_name, groups_list
  monkeypatch.setattr(feature, "get_settings_cached", lambda: parts)
  monkeypatch.setitem(feature.settings_cache, "categories", build_menu_categories(settings, by_name))
  monkeypatch.setattr(feature, "HAS_PARAMS", False)
  for name, result in (
    ("get_ssh_key_status", {}), ("read_setting_favorites", {"favorites": ["LongTuningKiV"]}),
    ("read_setting_profiles", {}), ("read_popular_values_memory", {}), ("read_setting_unit_index", {}),
    ("get_device_network_snapshot", {}), ("get_device_setting_group_names", []),
  ):
    monkeypatch.setattr(feature, name, lambda result=result: result)
  monkeypatch.setattr(feature, "get_device_setting_values", lambda status: {})
  monkeypatch.setattr(feature, "observe_param_values", lambda values: None)
  monkeypatch.setattr(feature, "get_param_values", lambda names, defaults: {
    name: 50 if name == "LongTuningKiV" else defaults[name] for name in names})
  tuning = {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"}
  for active in (True, False, True):
    monkeypatch.setattr(feature, "current_vehicle_settings_context", lambda active=active: ("hyundai", active))
    catalog = feature._settings_catalog_payload()
    snapshot = feature._settings_snapshot_payload()
    visible = {item["name"] for items in catalog["items_by_group"].values() for item in items}
    assert (tuning <= visible) == active
    assert (tuning <= snapshot["values"].keys()) == active
    assert snapshot["favorites"] == (["LongTuningKiV"] if active else [])
    if active:
      assert snapshot["values"]["LongTuningKiV"] == 50


def test_c3x_lite_hardware_setting_is_exposed(settings, params):
  by_name = {p["name"]: p for p in params}
  c3x_lite = by_name["HardwareC3xLite"]
  assert (c3x_lite["min"], c3x_lite["max"], c3x_lite["default"]) == (0, 1, 0)
  assert c3x_lite["control"] == "toggle"
  assert c3x_lite["risk"] == "high"

  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  device_hardware = next(group for group in vehicle["groups"] if group["id"] == "VEH_DEVICE")
  # ms-xy1.0: the EV6 HDA2 has stock ACC, so the Comma Pedal toggle is not offered.
  assert device_hardware["params"] == ["HardwareC3xLite"]


def test_comma_pedal_toggle_is_removed(params):
  # ms-xy1.0: nothing in the EV6 HDA2 build reads CommaPedalEnabled any more.
  assert "CommaPedalEnabled" not in {p["name"] for p in params}
  assert '"CommaPedalEnabled"' not in PARAMS_KEYS_PATH.read_text(encoding="utf-8")


def test_wide_camera_fallback_setting_is_exposed(settings, params):
  by_name = {p["name"]: p for p in params}
  use_wide_camera = by_name["UseWideCamera"]
  assert (use_wide_camera["min"], use_wide_camera["max"], use_wide_camera["default"]) == (0, 1, 1)
  assert use_wide_camera["control"] == "toggle"
  assert use_wide_camera["risk"] == "high"
  assert "재부팅" in use_wide_camera["descr"]
  assert "Reboot" in use_wide_camera["edescr"]

  system = next(category for category in settings["menu"] if category["id"] == "SYSTEM")
  camera = next(group for group in system["groups"] if group["id"] == "SYS_CAMERA")
  assert camera["params"] == ["UseWideCamera"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"UseWideCamera", {PERSISTENT, BOOL, "1"}}' in params_keys


def test_driver_monitoring_settings_are_hidden_but_keys_stay(settings, params):
  # ms-xy1.0: driver monitoring is off; the settings are gone, the param keys stay for old backups.
  by_name = {p["name"]: p for p in params}
  for name in ("DriverMonitoringEnabled", "DriverMonitoringMode", "DriverMonitoringSessionDisabled"):
    assert name not in by_name
  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  group = next(group for group in vehicle["groups"] if group["id"] == "VEH_DM")
  assert group["params"][0] == "CarrotVisionEnabled"
  assert not any("DriverMonitoring" in name for name in group["params"])

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"DriverMonitoringEnabled", {PERSISTENT, BOOL, "1"}}' in params_keys
  assert '{"DriverMonitoringSessionDisabled", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}}' in params_keys


def test_atc_is_directly_accessible_and_stock_settings_source_is_first(settings):
  _, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  driving = next(category for category in categories if category["id"] == "DRIVING")
  [card] = [group for group in driving["groups"] if group["id"] == "VNAVI"]
  assert [section["id"] for section in card["sections"]] == ["VNAVI_CAMERA"]
  atc = categories[0]
  assert atc["id"] == "ATC"
  general, stock = atc["groups"]
  assert [group["id"] for group in atc["groups"]] == ["ATC_GENERAL", "ATC_VNAVI"]
  master, tbt = stock["sections"]
  assert [section["id"] for section in stock["sections"]] == ["VNAVI_SETTINGS", "VNAVI_TBT"]
  assert master["items"] == ["VehicleNaviAtcSeparateSettings"]
  assert by_name[master["items"][0]]["default"] == 0
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert "VehicleNaviAtcPreLaneChange" not in by_name
  assert "VehicleNaviAtcPreLaneChange" not in params_keys
  # ms-xy1.0: the ms-xy pre-lane change before the turn stays, default off.
  assert by_name["AtcPreLaneChange"]["default"] == 0
  assert '{"AtcPreLaneChange", {PERSISTENT, BOOL, "0"}}' in params_keys

  # ms-xy1.0: the stock-navi items still under test sit in the wip category.
  [wip] = [group for category in categories if category["id"] == "WIP" for group in category["groups"]]
  names = [name for group in (card, stock, wip) for section in group["sections"] for name in section["items"]
           if name.startswith("VehicleNavi")]
  assert len(names) == len(set(names))
  assert set(names) == {name for name in by_name if name.startswith("VehicleNavi")}
  assert {name for section in wip["sections"] for name in section["items"] if name.startswith("VehicleNavi")} == {
    "VehicleNaviHighwayFork", "VehicleNaviRouteCurve", "VehicleNaviRouteCurveTime", "VehicleNaviRouteCurveReserve",
    "VehicleNaviAtcReserve",
  }
  elsewhere = {name for category in categories for group in category["groups"] if group not in (card, stock, wip)
               for section in group["sections"] for name in section["items"]}
  assert not elsewhere.intersection(names)
  steering = next(group for group in driving["groups"] if group["id"] == "STEER")
  lane_change = next(section for section in steering["sections"] if section["id"] == "STEER_LANECHANGE")
  assert lane_change["items"] == ["LaneChangeNeedTorque", "LaneChangeDelay", "LaneChangeBsd", "LaneLineCheck",
                                  "HumanLikeLaneChanges"]
  # Under test: the owner keeps it in the wip category for now.
  assert {"LaneChangeStrength", "LanelessCentering", "LanelessCenteringAuto"} <= {
    name for section in wip["sections"] for name in section["items"]}
  assert general["sections"][0]["items"] == [
    "AutoTurnControl", "AutoTurnControlSpeedTurn", "AutoTurnControlTurnEnd", "AutoTurnMapChange",
    "AutoTurnControlHighwayMode", "AutoTurnControlHighwaySpeed", "AtcRouteGeometrySpeed", "AtcPreLaneChange",
    "AtcTurnBlinkerOff", "AtcLaneCountGate",
  ]
  assert by_name["AutoTurnControlHighwaySpeed"]["detail_parent"] == "AutoTurnControlHighwayMode"
  assert (general["count"], stock["count"]) == (9, 6)
  assert "UseHiPass" not in by_name
  assert "AutoTurnControlRightLaneChange" not in by_name


def test_vehicle_navi_can_control_is_the_ms_xy_bump_toggle(settings, params):
  # ms-xy1.0: ms-xy reads VehicleNaviCanControl as a 0/1 toggle for stock-navigation speed-bump distances.
  by_name = {p["name"]: p for p in params}
  control = by_name["VehicleNaviCanControl"]
  assert (control["min"], control["max"], control["default"]) == (0, 1, 0)
  assert "control" not in control and "options" not in control
  assert control["risk"] == "high"
  assert "speed-bump" in control["edescr"]

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  vnavi = next(group for group in driving["groups"] if group["id"] == "VNAVI")
  assert [group["id"] for group in vnavi["groups"]] == ["VNAVI_CAMERA"]
  assert vnavi["groups"][0]["params"] == ["VehicleNaviCanControl"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"VehicleNaviCanControl", {PERSISTENT, BOOL, "0"}}' in params_keys


REMOVED_NAVI_SETTINGS = (
  "AutoNaviRearCameraHoldDistance", "AutoNaviSpeedBumpEndDistance", "UseHiPass", "VehicleNaviAtcHighwaySpeed",
  "VehicleNaviCurveControl", "VehicleNaviCurveCtrlEnd", "VehicleNaviCurveMppControl", "VehicleNaviCurveSpeedFactor",
  "VehicleNaviJunctionAssist", "VehicleNaviRampCurveControl", "VehicleNaviSchoolZoneControl",
  "VehicleSpeedCameraControlMode", "VehicleSpeedCameraDistanceTime", "VehicleNaviSectionAvgControl",
  "VehicleNaviDecelCancel", "VehicleNaviDecelCancelBox", "VehicleNaviDecelCancelMobileZone",
  "VehicleNaviDecelCancelBump", "VehicleNaviDecelCancelUnknown", "VehicleNaviDecelCancelEarlyWarning",
)


@pytest.mark.parametrize("name", REMOVED_NAVI_SETTINGS)
def test_dropped_carrot_wip_navi_settings_are_gone(settings, params, name):
  # ms-xy1.0: the driver removed these carrot-wip-only navigation features; nothing reads them.
  assert name not in {p["name"] for p in params}
  assert f'"{name}"' not in json.dumps(settings["menu"], ensure_ascii=False)
  assert f'{{"{name}", ' not in PARAMS_KEYS_PATH.read_text(encoding="utf-8")


def test_vehicle_navi_route_drive_setting_defaults_off(settings, params):
  by_name = {p["name"]: p for p in params}
  atc = by_name["VehicleNaviRouteDrive"]
  assert (atc["control"], atc["min"], atc["max"], atc["default"]) == ("toggle", 0, 1, 0)
  category = next(category for category in settings["menu"] if category["id"] == "ATC")
  vnavi = next(group for group in category["groups"] if group["id"] == "ATC_VNAVI")
  tbt = next(group for group in vnavi["groups"] if group["id"] == "VNAVI_TBT")
  assert "VehicleNaviRouteDrive" in tbt["params"]
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"VehicleNaviRouteDrive", {PERSISTENT, BOOL, "0"}}' in params_keys
  assert params_keys.count('{"VehicleNaviRouteDrive",') == 1


def test_tpms_position_setting_matches_device_support(params):
  by_name = {p["name"]: p for p in params}
  show_tpms = by_name["ShowTpms"]
  assert (show_tpms["min"], show_tpms["max"], show_tpms["default"]) == (0, 3, 1)
  assert "C4(MICI)는 해당 없음" in show_tpms["descr"]
  assert "Not applicable to C4 (MICI)" in show_tpms["edescr"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ShowTpms", {PERSISTENT, INT, "1"}}' in params_keys


def test_external_hud_brightness_and_orientation_use_catalog_controls(settings, params):
  by_name = {p["name"]: p for p in params}
  brightness = by_name["ClusterHudBrightness"]
  assert (brightness["min"], brightness["max"], brightness["default"]) == (0, 100, 0)
  assert "live_update" not in brightness

  orientation = by_name["ClusterHudOrientation"]
  assert (orientation["min"], orientation["max"], orientation["default"]) == (0, 3, 0)
  assert orientation["control"] == "select"
  assert orientation["descr"].endswith("0: 0도\n1: 미지원\n2: 180도\n3: 미지원")
  assert orientation["options"]["en"] == [
    "0 degrees",
    "Unsupported",
    "180 degrees",
    "Unsupported",
  ]
  panel_layout = by_name["ClusterHudPanelLayout"]
  assert (panel_layout["min"], panel_layout["max"], panel_layout["default"]) == (0, 1, 0)
  assert panel_layout["control"] == "select"
  assert panel_layout["options"]["en"] == [
    "Driving left / info right",
    "Info left / driving right",
  ]
  screen_mode = by_name["ClusterHudScreenMode"]
  assert (screen_mode["min"], screen_mode["max"], screen_mode["default"]) == (-1, 7, 0)
  assert screen_mode["descr"].startswith("-1: 3D 전체화면\n0: 기본(내비/주행 리포트)")
  assert screen_mode["edescr"].startswith("-1: 3D fullscreen\n0: Default (navigation/driving report)")
  assert screen_mode["cdescr"].startswith("-1: 3D全屏\n0: 默认(导航/驾驶报告)")

  display = next(category for category in settings["menu"] if category["id"] == "DISPLAY")
  hud = next(group for group in display["groups"] if group["id"] == "DISP_HUD")
  basic = next(group for group in hud["groups"] if group["id"] == "HUD_BASIC")
  screen = next(group for group in hud["groups"] if group["id"] == "HUD_SCREEN")
  assert basic["params"][:3] == [
    "ClusterHud",
    "ClusterHudBrightness",
    "ClusterHudOrientation",
  ]
  assert screen["params"] == [
    "ClusterHudEncoder",
    "ClusterHudScreenMode",
    "ClusterHudPanelLayout",
    "ClusterHudCameraViewMode",
  ]
  camera_view = by_name["ClusterHudCameraViewMode"]
  assert (camera_view["min"], camera_view["max"], camera_view["default"]) == (0, 4, 0)
  assert camera_view["control"] == "select"
  assert camera_view["options"]["ko"][2:] == ["일반 카메라", "광각 카메라", "속도 자동"]
  assert camera_view["options"]["en"][2:] == ["Narrow camera", "Wide camera", "Speed automatic"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ClusterHudBrightness", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"ClusterHudOrientation", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"ClusterHudPanelLayout", {PERSISTENT, INT, "0"}}' in params_keys


def test_cluster_camera_preference_is_in_brightness_and_view(settings, params):
  by_name = {p["name"]: p for p in params}
  camera = by_name["ShowCameraWithCluster"]
  assert (camera["min"], camera["max"], camera["default"], camera["unit"]) == (0, 1, 0, 1)
  assert camera["descr"] == "0: 카메라 미표시(기본)\n1: 카메라 영상 표시"
  assert camera["edescr"] == "0: Hide camera (default)\n1: Show camera video"
  assert camera["cdescr"] == "0: 不显示摄像头（默认）\n1: 显示摄像头画面"

  display = next(category for category in settings["menu"] if category["id"] == "DISPLAY")
  brightness = next(group for group in display["groups"] if group["id"] == "DISP_BRIGHT")
  assert brightness["params"] == [
    "ShowCustomBrightness",
    "CarrotUiRenderer",
    "ShowModelView",
    "ShowCameraWithCluster",
  ]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ShowCameraWithCluster", {PERSISTENT, INT, "0"}}' in params_keys


def test_modern_onroad_screen_is_off_until_chosen(params):
  renderer = next(p for p in params if p["name"] == "CarrotUiRenderer")
  assert (renderer["min"], renderer["max"], renderer["default"], renderer["unit"]) == (0, 1, 0, 1)
  assert renderer["options"]["ko"] == ["0 기존", "1 모던"]
  assert '{"CarrotUiRenderer", {PERSISTENT, INT, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")


def test_carrot_radar_is_fixed_without_mode_or_sensitivity(settings, params):
  by_name = {p["name"]: p for p in params}
  for removed_name in (
    "RadarLeadModelMode",
    "RadarDPathMode",
    "RadarMotionMode",
    "CarrotRadarMode",
    "CarrotRadarCutInSensitivity",
    "RadarTrackFlip",  # ms-xy1.0: the ms-xy radard does not flip tracks
  ):
    assert removed_name not in by_name
  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  radar = next(group for group in vehicle["groups"] if group["id"] == "VEH_RADAR")
  assert radar["params"] == [
    "EnableRadarTracks",
    "EnableCornerRadar",
    "RadarLatFactor",  # ms-xy1.0: ms-xy radard cut-in prediction (0 = off)
  ]


def test_parameter_names_are_unique(params):
  names = [p["name"] for p in params]
  assert len(names) == len(set(names))


def test_every_declared_display_unit_is_one_the_ui_knows(params):
  declared = {p["name"]: p["display_unit"] for p in params if "display_unit" in p}
  assert declared, "the migration should have left declarations behind"
  unknown = {name: unit for name, unit in declared.items() if unit not in KNOWN_DISPLAY_UNITS}
  assert unknown == {}


def test_every_declared_control_is_one_the_ui_knows(params):
  declared = {p["name"]: p["control"] for p in params if "control" in p}
  assert declared
  unknown = {name: kind for name, kind in declared.items() if kind not in KNOWN_CONTROL_KINDS}
  assert unknown == {}


# "raw" is the absence of a unit, so declaring it only adds noise.
def test_no_parameter_declares_the_empty_unit(params):
  assert [p["name"] for p in params if p.get("display_unit") == "raw"] == []


def test_a_percent_parameter_still_carries_its_unit(params):
  by_name = {p["name"]: p for p in params}
  # The parameter behind the cruise-speed incident; its unit must survive.
  assert by_name["ApplyModelSpeed"]["display_unit"] == "percent"
  assert by_name["TFollowDecelBoost"]["display_unit"] == "percent"
  assert by_name["LaneChangeStrength"]["display_unit"] == "percent"
  assert by_name["LanelessCentering"]["display_unit"] == "percent"


def test_steer_ratio_rate_has_safe_catalog_and_registry_defaults(params):
  by_name = {p["name"]: p for p in params}
  steer_ratio_rate = by_name["SteerRatioRate"]
  assert (steer_ratio_rate["min"], steer_ratio_rate["max"], steer_ratio_rate["default"]) == (30, 200, 100)
  assert steer_ratio_rate["display_unit"] == "percent"

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"SteerRatioRate", {PERSISTENT, INT, "100"}}' in params_keys


def test_control_overrides_land_on_parameters_that_need_them(params):
  by_name = {p["name"]: p for p in params}
  # Range inference would make these sliders, which is why they are pinned.
  assert by_name["ShowPathMode"]["control"] == "select"
  assert by_name["SoundLanguageSetting"]["control"] == "select"


def test_declared_options_cover_every_value_in_range(params):
  """Labels are indexed from `min`, so a short list silently blanks a choice."""
  declared = {p["name"]: p for p in params if "options" in p}
  assert declared

  for name, p in declared.items():
    span = p["max"] - p["min"] + 1
    for language, labels in p["options"].items():
      assert language in {"ko", "en", "zh"}, f"{name}: unexpected language {language}"
      assert isinstance(labels, list), f"{name}.{language} must be a list"
      assert len(labels) == span, f"{name}.{language} has {len(labels)} labels for {span} values"
      assert all(isinstance(label, str) and label for label in labels), f"{name}.{language} has an empty label"


def test_option_labels_exist_in_every_supported_language(params):
  for p in (p for p in params if "options" in p):
    assert set(p["options"]) == {"ko", "en", "zh"}, p["name"]


def test_every_declared_risk_is_one_the_ui_knows(params):
  declared = {p["name"]: p["risk"] for p in params if "risk" in p}
  unknown = {name: level for name, level in declared.items() if level not in KNOWN_RISK_LEVELS}
  assert unknown == {}


def test_the_incident_parameter_is_flagged_risky(params):
  # ApplyModelSpeed at -1 pinned cruise to 5 km/h — the parameter this whole
  # effort started from. It stays marked so its warning badge shows.
  by_name = {p["name"]: p for p in params}
  assert by_name["ApplyModelSpeed"].get("risk") == "high"


def test_declared_numeric_bounds_stay_intact(params):
  """The migration rewrote the whole file, so the values it did not touch
  have to be exactly what they were."""
  by_name = {p["name"]: p for p in params}
  # Owner request 2027-01-02: it only offers a higher set speed, so there are no negative values.
  assert (by_name["ApplyModelSpeed"]["min"], by_name["ApplyModelSpeed"]["max"]) == (0, 120)
  assert by_name["ApplyModelSpeed"]["default"] == 0
  assert by_name["TFollowDecelBoost"]["unit"] == 10


def test_live_geometry_has_zero_default_and_no_enable_switch(settings, params):
  from openpilot.selfdrive.carrot.server.services.params import clamp_numeric
  by_name = {p['name']: p for p in params}
  assert 'CenterToFrontRatioEnabled' not in by_name
  ratio = by_name['CenterToFrontRatio']
  assert (ratio['min'], ratio['nonzero_min'], ratio['max'], ratio['default'], ratio['unit']) == (0, 31, 69, 0, 1)
  assert ratio['display_unit'] == 'percent'
  assert not ratio.get('detail_parent') and not ratio.get('hidden_brands')
  assert ratio['risk'] == 'high'
  keys = PARAMS_KEYS_PATH.read_text(encoding='utf-8')
  assert '{"CenterToFrontRatio", {PERSISTENT, INT, "0"}}' in keys
  assert '{"CenterToFrontRatioEnabled", {PERSISTENT, BOOL}}' in keys  # Migration only, no recreated default.
  categories = build_menu_categories(settings, by_name)
  section = next(section for category in categories for group in category['groups'] for section in group['sections']
                 if 'SteerActuatorDelay' in section['items'])
  assert section['items'].index(ratio['name']) == section['items'].index('SteerActuatorDelay') + 1
  for raw, expected in ((0, 0), (1, 31), (30, 31), (40, 40), (60, 60), (99, 69)):
    assert clamp_numeric(raw, ratio) == expected
  assert clamp_numeric(1, by_name['SteerActuatorDelay']) == 1
  assert '재시작 없이' in ratio['descr']
  assert 'without restarting' in ratio['edescr']
  assert set(ratio['zero_label']) == {'ko', 'en', 'zh'}


def test_declared_nonzero_min_and_zero_labels_are_well_formed(params):
  for item in params:
    if 'nonzero_min' in item:
      assert item['min'] == item['default'] == 0
      assert 0 < item['nonzero_min'] <= item['max']
      assert set(item['zero_label']) == {'ko', 'en', 'zh'}


def test_carrot_cruise_parallax_mode_is_hidden(params):
  # ms-xy1.0 has no Jetson, so the Parallax mode setting is gone; the key stays for old devices.
  assert not any(p['name'] == 'CarrotCruiseMode' for p in params)
