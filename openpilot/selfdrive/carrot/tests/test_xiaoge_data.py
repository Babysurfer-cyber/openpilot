import json

from openpilot.selfdrive.carrot.xiaoge_data import XiaogeDataBroadcaster


def test_broadcast_data_is_absent_on_the_ev6_build():
  # ms-xy1.0: the Tesla DAS road broadcast was the only vehicle data; the EV6 HDA2 build sends none.
  broadcaster = XiaogeDataBroadcaster.__new__(XiaogeDataBroadcaster)
  assert broadcaster.collect_broadcast_data() is None


def test_packet_keeps_protocol_envelope_and_only_contains_selected_data():
  broadcaster = XiaogeDataBroadcaster.__new__(XiaogeDataBroadcaster)
  broadcaster.sequence = 7
  broadcaster.device_ip = "127.0.0.1"

  packet = json.loads(broadcaster.create_packet({
    "carState": {"stopLineDist": 42.5, "trafficLightColor": 2},
  }))

  assert packet["version"] == 1
  assert packet["sequence"] == 7
  assert packet["ip"] == "127.0.0.1"
  assert packet["data"] == {
    "carState": {"stopLineDist": 42.5, "trafficLightColor": 2},
  }
