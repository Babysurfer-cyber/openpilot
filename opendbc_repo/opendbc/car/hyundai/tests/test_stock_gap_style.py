from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai import carcontroller
from opendbc.car.hyundai.hyundaicanfd import create_acc_control_scc2
from opendbc.car.hyundai.stock_gap_style import StockGapStyle, stock_style_offset
from opendbc.car.hyundai.tests.test_cutin_hda_display import controller_prefix


@pytest.mark.parametrize("stock, offset", [
  (0, None), (1, 0), (4, 0), (5, None), (6, 5), (9, 5), (10, None), (11, 10), (14, 10), (15, None),
])
def test_stock_style_offset(stock, offset):
  assert stock_style_offset(stock) == offset


def test_off_sends_the_plain_level():
  style = StockGapStyle()
  assert [style.apply(bars, 14) for bars in (1, 2, 3, 4)] == [1, 2, 3, 4]


def test_on_keeps_our_bars_and_adds_the_camera_style():
  style = StockGapStyle()
  style.set_enabled(True)
  assert [style.apply(bars, 14) for bars in (1, 2, 3, 4)] == [11, 12, 13, 14]
  assert [style.apply(3, stock) for stock in (4, 9, 6, 11, 2)] == [3, 8, 8, 13, 3]


def test_standby_keeps_the_last_style_and_off_forgets_it():
  style = StockGapStyle()
  style.set_enabled(True)
  assert style.apply(3, 0) == 3  # nothing seen yet
  assert style.apply(3, 14) == 13
  assert [style.apply(3, stock) for stock in (0, 5, 10, 15)] == [13] * 4
  style.set_enabled(False)
  assert style.apply(3, 0) == 3
  style.set_enabled(True)
  assert style.apply(3, 0) == 3


@pytest.mark.parametrize("bars", [0, 5, 7])
def test_a_level_outside_one_to_four_gets_no_style(bars):
  style = StockGapStyle()
  style.set_enabled(True)
  assert style.apply(bars, 14) == bars


def send(stock, *, style, bars=3, enabled=True):
  cs = NS(
    scc_control={"ACC_ObjRelSpd": 0.0, "InfoDisplay": 0, "ZEROS_7": 1, "DISTANCE_SETTING": stock},
    softHoldActive=0, paddle_button_prev=0,
    out=NS(aEgo=0.0, vEgo=20.0, vEgoRaw=20.0, wheelSpeeds=NS(fl=20.0, fr=20.0, rl=20.0, rr=20.0),
           canValid=True, gearShifter="drive", brakePressed=False, gasPressed=False,
           brakeHoldActive=False, parkingBrake=False, cruiseState=NS(available=True, standstill=False)),
  )
  before = dict(cs.scc_control)
  hud = NS(leadDistanceBars=bars, leadVisible=False, signalStopObject=False)
  msg, accel = create_acc_control_scc2(
    CANPacker("hyundai_canfd_generated"), NS(ECAN=0), enabled, -0.5, -0.5, False, False, 80.0, hud,
    NS(carrot_cruise=0, jerk_u=2.0, jerk_l=1.0), cs, gap_style=style,
  )
  assert cs.scc_control == before
  parser = CANParser("hyundai_canfd_generated", [("SCC_CONTROL", 50)], 0)
  parser.update([1_000_000_000, [msg]])
  return dict(parser.vl["SCC_CONTROL"]), msg[1], accel


@pytest.mark.parametrize("enabled", [True, False])
def test_the_message_differs_only_in_the_gap_setting(enabled):
  style = StockGapStyle()
  _, none, _ = send(14, style=None, enabled=enabled)
  plain, off, accel = send(14, style=style, enabled=enabled)
  assert off == none  # off is byte for byte the message sent before
  style.set_enabled(True)
  styled, _, styled_accel = send(14, style=style, enabled=enabled)
  assert (plain["DISTANCE_SETTING"], styled["DISTANCE_SETTING"]) == (3, 13)
  assert {k for k in plain if plain[k] != styled[k]} <= {"DISTANCE_SETTING", "CHECKSUM"}
  assert accel == styled_accel


def test_every_style_fits_the_field():
  style = StockGapStyle()
  style.set_enabled(True)
  for stock, base in ((1, 0), (7, 5), (12, 10)):
    assert [send(stock, style=style, bars=bars)[0]["DISTANCE_SETTING"] for bars in (1, 2, 3, 4)] == [base + b for b in (1, 2, 3, 4)]


def test_controller_reads_the_setting_without_a_restart(monkeypatch):
  setting = {"StockGapColor": 1}
  params = NS(get_int=lambda key: setting.get(key, 0), get_bool=lambda key: False)
  controller, _, _, update = controller_prefix(monkeypatch, log.RadarState.new_message())
  controller.gap_style = StockGapStyle()
  controller.params = NS()
  controller.steerDeltaUpOrg = controller.steerDeltaDownOrg = 2
  monkeypatch.setattr(carcontroller, "Params", lambda: params)
  controller.frame = 0
  update()
  assert controller.gap_style.enabled
  setting["StockGapColor"] = 0
  controller.frame = 49
  update()
  assert controller.gap_style.enabled
  controller.frame = 50
  update()
  assert not controller.gap_style.enabled
