"""carrot_serv ends a turn the car has already made (modelV2.meta.atcTurnDone from DesireHelper, AtcTurnBlinkerOff 1):
the turn item becomes "turn left/right done" with no turn deceleration; the guidance itself is still published."""
import pytest

from openpilot.selfdrive.carrot.tests.test_carrot_navi_atc import navi_drive, navigation_message  # noqa: F401

LEFT, RIGHT = 1, 2


def drive_turn(navi_drive, done, *, turn_type=12, distance=20, now=100.):  # noqa: F811
  navi_drive.sm.data['modelV2'].meta.atcTurnDone = done
  return navi_drive.update(now, message=navigation_message(turn_type=turn_type, distance=distance))


def test_completed_turn_ends_without_turn_deceleration(navi_drive):  # noqa: F811
  before = drive_turn(navi_drive, 0)
  assert before.atcType == 'turn left' and before.desiredSpeed < 200
  result = drive_turn(navi_drive, LEFT, now=100.05)
  assert result.atcType == 'turn left done'
  assert result.desiredSpeed >= 200, "no ATC deceleration for a turn already made"
  assert result.xTurnInfo == 1 and result.xDistToTurn == 20, "the navigation guidance is unchanged"
  assert navi_drive.serv.atc_turn_done_logged == 'turn left done'


@pytest.mark.parametrize(('done', 'turn_type', 'distance', 'expected'), (
  (RIGHT, 12, 20, 'turn left'),     # a completed turn of the other side
  (LEFT, 7, 100, 'fork left'),      # a fork is never ended
  (RIGHT, 6, 100, 'fork right'),
))
def test_other_items_are_not_ended(navi_drive, done, turn_type, distance, expected):  # noqa: F811
  result = drive_turn(navi_drive, done, turn_type=turn_type, distance=distance)
  assert result.atcType == expected and result.desiredSpeed < 200


def test_lost_model_messages_keep_the_existing_behavior(navi_drive):  # noqa: F811
  navi_drive.sm.alive['modelV2'] = False
  result = drive_turn(navi_drive, LEFT)
  assert result.atcType == 'turn left' and result.desiredSpeed < 200


def test_released_record_brings_the_turn_back(navi_drive):  # noqa: F811
  assert drive_turn(navi_drive, LEFT).atcType == 'turn left done'
  result = drive_turn(navi_drive, 0, now=100.05)   # DesireHelper released the record (new item, travel)
  assert result.atcType == 'turn left' and result.desiredSpeed < 200
  assert navi_drive.serv.atc_turn_done_logged == ''


def test_atc_control_off_still_publishes_none(navi_drive, monkeypatch):  # noqa: F811
  monkeypatch.setattr(navi_drive.serv.params, 'get_bool', lambda key: key == 'IsMetric')
  result = drive_turn(navi_drive, LEFT)
  assert result.atcType == 'none'
