from types import SimpleNamespace

import pytest

from openpilot.selfdrive.frogpilot.fleetmanager import helpers as fleet


@pytest.mark.parametrize("status, features, confirmed", [
  (200, [{"geometry": {"coordinates": [127.5, 37.5]}}], True),
  (200, [], False),
  (404, [], False),
])
def test_name_lookup_only_confirms_a_resolved_destination(monkeypatch, status, features, confirmed):
  visits = []
  monkeypatch.setattr(fleet, "get_public_token", lambda: "test")
  monkeypatch.setattr(fleet, "get_last_lon_lat", lambda: (0, 0))
  monkeypatch.setattr(fleet, "nav_confirmed", visits.append)

  def request(url):
    assert "Central%20Station" in url
    return SimpleNamespace(status_code=status, json=lambda: {"features": features})

  monkeypatch.setattr(fleet.requests, "get", request)

  destination, valid = fleet.set_destination({"place_name": "Central Station"}, True)
  assert valid is confirmed
  if confirmed:
    assert visits == [destination]
    assert (destination["lon"], destination["lat"], destination["save_type"]) == (127.5, 37.5, "recent")
  else:
    assert not visits
    assert destination == {"place_name": "Central Station"}


def test_direct_coordinates_do_not_require_geocoding(monkeypatch):
  visits = []
  monkeypatch.setattr(fleet, "nav_confirmed", visits.append)
  monkeypatch.setattr(fleet, "get_public_token", lambda: pytest.fail("direct coordinates require no token"))

  destination, valid = fleet.set_destination({"longitude": 0, "latitude": 0}, False)
  assert valid
  assert visits == [destination]
  assert (destination["lon"], destination["lat"]) == (0, 0)
