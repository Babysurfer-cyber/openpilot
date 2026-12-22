"""Start navigation with the real Params registry, not a permissive fake."""
import os

import pytest

from openpilot.common.params import Params, UnknownKeyName
from openpilot.selfdrive.carrot import carrot_serv


def test_optional_settings_use_defaults_for_unregistered_native_keys(tmp_path):
  params = Params(str(tmp_path / "params"))
  serv = carrot_serv.CarrotServ.__new__(carrot_serv.CarrotServ)
  serv.params = params
  key = "CarrotServUnregisteredRegressionKey"
  with pytest.raises(UnknownKeyName):
    params.get_int(key)
  assert serv._get_int_param(key, 17) == 17
  assert serv._get_bool_param(key, True) is True


def test_navigation_starts_with_native_registered_defaults(tmp_path, monkeypatch):
  params = Params(str(tmp_path / "params"))
  # Use the same registered defaults that manager supplies on a fresh device.
  for key in params.all_keys():
    value = params.get_default_value(key)
    if value is not None:
      params.put(key, value)
  monkeypatch.setattr(carrot_serv, "Params", lambda *args: params)
  serv = carrot_serv.CarrotServ()
  serv.update_params()
  # ms-xy1.0: the ms-xy highway ATC settings are registered; their defaults
  # must not prevent any camera, bump or external-navigation output from starting.
  assert (serv.atcHighwayMode, serv.atcHighwaySpeed) == (0, 0)
  assert not serv.vehicleNaviRouteDrive

  # Avoid relying on the filesystem clock advancing between two quick writes.
  os.utime(params.get_param_path(), (1, 1))
  serv._refresh_params()
  assert serv._params_stamp is not None
  new_mode = 0 if serv.autoTurnControl else 1
  params.put_int("AutoTurnControl", new_mode)
  serv._refresh_params()
  assert serv.autoTurnControl == new_mode


@pytest.mark.parametrize('setting, lang', [('ko', 'ko'), ('main_ko', 'ko'), ('zh-CHS', 'zh'), ('en', 'en')])
def test_camera_descriptions_follow_the_device_language(tmp_path, monkeypatch, setting, lang):
  params = Params(str(tmp_path / "params"))
  for key in params.all_keys():
    value = params.get_default_value(key)
    if value is not None:
      params.put(key, value)
  params.put("LanguageSetting", setting)
  monkeypatch.setattr(carrot_serv, "Params", lambda *args: params)
  serv = carrot_serv.CarrotServ()
  serv.update_params()
  assert serv.lang == lang
