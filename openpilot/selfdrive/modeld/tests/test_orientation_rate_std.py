import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import Plan
from openpilot.selfdrive.modeld.fill_model_msg import PublishState, fill_model_msg
from openpilot.selfdrive.modeld.parse_model_outputs import Parser


# Supercombo output layout (the external model catalog that held it was removed in ms-xy1.0).
OUTPUT_SLICES = {
  'lane_lines': (0, 528), 'lane_lines_prob': (528, 536), 'road_edges': (536, 800), 'meta': (800, 855),
  'desire_pred': (855, 887), 'pose': (887, 899), 'wide_from_device_euler': (899, 905), 'road_transform': (905, 917),
  'plan': (917, 1907), 'lead': (1907, 2051), 'lead_prob': (2051, 2054), 'desire_state': (2054, 2062),
  'action': (2062, 2066), 'hidden_state': (2066, 18450), 'pad': (18450, 18452),
}


def test_publish_real_schema_orientation_uncertainty_without_changing_predictions():
  raw = {key: np.zeros((1, stop-start), np.float32) for key, (start, stop) in OUTPUT_SLICES.items()}
  outputs = Parser().parse_outputs(raw)
  outputs['plan'][0, :, Plan.ORIENTATION_RATE] = np.arange(99, dtype=np.float32).reshape(33, 3) / 100
  original = outputs['plan'].copy()
  action = log.ModelDataV2.Action.new_message(desiredAcceleration=0.3, desiredCurvature=0.002)
  messages = []
  for scale in (0., 1.):
    expected = scale * np.arange(1, 100, dtype=np.float32).reshape(33, 3) / 1000
    outputs['plan_stds'][0, :, Plan.ORIENTATION_RATE] = expected
    message = log.Event.new_message()
    message.init('modelV2')
    fill_model_msg(message, outputs, action, PublishState(), 10, 10, 10, 0., 123, 0.04, True)
    with log.Event.from_bytes(message.to_bytes()) as decoded:
      rate = decoded.modelV2.orientationRate
      np.testing.assert_allclose([rate.xStd, rate.yStd, rate.zStd], expected.T)
      np.testing.assert_allclose([rate.x, rate.y, rate.z], original[0, :, Plan.ORIENTATION_RATE].T)
      data = decoded.to_dict()
    for key in ('xStd', 'yStd', 'zStd'):
      data['modelV2']['orientationRate'].pop(key)
    messages.append(data)
  assert messages[0] == messages[1]
  np.testing.assert_array_equal(outputs['plan'], original)
