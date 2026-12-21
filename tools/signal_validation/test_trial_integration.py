from openpilot.cereal import log


def test_existing_ioniq_and_new_tesla_fields_keep_independent_wire_ids():
  msg = log.ModelDataV2.new_message()
  values = {'autoTurnSignal': 'left', 'autoTurnSignalLaneChange': True,
            'autoTurnSignalDirection': 'right', 'autoTurnSignalRequestId': 987654321}
  for name, value in values.items():
    setattr(msg.meta, name, value)
  fields = msg.meta.schema.fields
  for name, ordinal in zip(values, (22, 23, 24, 25), strict=True):
    assert fields[name].proto.ordinal.explicit == ordinal
  with log.ModelDataV2.from_bytes(msg.to_bytes()) as decoded:
    for name, value in values.items():
      assert getattr(decoded.meta, name) == value
