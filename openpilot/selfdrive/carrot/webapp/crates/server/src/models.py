# Prints the driving model choices for the web host, after an optional change.
# Every rule lives in sunnypilot/models/selection.py, shared with the device's own screen.
import json
import os
import sys

INVALID, CONFLICT = 2, 3

# Libraries may print. Keep the result pipe for this script.
output = os.fdopen(os.dup(1), 'w', encoding='utf-8')
os.dup2(2, 1)

from openpilot.common.params import Params
from openpilot.sunnypilot.models import selection

params = Params()
models = selection.status(params)
if len(sys.argv) == 3:
  choice, expected = sys.argv[1:]
  if models['selected'] != expected:
    sys.exit(CONFLICT)
  try:
    selection.select(params, choice)
  except ValueError:
    sys.exit(INVALID)
  models = selection.status(params)

json.dump(models, output, allow_nan=False)
output.flush()
