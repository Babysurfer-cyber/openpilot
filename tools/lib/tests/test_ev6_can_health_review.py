from dataclasses import replace

import pytest

from openpilot.tools.lib.ev6_can_health_review import Snapshot, compare


BASE = Snapshot(100, 0, 0, 0, 0, 0)
END = replace(BASE, time_ns=200)


def test_clean():
  assert compare(BASE, END) == ()


@pytest.mark.parametrize("field,flag", [
  ("total_errors", "total_errors_increased"),
  ("bus_off_count", "bus_off_count_increased"),
  ("tx_errors", "tx_errors_nonzero"),
  ("rx_errors", "rx_errors_nonzero"),
  ("bus_off", "bus_off"),
  ("error_warning", "error_warning"),
  ("error_passive", "error_passive"),
])
def test_fault(field, flag):
  value = True if isinstance(getattr(END, field), bool) else 1
  assert flag in compare(BASE, replace(END, **{field: value}))


@pytest.mark.parametrize("field", ["total_errors", "bus_off_count"])
def test_reset(field):
  assert field + "_reset_or_wrap" in compare(replace(BASE, **{field: 1}), END)


@pytest.mark.parametrize("end", [replace(END, bus=1), replace(END, time_ns=100)])
def test_interval(end):
  assert compare(BASE, end) == ("invalid_interval",)


def test_negative_counter():
  assert compare(BASE, replace(END, tx_errors=-1)) == ("invalid_counter",)


def test_existing_error():
  assert compare(replace(BASE, tx_errors=3), END) == ("tx_errors_nonzero",)
