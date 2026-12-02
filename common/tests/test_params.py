import pytest
import multiprocessing
import os
import uuid

from openpilot.common.params import Params, ParamKeyFlag, UnknownKeyName


def _read_blocking_param(key, results):
  params = Params()
  results.send(None)
  results.send(params.get(key, block=True))


class TestParams:
  def setup_method(self):
    self.params = Params()

  def test_params_put_and_get(self):
    self.params.put("DongleId", "cb38263377b873ee")
    assert self.params.get("DongleId") == "cb38263377b873ee"

  def test_params_non_ascii(self):
    st = b"\xe1\x90\xff"
    self.params.put("CarParams", st)
    assert self.params.get("CarParams") == st

  def test_params_get_cleared_manager_start(self):
    self.params.put("CarParams", b"test")
    self.params.put("DongleId", "cb38263377b873ee")
    assert self.params.get("CarParams") == b"test"

    undefined_param = self.params.get_param_path(uuid.uuid4().hex)
    with open(undefined_param, "w") as f:
      f.write("test")
    assert os.path.isfile(undefined_param)

    self.params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
    assert self.params.get("CarParams") is None
    assert self.params.get("DongleId") is not None
    assert not os.path.isfile(undefined_param)

  def test_params_two_things(self):
    self.params.put("DongleId", "bob")
    self.params.put("AthenadPid", 123)
    assert self.params.get("DongleId") == "bob"
    assert self.params.get("AthenadPid") == 123

  def _assert_blocking_read(self, key, value, write):
    assert self.params.get(key) is None

    # Keep the native blocking read in a process we can stop if setup or the write fails.
    ctx = multiprocessing.get_context("spawn")
    receiver, sender = ctx.Pipe(duplex=False)
    with receiver, sender:
      reader = ctx.Process(target=_read_blocking_param, args=(key, sender))
      reader.start()
      sender.close()
      try:
        assert receiver.poll(10), "blocking reader did not start"
        assert receiver.recv() is None
        assert not receiver.poll(0.1), "read returned before a value was written"
        write(key, value)
        assert receiver.poll(10), "blocking reader did not return after the write"
        assert receiver.recv() == value
      finally:
        reader.join(1)
        if reader.is_alive():
          reader.kill()
          reader.join()
        reader.close()

  def test_params_get_block(self):
    self._assert_blocking_read("CarParams", b"test", self.params.put)

  def test_params_unknown_key_fails(self):
    with pytest.raises(UnknownKeyName):
      self.params.get("swag")

    with pytest.raises(UnknownKeyName):
      self.params.get_bool("swag")

    with pytest.raises(UnknownKeyName):
      self.params.put("swag", "abc")

    with pytest.raises(UnknownKeyName):
      self.params.put_bool("swag", True)

  def test_remove_not_there(self):
    assert self.params.get("CarParams") is None
    self.params.remove("CarParams")
    assert self.params.get("CarParams") is None

  def test_get_bool(self):
    self.params.remove("IsMetric")
    assert not self.params.get_bool("IsMetric")

    self.params.put_bool("IsMetric", True)
    assert self.params.get_bool("IsMetric")

    self.params.put_bool("IsMetric", False)
    assert not self.params.get_bool("IsMetric")

    self.params.put("IsMetric", True)
    assert self.params.get_bool("IsMetric")

    self.params.put("IsMetric", False)
    assert not self.params.get_bool("IsMetric")

  def test_put_non_blocking_with_get_block(self):
    self._assert_blocking_read("CarParams", b"test", self.params.put_nonblocking)

  def test_put_bool_non_blocking_with_get_block(self):
    self._assert_blocking_read("IsMetric", True, self.params.put_bool_nonblocking)

  def test_params_all_keys(self):
    keys = Params().all_keys()

    # sanity checks
    assert len(keys) > 20
    assert len(keys) == len(set(keys))
    assert b"CarParams" in keys
