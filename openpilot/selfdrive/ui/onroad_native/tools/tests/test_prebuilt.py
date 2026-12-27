"""The committed device library must come from the committed sources: the device refuses any other one."""
from openpilot.selfdrive.ui.onroad_native.tools import input_hash as ih


def test_the_committed_library_was_built_from_these_sources():
  folder = ih.ROOT / ih.WORKSPACE / 'prebuilt/aarch64'
  assert ih.check(folder, ih.input_hash(arch='aarch64'), arch='aarch64').is_file()
