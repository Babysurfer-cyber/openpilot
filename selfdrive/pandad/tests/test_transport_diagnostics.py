import subprocess
from pathlib import Path


def test_firmware_transport_accounting(tmp_path):
  root = Path(__file__).resolve().parents[3]
  source = root / "panda/tests/transport/test_transport_diagnostics.c"
  binary = tmp_path / "test_transport_diagnostics"
  subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                  "-I", str(root / "panda/board"), str(source), "-o", str(binary)], check=True)
  subprocess.run([str(binary)], check=True)
