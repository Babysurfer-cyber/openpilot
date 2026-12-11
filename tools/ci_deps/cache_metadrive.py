"""Download and verify the locked MetaDrive wheel for CI builds."""

import argparse
import hashlib
from pathlib import Path
import re
import subprocess
import tempfile
import tomllib
from urllib.parse import urlsplit


PACKAGE = "metadrive-simulator"


def locked_wheel(lockfile: Path) -> tuple[str, str, str]:
  with lockfile.open("rb") as stream:
    lock = tomllib.load(stream)
  package = next(package for package in lock["package"] if package["name"] == PACKAGE)
  wheel, = package["wheels"]
  url, digest = str(wheel["url"]), str(wheel["hash"])
  parsed_url = urlsplit(url)
  filename = Path(parsed_url.path).name
  if parsed_url.scheme != "https" or not filename.endswith(".whl") or not re.fullmatch(r"sha256:[0-9a-f]{64}", digest):
    raise ValueError("uv.lock must specify a MetaDrive wheel URL and a SHA-256 hash")
  return url, filename, digest


def verified(path: Path, digest: str) -> bool:
  if not path.is_file():
    return False
  with path.open("rb") as stream:
    return hashlib.file_digest(stream, "sha256").hexdigest() == digest.removeprefix("sha256:")


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("action", choices=("prepare", "requirements"))
  parser.add_argument("--lockfile", type=Path, default=Path("uv.lock"))
  parser.add_argument("--cache-dir", type=Path, default=Path(__file__).resolve().parent / "wheels")
  args = parser.parse_args()
  url, filename, digest = locked_wheel(args.lockfile)
  path = args.cache_dir / filename

  if args.action == "requirements":
    if not verified(path, digest):
      raise SystemExit(f"Cached MetaDrive wheel does not match uv.lock: {path}")
    print(f"{PACKAGE} @ {path.resolve().as_uri()} --hash={digest}")
    return

  if not verified(path, digest):
    args.cache_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.cache_dir) as temp:
      download = Path(temp) / filename
      subprocess.run(["curl", "--fail", "--location", "--silent", "--show-error",
                      "--retry", "4", "--retry-all-errors", "--max-time", "45", "--retry-max-time", "90",
                      "--output", str(download), url], check=True)
      if not verified(download, digest):
        raise SystemExit("Downloaded MetaDrive wheel does not match uv.lock")
      download.replace(path)
  print(f"Verified {filename} against uv.lock")


if __name__ == "__main__":
  main()
