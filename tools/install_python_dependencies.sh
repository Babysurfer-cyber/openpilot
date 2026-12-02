#!/usr/bin/env bash
set -e

# Increase the pip timeout to handle TimeoutError
export PIP_DEFAULT_TIMEOUT=200

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"
ROOT="$DIR"/../
cd "$ROOT"

if ! command -v "uv" > /dev/null 2>&1; then
  echo "installing uv..."
  curl -LsSf https://astral.sh/uv/install.sh | sh
  UV_BIN="$HOME/.local/bin"
  PATH="$UV_BIN:$PATH"
fi

echo "updating uv..."
# ok to fail, can also fail due to installing with brew
uv self update || true

echo "installing python packages..."
sync_args=(--frozen --all-extras)
# Only opt-in CI builds omit the optional simulator; keep locked hashes for all installed packages.
if [[ "${OPENPILOT_CI_SKIP_METADRIVE:-0}" == "1" ]]; then
  echo "CI: omitting MetaDrive simulator (not verified by this build)"
  sync_args+=(--no-install-package metadrive-simulator)
fi
uv sync "${sync_args[@]}"
if [[ "${OPENPILOT_CI_EXTRA_DEPS:-0}" == "1" ]]; then
  uv pip install --python .venv/bin/python --require-hashes --no-deps --only-binary :all: -r "$DIR/ci-extra-requirements.txt"
  .venv/bin/python -c 'import kaitaistruct; assert kaitaistruct.API_VERSION >= (0, 9)'
fi
source .venv/bin/activate

echo "PYTHONPATH=${PWD}" > "$ROOT"/.env
if [[ "$(uname)" == 'Darwin' ]]; then
  echo "# msgq doesn't work on mac" >> "$ROOT"/.env
  echo "export ZMQ=1" >> "$ROOT"/.env
  echo "export OBJC_DISABLE_INITIALIZE_FORK_SAFETY=YES" >> "$ROOT"/.env
fi
