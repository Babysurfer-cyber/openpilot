#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
probe_build_dir="$(mktemp -d)"
trap 'rm -rf -- "$probe_build_dir"' EXIT

for test_name in test_fdcan_tx_queue_probe test_ev6_aprk_park_guard; do
  "${CC:-cc}" -std=c11 -Wall -Wextra -Werror "$script_dir/${test_name}.c" -o "$probe_build_dir/$test_name"
  "$probe_build_dir/$test_name"
done
