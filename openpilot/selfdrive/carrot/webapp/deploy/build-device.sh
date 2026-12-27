#!/usr/bin/env bash
# Build the web that a C3X runs on an x86_64 Linux PC and put it into web_prebuilt/aarch64.
#
#   deploy/build-device.sh        # from a clean checkout of the commit to deliver
#
# Commit web_prebuilt/aarch64 afterwards. A device takes the new web with that commit.
# Needs Node and pnpm from web/.node-version and web/package.json, the Rust toolchain of
# rust-toolchain.toml with the aarch64 target, and gcc-aarch64-linux-gnu, g++-aarch64-linux-gnu.
set -euo pipefail

arch=aarch64
target=$arch-unknown-linux-gnu
cross=$arch-linux-gnu
cd "$(dirname "${BASH_SOURCE[0]}")/.."
root=$(git rev-parse --show-toplevel)
prebuilt=openpilot/selfdrive/carrot/web_prebuilt/$arch

if [[ -n $(git -C "$root" status --porcelain --untracked-files=normal --ignore-submodules=none) ]]; then
  echo "Commit the sources first. The package names the commit it was built from." >&2
  exit 1
fi
commit=$(git rev-parse HEAD)
export CARROT_WEB_BUILD_ID=$commit-$arch-candidate
export CARGO_TARGET_DIR=${CARGO_TARGET_DIR:-$PWD/target}
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=$cross-gcc
export CC_aarch64_unknown_linux_gnu=$cross-gcc CXX_aarch64_unknown_linux_gnu=$cross-g++ AR_aarch64_unknown_linux_gnu=$cross-ar

(cd web && pnpm install --frozen-lockfile && pnpm run build)

CARROT_WEB_ARCH=$arch CXX=$cross-g++ bash deploy/build-native.sh --candidate
export CARROT_WEB_NATIVE_DIR=$PWD/out/native
source "$CARROT_WEB_NATIVE_DIR/env.sh"
cargo build --locked --release --target $target -p cereal-bridge --bin carrot-collector
cargo build --locked --release --target $target -p carrot-web --features candidate --bin carrot-web
CARROT_VISION_TARGET=$target bash deploy/build-vision.sh

stage=$(mktemp -d)
trap 'rm -rf -- "$stage"' EXIT
RUNNER_TEMP=$stage CARGO_TARGET_DIR=$CARGO_TARGET_DIR/$target CXX=$cross-g++ node deploy/preflight.mjs --candidate
archive=$stage/carrot-web-$arch.tar.gz
tar -C "$stage/carrot-web-candidate-$arch" -czf "$archive" .
node deploy/offline.mjs --local "$stage/release" "$root" "$archive" "$commit" $arch
rm -rf -- "${root:?}/$prebuilt"
mkdir -p "$root/$(dirname "$prebuilt")"
cp -r "$stage/release/web_prebuilt/$arch" "$root/$prebuilt"
du -sh "$root/$prebuilt"
