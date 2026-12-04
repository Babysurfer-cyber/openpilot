#!/usr/bin/env bash
set -exo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null && pwd)"

SOURCE_DIR="$(git -C $DIR rev-parse --show-toplevel)"
if [ -z "$TARGET_DIR" ]; then
  TARGET_DIR="$(mktemp -d)"
fi

# set git identity
source $DIR/identity.sh

echo "[-] Setting up target repo T=$SECONDS"

rm -rf $TARGET_DIR
mkdir -p $TARGET_DIR
cd $TARGET_DIR
cp -r $SOURCE_DIR/.git $TARGET_DIR
if command -v pre-commit >/dev/null 2>&1; then
  pre-commit uninstall || true
fi

cd "$TARGET_DIR"
if [ "${CI_FORK_RELEASE_BUILD:-0}" = 1 ]; then
  # CI-only staging: the fork need not mirror commaai's release branches.
  # Build the exact checked-out source in this disposable target repository.
  # Do not create or push any remote release branch.
  if [ "${CI:-}" != true ] || [ -n "${BRANCH:-}" ]; then
    echo "Fork release staging requires CI=true and no push branch" >&2
    exit 1
  fi
  SOURCE_SHA="$(git -C "$SOURCE_DIR" rev-parse HEAD)"
  git update-ref refs/heads/__nightly "$SOURCE_SHA"
  git symbolic-ref HEAD refs/heads/__nightly
  git read-tree "$SOURCE_SHA"
else
  echo "[-] bringing __nightly and devel in sync T=$SECONDS"
  git fetch --depth 1 origin __nightly
  git fetch --depth 1 origin devel
  git checkout -f --track origin/__nightly
  git reset --hard __nightly
  git checkout __nightly
  git reset --hard origin/devel
fi
git clean -xdff
git lfs uninstall

# remove everything except .git
echo "[-] erasing old openpilot T=$SECONDS"
find . -maxdepth 1 -not -path './.git' -not -name '.' -not -name '..' -exec rm -rf '{}' \;

# reset source tree
cd $SOURCE_DIR
git clean -xdff

# do the files copy
echo "[-] copying files T=$SECONDS"
cd $SOURCE_DIR
python3 ./release/release_files.py --null | xargs -0 -r cp -pR --parents -t "$TARGET_DIR/" --

# in the directory
cd $TARGET_DIR
rm -f panda/board/obj/panda.bin.signed

# include source commit hash and build date in commit
GIT_HASH=$(git --git-dir=$SOURCE_DIR/.git rev-parse HEAD)
GIT_COMMIT_DATE=$(git --git-dir=$SOURCE_DIR/.git show --no-patch --format='%ct %ci' HEAD)
DATETIME=$(date '+%Y-%m-%dT%H:%M:%S')
VERSION=$(cat $SOURCE_DIR/common/version.h | awk -F\" '{print $2}')

echo -n "$GIT_HASH" > git_src_commit
echo -n "$GIT_COMMIT_DATE" > git_src_commit_date

echo "[-] committing version $VERSION T=$SECONDS"
git add -f .
git status
git commit -a -m "openpilot v$VERSION release

date: $DATETIME
master commit: $GIT_HASH
"

# should be no submodules or LFS files
git submodule status
if [ ! -z "$(git lfs ls-files)" ]; then
  echo "LFS files detected!"
  exit 1
fi

# ensure files are within GitHub's limit
BIG_FILES="$(find . -type f -not -path './.git/*' -size +95M)"
if [ ! -z "$BIG_FILES" ]; then
  printf '\n\n\n'
  echo "Found files exceeding GitHub's 100MB limit:"
  echo "$BIG_FILES"
  exit 1
fi

if [ ! -z "$BRANCH" ]; then
  echo "[-] Pushing to $BRANCH T=$SECONDS"
  git push -f origin __nightly:$BRANCH
fi

echo "[-] done T=$SECONDS, ready at $TARGET_DIR"
