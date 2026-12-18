#!/bin/sh
# Fetch a pinned, minimal checkout of the two required upstream packages.
set -eu
dest="${1:-build/sdk}"
rev=aebe93a7db39ecfec01af40ba269b8456b733d94
if test -e "$dest"; then
  echo "Use a new destination, or pass your existing clean checkout directly to tools/build.py." >&2
  exit 2
fi
mkdir -p "$dest"
git -C "$dest" init --quiet
git -C "$dest" remote add origin https://github.com/DeepRoboticsLab/sdk_deploy.git
git -C "$dest" sparse-checkout init --cone
git -C "$dest" sparse-checkout set src/S10_sdk_deploy src/drdds
git -C "$dest" fetch --depth=1 --filter=blob:none origin "$rev"
git -C "$dest" checkout -q --detach "$rev"
test "$(git -C "$dest" rev-parse HEAD)" = "$rev"
git -C "$dest" status --porcelain --untracked-files=no
