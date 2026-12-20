#!/usr/bin/env bash
# Inside a new ros:jazzy-ros-base container with --network none only.
set -eo pipefail
test -f /.dockerenv
test "$(ls /sys/class/net)" = lo
test "$ROS_DISTRO" = jazzy
test "$(uname -m)" = aarch64
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=84
export CMAKE_BUILD_PARALLEL_LEVEL=4 MAKEFLAGS=-j4 CCACHE_DISABLE=1
project="$(cd "$(dirname "$0")/../.." && pwd)"
sdk="$(cd "$1" && pwd)"
trial="$(mktemp -d)/ws"
python3 -B "$project/tools/overlay.py" "$sdk" "$trial"
cd "$trial"
src=src/S10_sdk_deploy
cp "$project"/tests/ros/fixture.{cpp,cmake} "$src/"
printf '\ninclude(fixture.cmake)\n' >>"$src/CMakeLists.txt"
colcon build --packages-up-to s10_sdk_deploy --cmake-args -DBUILD_PLATFORM=arm -DS10_PRECISION_GAIT=ON
source install/setup.bash
test -x install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy
grep -q 'S10_PRECISION_GAIT=1' build/s10_sdk_deploy/CMakeFiles/rl_deploy.dir/flags.make
ldd install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy >linked.txt
if grep 'not found' linked.txt; then exit 1; fi
timeout 160 python3 -B -u "$project/tests/ros/loopback.py" build/s10_sdk_deploy/s10_fixture "$src/policy/policy.onnx"
