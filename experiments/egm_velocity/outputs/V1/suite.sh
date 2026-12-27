#!/usr/bin/env bash
set -eo pipefail
[[ "$PWD" = "$(realpath "$V1/../../work/v1")" && "$(ip -o link show | cut -d: -f2 | xargs)" = lo ]] || exit 1
ip -br address
umask 077
ulimit -c 0
mkdir -p "$HOME" proto
export ROS_HOME="$HOME/.ros" ROS_DOMAIN_ID=117 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
protoc -I "$V1/src/abb_libegm/proto" --python_out=proto "$V1/src/abb_libegm/proto/egm.proto"
colcon build --paths "$V1/src/abb_libegm" "$V1/src/yumi"/{yumi_egm_hw,yumi_description,yumi_control} \
    --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
export PYTHONPATH="$PWD/proto:$PYTHONPATH"
colcon test --paths "$V1/src/yumi/yumi_egm_hw" --return-code-on-test-failure
colcon test-result --verbose
run=$(mktemp -d "$PWD/run-XXXXXXXX")
echo "V1 evidence: $run"
export V1_RUN="$run"
timeout 65 python3 "$V1/src/yumi/yumi_egm_hw/test/v1_loop.py"
