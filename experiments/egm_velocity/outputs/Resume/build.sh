#!/bin/bash
set -eo pipefail
D=$(dirname "$(realpath "$0")")
W=$(realpath "$D/../../work/resume")
export HOME="$W/home" PYTHONDONTWRITEBYTECODE=1
mkdir -p "$HOME" "$W/proto"
source /opt/ros/jazzy/setup.bash
source "$W/../v1/install/local_setup.bash"
cp "$W/../next/path.hpp" "$W/path.hpp"
(cd "$W"; python3 "$D/anchor.py")
cp "$W/../next/yumi.urdf" "$W/yumi.urdf"
protoc -I "$D/../V1/src/abb_libegm/proto" --python_out="$W/proto" "$D/../V1/src/abb_libegm/proto/egm.proto"
cmake -S "$D" -B "$W/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$W/build" -j2
cd "$W"
build/checkpath "$D/yumi.srdf" < reference.txt
