#!/bin/bash
set -eo pipefail
D=$(dirname "$(realpath "$0")")
W=$(realpath "$D/../../work/next")
cd "$D"
(cd ../V1; sha256sum --quiet -c verified.sha256)
export HOME="$W/home" PYTHONDONTWRITEBYTECODE=1
mkdir -p "$HOME" "$W/proto"
source /opt/ros/jazzy/setup.bash
source "$W/../v1/install/local_setup.bash"
protoc -I ../V1/src/abb_libegm/proto --python_out="$W/proto" ../V1/src/abb_libegm/proto/egm.proto
xacro "$W/../v1/install/yumi_description/share/yumi_description/urdf/yumi.urdf.xacro" yumi_setup:=default > "$W/yumi.urdf"
(cd "$W"; OPENBLAS_NUM_THREADS=1 python3 "$D/make_path.py")
cmake -S . -B "$W/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$W/build" -j2
cd "$W"
python3 "$D/model.py" "$D/reference.txt"
