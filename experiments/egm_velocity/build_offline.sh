#!/usr/bin/env bash
# Build a simulation from the recorded model inputs. Never launch a listener,
# regenerate field manifests, or open the session datasets.
set -eo pipefail
lab=$(dirname "$(realpath "$0")")
stage=${1:-Round2-050}
case "$stage" in
    V1-lab) name=field ;;
    Cartesian) name=cart ;;
    Next) name=next ;;
    Resume) name=resume ;;
    Round2-050) name=round2-050 ;;
    *) echo "Unknown stage: $stage" >&2; exit 2 ;;
esac
d="$lab/outputs/$stage"
w="$lab/work/$name"
v1="$lab/outputs/V1"
export HOME="$w/home" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
mkdir -p "$HOME" "$w/proto"
source /opt/ros/jazzy/setup.bash
source "$lab/work/v1/install/local_setup.bash"
(cd "$v1" && sha256sum --quiet -c verified.sha256)
(cd "$d" && awk '$2 !~ /^\.\.\// {print}' manifest.sha256 | sha256sum --quiet -c -)
cd "$w"
protoc -I "$v1/src/abb_libegm/proto" --python_out=proto "$v1/src/abb_libegm/proto/egm.proto"
xacro "$lab/work/v1/install/yumi_description/share/yumi_description/urdf/yumi.urdf.xacro" yumi_setup:=default > yumi.urdf
case "$stage" in
    Cartesian|Next) python3 "$d/make_path.py" ;;
    Resume|Round2-050)
        python3 "$lab/outputs/Next/make_path.py"
        if [[ "$stage" == Round2-050 ]]; then
            sed -i '4,$d' path.hpp
            echo '}' >> path.hpp
        fi
        cp "$lab/fixtures/$name/"* .
        (cd "$d" && awk '$2 ~ /\/(anchor.hpp|home.txt|reference.txt|path.hpp)$/ {print}' manifest.sha256 | sha256sum --quiet -c -)
        ;;
esac
cmake -S "$d" -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
if [[ -f "$d/reference.txt" ]]; then
    python3 "$d/model.py" "$d/reference.txt"
else
    build/checkpath "$d/yumi.srdf" < reference.txt
fi
