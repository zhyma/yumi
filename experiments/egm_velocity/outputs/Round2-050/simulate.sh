#!/bin/bash
set -euo pipefail
D=$(dirname "$(realpath "$0")")
W=$(realpath "$D/../../work/round2-050")
cd "$W"
exec env -i HOME="$W/home" CASES="${*:-nominal edges swing peak abort gap wrongpose noauth missing duplicate early late}" LANG=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin D="$D" W="$W" \
  bwrap --unshare-user --unshare-net --unshare-pid --die-with-parent --ro-bind / / --dev /dev --proc /proc --tmpfs /tmp --bind "$W" "$W" --chdir "$W" -- \
  bash --noprofile --norc -c '
    set -eo pipefail
    source /opt/ros/jazzy/setup.bash
    source "$W/../v1/install/local_setup.bash"
    export PYTHONPATH="$W/proto:$PYTHONPATH"
    ip -br address
    failed=0
    for test in $CASES; do
       timeout 95 python3 -B "$D/sim.py" "$test" || failed=1
    done
    exit "$failed"
  '
