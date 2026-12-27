#!/bin/bash
set -euo pipefail
D=$(dirname "$(realpath "$0")")
W=$(realpath "$D/../../work/next")
cd "$W"
exec env -i HOME="$W/home" CASES="${*:-nominal early_edge late_edge mild swing right_swing slow_swing fast_missing missing duplicate fast_abort stall abort gap lost drift invalid freeze lag noauth wrongpose}" LANG=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin D="$D" W="$W" \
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
