#!/usr/bin/env bash
set -eo pipefail
[[ $# == 0 ]] || { echo 'Usage: bash offline.sh'; exit 2; }
here=$(dirname "$(realpath "$0")")
out=$(realpath -m "$here/../../work/v1")
mkdir -p "$out"
exec env -i PATH=/usr/bin:/bin LANG=C.UTF-8 HOME="$out/home" USER="$(id -un)" \
    PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 V1="$here" \
    /usr/bin/bwrap --unshare-user --unshare-net --unshare-pid --die-with-parent \
    --ro-bind / / --dev /dev --proc /proc --tmpfs /tmp --tmpfs /dev/shm \
    --bind "$out" "$out" --chdir "$out" -- /bin/bash --noprofile --norc "$here/suite.sh"
