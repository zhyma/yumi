#!/bin/bash
set -eo pipefail
umask 077
D=$(dirname "$(realpath "$0")")
cd "$D"
W=$(realpath "$D/../../work/round2-050")
sha256sum --quiet -c manifest.sha256
case "${1:-check}" in
  check) echo "Round 2 (0.5 deg) T5 + T6 + T7 file checks OK. No sockets opened." ;;
  capture)
    [[ $# == 1 && "$EUID" == 1000 && -t 0 ]] || exit 2
    S=$(mktemp -d "$W/session-XXXXXXXX")
    cp capture.sh recorder.py report.py "$S/"
    echo "Session: ${S##*/}"
    exec /bin/bash "$S/capture.sh" ;;
  listen)
    [[ $# == 2 && "$EUID" == 1000 && -t 0 && "$2" =~ ^session-[a-zA-Z0-9]{8}$ ]] || exit 2
    [[ -O "$W/$2" && ! -L "$W/$2" ]] || exit 2
    cd "$W/$2"
    exec env -i PATH=/usr/sbin:/usr/bin:/bin HOME="$W/home" D="$D" W="$W" LANG=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 \
      /bin/bash --noprofile --norc -c '
        set -eo pipefail
        source /opt/ros/jazzy/setup.bash
        source "$W/../v1/install/local_setup.bash"
        exec /usr/bin/python3 -Bu "$D/supervise.py"
      ' ;;
  *) echo 'check | capture | listen session-XXXXXXXX'; exit 2 ;;
esac
