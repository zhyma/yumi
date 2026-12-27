#!/bin/bash
set -eo pipefail
umask 077
D=$(dirname "$(realpath "$0")")
cd "$D"
echo "Capture directory: $D, user: $(id -un)"
if [[ "$EUID" != 1000 ]]; then echo 'Use the normal terry terminal. Do not sudo the script.'; exit 1; fi
if [[ -e egm.pcap || -e recorder.pid ]]; then echo 'This session is already in use or finished. Do not repeat.'; exit 1; fi
echo 'YuMi passive capture only. No ROS or robot commands. 900 seconds or 180000 frames maximum.'
/usr/bin/sudo /usr/bin/timeout --signal=INT 900 /usr/bin/tcpdump --immediate-mode -i enp0s31f6 -p -nn -s 1600 -U -c 180000 -w - 'udp and ((src host 192.168.125.1 and dst host 192.168.125.202 and (dst port 6510 or dst port 6511)) or (src host 192.168.125.202 and dst host 192.168.125.1 and (src port 6510 or src port 6511)))' | /usr/bin/python3 -I -B -u "$D/recorder.py"
