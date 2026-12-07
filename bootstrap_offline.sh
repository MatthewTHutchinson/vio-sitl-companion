#!/bin/sh
# Use the exact MAVLink source bundled with the pinned ArduPilot checkout.
set -eu
root=/Volumes/Extreme-SSD-APFS/Development/vio-sitl/src/ardupilot/modules/mavlink
python=/opt/homebrew/bin/python3.12
"$python" -m venv .venv
site=.venv/lib/python3.12/site-packages
cp -R "$root/pymavlink" "$site/"
cp -R "$root/message_definitions" "$site/"
MAVLINK20=1 .venv/bin/python -c 'from pymavlink import mavutil; assert mavutil.mavlink.MAVLINK_MSG_ID_ODOMETRY == 331'
printf '%s\n' 'Offline pymavlink ready; use MAVLINK20=1 .venv/bin/python'
