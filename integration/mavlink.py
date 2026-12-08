"""One MAVLink 2 dialect owner; ODOMETRY is not available in MAVLink 1."""

import os

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402

# Also handles a library that imported mavutil before this application.
mavutil.set_dialect("ardupilotmega")
