"""Convert native OpenVINS CSV states using the existing MAVLink frame contract.

OpenVINS uses JPL world-to-IMU quaternions. The same numeric XYZW values encode
the inverse rotation in Hamilton convention (IMU-to-world). Upstream ROS1 pose
publication assigns these components directly: do not conjugate them again.
"""

from dataclasses import replace

from integration.estimates import DEFAULT_POLICY, validate_native


def convert_native(row, alignment, latest_sensor_time, max_age=0.2):
    policy = replace(DEFAULT_POLICY, max_state_age_s=max_age)
    return validate_native(row, latest_sensor_time, policy).convert(alignment, policy)
