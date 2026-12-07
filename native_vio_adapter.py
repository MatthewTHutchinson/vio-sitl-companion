"""Convert native OpenVINS CSV states using the existing MAVLink frame contract.

OpenVINS uses JPL world-to-IMU quaternions. The same numeric XYZW values encode
the inverse rotation in Hamilton convention (IMU-to-world). Upstream ROS1 pose
publication assigns these components directly: do not conjugate them again.
"""
import math
from openvins_adapter import convert_odomimu

def convert_native(row,alignment,latest_sensor_time,max_age=0.2):
    if row['initialized']!='1' or row['visual_ready']!='1':
        raise ValueError('filter not visually ready')
    t=float(row['t_imu']);age=latest_sensor_time-t
    if not math.isfinite(age) or not 0<=age<=max_age:
        raise ValueError('stale or future estimate')
    support=int(row['msckf_features'])+int(row['slam_features'])
    if support<10:raise ValueError('insufficient visual support')
    p,a,v=[float(row[k]) for k in ['position_variance_bound','orientation_variance_bound','velocity_variance_bound']]
    if any(not math.isfinite(x) or x<=0 for x in [p,a,v]) or p>1 or a>0.25 or v>1:
        raise ValueError('covariance unavailable or above development gate')
    pose=[0.]*36;twist=[0.]*36
    for j in range(3):pose[j*6+j]=p;pose[(j+3)*6+j+3]=a;twist[j*6+j]=v
    odom=dict(frame_id='global',child_frame_id='imu',stamp_us=round(t*1e6),
      position_global_m=[float(row[k]) for k in ['x','y','z']],
      linear_velocity_global_m_s=[float(row[k]) for k in ['vx','vy','vz']],
      orientation_xyzw=[float(row['q_GtoI_'+k]) for k in ['x','y','z','w']],
      pose_covariance_row_major=pose,twist_covariance_row_major=twist)
    # This is an explicit development policy, not a calibrated probability.
    return convert_odomimu(odom,alignment,quality=min(100,50+support))
