"""One-time frame registration and configurable output policy, separate from VIO."""
from collections import deque
import math
import numpy as np
from openvins_adapter import _quat_mul, _conj, _rotate, convert_odomimu


def interpolate(history, t, max_gap, quaternion=False):
    for (ta, a), (tb, b) in zip(history, list(history)[1:]):
        if ta <= t <= tb and 0 < tb-ta <= max_gap:
            weight = (t-ta)/(tb-ta)
            a, b = np.asarray(a), np.asarray(b)
            if quaternion and a@b < 0:
                b = -b
            value = (1-weight)*a+weight*b
            if quaternion:
                value /= np.linalg.norm(value)
            return value.tolist()
    return None


class Navigation:
    def __init__(self, bridge):
        self.config = bridge
        self.positions, self.attitudes = deque(), deque()
        self.alignment = None
        self.last_good = None
        self.progress_wall = None
        self.watermark = None
        self.lost = False

    def observe(self, message):
        kind = message.get_type()
        if kind == 'LOCAL_POSITION_NED':
            queue, value = self.positions, [message.x, message.y, message.z]
        elif kind == 'ATTITUDE_QUATERNION':
            queue, value = self.attitudes, [message.q1,message.q2,message.q3,message.q4]
        else:
            return
        t = message.time_boot_ms*.001
        if not all(math.isfinite(x) for x in value):
            return
        if queue and t <= queue[-1][0]:
            return
        queue.append((t, value))
        while queue and t-queue[0][0] > self.config['alignment']['history_s']:
            queue.popleft()

    def input_progress(self, watermark, wall):
        if watermark is not None and (self.watermark is None or watermark > self.watermark):
            self.watermark, self.progress_wall = watermark, wall
        if self.last_good is not None:
            if self.progress_wall is not None and wall-self.progress_wall >= self.config['navigation']['input_timeout_s']:
                self.lost = True
            if watermark-self.last_good >= self.config['navigation']['tracking_loss_s']:
                self.lost = True

    def convert(self, row):
        if self.lost:
            raise ValueError('tracking lost; a new session is required')
        policy = self.config['navigation']
        if row['initialized'] != '1' or row['visual_ready'] != '1':
            raise ValueError('waiting for visual initialization')
        t = float(row['t_imu'])
        age = self.watermark-t
        if not math.isfinite(age) or not 0 <= age <= policy['max_state_age_s']:
            raise ValueError('state outside freshness limit')
        support = int(row['msckf_features'])+int(row['slam_features'])
        if support < policy['minimum_visual_features']:
            raise ValueError('insufficient visual support')
        position = [float(row[k]) for k in ('x','y','z')]
        velocity = [float(row[k]) for k in ('vx','vy','vz')]
        qgi = [float(row['q_GtoI_'+k]) for k in ('w','x','y','z')]
        variances = [float(row[k]) for k in ('position_variance_bound','orientation_variance_bound','velocity_variance_bound')]
        limits = [policy['max_position_variance_m2'],policy['max_orientation_variance_rad2'],policy['max_velocity_variance_m2_s2']]
        if any(not math.isfinite(v) or not 0 < v <= limit for v, limit in zip(variances, limits)):
            raise ValueError('state outside covariance limits')
        if self.alignment is None:
            settings = self.config['alignment']
            # The input clock is FC time plus a configured constant correction.
            # Registration estimates a coordinate transform only, never latency.
            fc_time = t-self.config['sensors']['fc_to_input_offset_s']
            pfc = interpolate(self.positions, fc_time, settings['max_bracket_s'])
            qfc = interpolate(self.attitudes, fc_time, settings['max_bracket_s'], True)
            if pfc is None or qfc is None:
                raise ValueError('waiting for time-bracketed FC pose for alignment')
            qng = _quat_mul(_quat_mul(qfc, settings['q_body_imu_wxyz']), _conj(qgi))
            png = [a-b for a,b in zip(pfc, _rotate(qng,position))]
            self.alignment = dict(q_ned_global_wxyz=qng, p_ned_global_m=png,
                q_body_imu_wxyz=settings['q_body_imu_wxyz'],p_body_imu_m=settings['p_body_imu_m'],
                clock_offset_us=round(-self.config['sensors']['fc_to_input_offset_s']*1e6),
                reset_counter=policy['reset_counter'], method='initial time-matched FC pose')
        pvar, avar, vvar = variances
        pose, twist = [0.]*36, [0.]*36
        for j in range(3):
            pose[j*6+j]=pvar;pose[(j+3)*6+j+3]=avar;twist[j*6+j]=vvar
        odom = dict(frame_id='global',child_frame_id='imu',stamp_us=round(t*1e6),
            position_global_m=position,linear_velocity_global_m_s=velocity,
            orientation_xyzw=qgi[1:]+qgi[:1],pose_covariance_row_major=pose,twist_covariance_row_major=twist)
        quality = min(100,max(1,round(policy['quality_base']+policy['quality_per_feature']*support)))
        estimate = convert_odomimu(odom,self.alignment,quality)
        self.last_good=t
        return estimate
