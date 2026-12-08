"""One-time frame registration and configurable output policy, separate from VIO."""

import math
from collections import deque

import numpy as np

from integration.estimates import Health, validate_native
from integration.frames import conj as _conj
from integration.frames import quat_mul as _quat_mul
from integration.frames import rotate as _rotate
from integration.schema import NavigationPolicy, model


def interpolate(history, t, max_gap, quaternion=False):
    for (ta, a), (tb, b) in zip(history, list(history)[1:]):
        if ta <= t <= tb and 0 < tb - ta <= max_gap:
            weight = (t - ta) / (tb - ta)
            a, b = np.asarray(a), np.asarray(b)
            if quaternion and a @ b < 0:
                b = -b
            value = (1 - weight) * a + weight * b
            if quaternion:
                value /= np.linalg.norm(value)
            return value.tolist()
    return None


class Navigation:
    def __init__(self, bridge):
        self.config = bridge
        self.positions, self.attitudes = deque(), deque()
        self.alignment = None
        self.policy = model(NavigationPolicy, bridge["navigation"], "navigation")
        self.health = Health(self.policy.tracking_loss_s, self.policy.input_timeout_s)
        self.watermark = None

    def observe(self, message):
        kind = message.get_type()
        if kind == "LOCAL_POSITION_NED":
            queue, value = self.positions, [message.x, message.y, message.z]
        elif kind == "ATTITUDE_QUATERNION":
            queue, value = self.attitudes, [message.q1, message.q2, message.q3, message.q4]
        else:
            return
        t = message.time_boot_ms * 0.001
        if not all(math.isfinite(x) for x in value):
            return
        if queue and t <= queue[-1][0]:
            return
        queue.append((t, value))
        while queue and t - queue[0][0] > self.config["alignment"]["history_s"]:
            queue.popleft()

    def input_progress(self, watermark, wall):
        self.health.observe_input(wall, watermark)
        if watermark is not None:
            self.watermark = watermark
            self.health.check(watermark, raise_lost=False)

    def convert(self, row):
        if self.watermark is None:
            raise ValueError("waiting for sensor input")
        self.health.check(self.watermark)
        state = validate_native(row, self.watermark, self.policy)
        t, position, qgi = state.time_s, state.position_m, state.q_global_to_imu_wxyz
        if self.alignment is None:
            settings = self.config["alignment"]
            # The input clock is FC time plus a configured constant correction.
            # Registration estimates a coordinate transform only, never latency.
            fc_time = t - self.config["sensors"]["fc_to_input_offset_s"]
            pfc = interpolate(self.positions, fc_time, settings["max_bracket_s"])
            qfc = interpolate(self.attitudes, fc_time, settings["max_bracket_s"], True)
            if pfc is None or qfc is None:
                raise ValueError("waiting for time-bracketed FC pose for alignment")
            qng = _quat_mul(_quat_mul(qfc, settings["q_body_imu_wxyz"]), _conj(qgi))
            png = [a - b for a, b in zip(pfc, _rotate(qng, position))]
            self.alignment = dict(
                q_ned_global_wxyz=qng,
                p_ned_global_m=png,
                q_body_imu_wxyz=settings["q_body_imu_wxyz"],
                p_body_imu_m=settings["p_body_imu_m"],
                clock_offset_us=round(-self.config["sensors"]["fc_to_input_offset_s"] * 1e6),
                reset_counter=self.policy.reset_counter,
                method="initial time-matched FC pose",
            )
        estimate = state.convert(self.alignment, self.policy)
        self.health.accepted(t)
        return estimate
