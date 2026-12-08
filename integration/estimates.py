"""Shared native-state validation and loss policy for live and replay senders."""

import math
from dataclasses import dataclass
from typing import Any, Mapping

from integration.schema import NavigationPolicy
from openvins_adapter import convert_odomimu

DEFAULT_POLICY = NavigationPolicy(
    output_enabled=True,
    output_rate_hz=20.0,
    telemetry_rate_hz=20.0,
    max_state_age_s=0.2,
    minimum_visual_features=10,
    max_position_variance_m2=1.0,
    max_velocity_variance_m2_s2=1.0,
    max_orientation_variance_rad2=0.25,
    quality_base=50,
    quality_per_feature=1.0,
    tracking_loss_s=1.0,
    input_timeout_s=2.0,
    reset_counter=0,
)


@dataclass(frozen=True)
class NativeState:
    time_s: float
    position_m: list[float]
    velocity_m_s: list[float]
    q_global_to_imu_wxyz: list[float]
    variances: list[float]
    support: int

    def convert(self, alignment: Mapping[str, Any], policy: NavigationPolicy) -> dict[str, Any]:
        pose, twist = [0.0] * 36, [0.0] * 36
        pvar, avar, vvar = self.variances
        for j in range(3):
            pose[j * 6 + j] = pvar
            pose[(j + 3) * 6 + j + 3] = avar
            twist[j * 6 + j] = vvar
        q = self.q_global_to_imu_wxyz
        odom = dict(
            frame_id="global",
            child_frame_id="imu",
            stamp_us=round(self.time_s * 1e6),
            position_global_m=self.position_m,
            linear_velocity_global_m_s=self.velocity_m_s,
            orientation_xyzw=q[1:] + q[:1],
            pose_covariance_row_major=pose,
            twist_covariance_row_major=twist,
        )
        quality = min(
            100, max(1, round(policy.quality_base + policy.quality_per_feature * self.support))
        )
        return convert_odomimu(odom, alignment, quality)


def validate_native(
    row: Mapping[str, str], watermark: float, policy: NavigationPolicy = DEFAULT_POLICY
) -> NativeState:
    if row["initialized"] != "1" or row["visual_ready"] != "1":
        raise ValueError("filter not visually ready")
    t = float(row["t_imu"])
    age = watermark - t
    if not math.isfinite(age) or not 0 <= age <= policy.max_state_age_s:
        raise ValueError("stale or future estimate")
    support = int(row["msckf_features"]) + int(row["slam_features"])
    if support < policy.minimum_visual_features:
        raise ValueError("insufficient visual support")
    variances = [
        float(row[k])
        for k in (
            "position_variance_bound",
            "orientation_variance_bound",
            "velocity_variance_bound",
        )
    ]
    limits = [
        policy.max_position_variance_m2,
        policy.max_orientation_variance_rad2,
        policy.max_velocity_variance_m2_s2,
    ]
    if any(not math.isfinite(v) or not 0 < v <= lim for v, lim in zip(variances, limits)):
        raise ValueError("covariance unavailable or above development gate")
    position = [float(row[k]) for k in ("x", "y", "z")]
    velocity = [float(row[k]) for k in ("vx", "vy", "vz")]
    q = [float(row["q_GtoI_" + k]) for k in ("w", "x", "y", "z")]
    if (
        not all(math.isfinite(v) for v in position + velocity + q)
        or abs(sum(v * v for v in q) - 1) > 1e-5
    ):
        raise ValueError("invalid pose or quaternion")
    return NativeState(t, position, velocity, q, variances, support)


class Health:
    """Loss is latched. A returning frame cannot erase a long measurement gap."""

    def __init__(self, loss_seconds: float = 1.0, input_timeout_seconds: float = 2.0) -> None:
        if not math.isfinite(loss_seconds) or loss_seconds <= 0:
            raise ValueError("invalid tracking-loss duration")
        if not math.isfinite(input_timeout_seconds) or input_timeout_seconds <= 0:
            raise ValueError("invalid input timeout")
        self.loss_seconds = loss_seconds
        self.input_timeout_seconds = input_timeout_seconds
        self.last_good: float | None = None
        self.last_watermark: float | None = None
        self.wall_watermark: float | None = None
        self.last_progress_wall: float | None = None
        self.last_poll_wall: float | None = None
        self.state = "waiting"
        self.reason: str | None = None

    def observe_input(self, now: float, watermark: float | None) -> None:
        if not math.isfinite(now):
            raise ValueError("invalid monotonic clock")
        if self.last_poll_wall is not None and now < self.last_poll_wall:
            raise ValueError("host monotonic clock reversed")
        self.last_poll_wall = now
        if watermark is not None and math.isfinite(watermark):
            if self.wall_watermark is None or watermark > self.wall_watermark:
                self.wall_watermark, self.last_progress_wall = watermark, now
        if (
            self.last_good is not None
            and self.last_progress_wall is not None
            and now - self.last_progress_wall >= self.input_timeout_seconds
        ):
            self.state, self.reason = "lost", self.reason or "sensor input stopped advancing"

    def check(self, watermark: float, raise_lost: bool = True) -> None:
        if not math.isfinite(watermark):
            raise ValueError("invalid sensor watermark")
        if self.last_watermark is not None and watermark < self.last_watermark:
            self.state, self.reason = "lost", "sensor clock reversed"
        self.last_watermark = watermark
        if self.last_good is not None and watermark - self.last_good >= self.loss_seconds:
            self.state, self.reason = "lost", self.reason or "sustained tracking loss"
        if self.state == "lost" and raise_lost:
            raise ValueError(str(self.reason) + "; validated new session required")

    def accepted(self, measurement_s: float) -> None:
        self.last_good, self.state = measurement_s, "tracking"
