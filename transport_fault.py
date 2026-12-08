"""Bounded one-shot transport outage on the simulation's FC timestamp timeline.

This suppresses odometry packets, not estimator input or heartbeat traffic.
Keeping acquisition timestamps unchanged prevents an outage from masquerading
as fresh data. No fault is active unless a scenario explicitly requests one.
"""

import math


class TransportOutage:
    def __init__(self, start_fc_us, duration_s):
        if not isinstance(start_fc_us, int) or start_fc_us < 0:
            raise ValueError("invalid outage start")
        if not math.isfinite(duration_s) or not 0 < duration_s <= 10:
            raise ValueError("outage duration must be in (0,10] seconds")
        self.start = start_fc_us
        self.end = start_fc_us + round(duration_s * 1e6)

    def phase(self, fc_us):
        if fc_us < self.start:
            return "pending"
        return "active" if fc_us < self.end else "complete"
