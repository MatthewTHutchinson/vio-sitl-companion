"""Remember sustained estimator loss instead of trusting returning features.

One second is an explicit simulation policy, not a proven inertial coast limit.
After loss, this instance never re-enables output. Recovery needs a new validated
alignment/session; silently trusting the old local frame can inject drift.
Transport suppression must happen AFTER this check so intentional link outages
do not masquerade as estimator loss.
"""
import math
from native_vio_adapter import convert_native

class TrackingHealth:
    def __init__(self,loss_seconds=1.,input_timeout_seconds=2.):
        if not math.isfinite(loss_seconds) or loss_seconds<=0:raise ValueError('invalid tracking-loss duration')
        if not math.isfinite(input_timeout_seconds) or input_timeout_seconds<=0:raise ValueError('invalid input timeout')
        self.loss_seconds=loss_seconds;self.last_good=None;self.last_watermark=None
        self.state='waiting';self.reason=None
        self.input_timeout_seconds=input_timeout_seconds
        self.wall_watermark=None;self.last_progress_wall=None;self.last_poll_wall=None

    def observe_input(self,now,watermark):
        """Watch sensor progress with the host monotonic clock, even with no row.

        Simulation time can freeze; that must not also freeze failure detection.
        A deliberate simulator pause longer than this deadline ends the healthy
        session too. Resuming input does not erase the loss.
        """
        if not math.isfinite(now):raise ValueError('invalid monotonic clock')
        if self.last_poll_wall is not None and now<self.last_poll_wall:raise ValueError('host monotonic clock reversed')
        self.last_poll_wall=now
        if watermark is not None and math.isfinite(watermark):
            if self.wall_watermark is None or watermark>self.wall_watermark:
                self.wall_watermark=watermark;self.last_progress_wall=now
        if self.last_good is not None and self.last_progress_wall is not None and now-self.last_progress_wall>=self.input_timeout_seconds:
            self.state='lost';self.reason=self.reason or 'sensor input stopped advancing'

    def convert(self,row,alignment,watermark):
        if not math.isfinite(watermark):raise ValueError('invalid sensor watermark')
        if self.last_watermark is not None and watermark<self.last_watermark:
            self.state='lost';self.reason='sensor clock reversed'
        self.last_watermark=watermark
        # Check the elapsed gap BEFORE accepting a returning healthy row.
        if self.last_good is not None and watermark-self.last_good>=self.loss_seconds:
            self.state='lost';self.reason=self.reason or 'sustained tracking loss'
        if self.state=='lost':raise ValueError(self.reason+'; validated new session required')
        try:estimate=convert_native(row,alignment,watermark)
        except (ValueError,KeyError):
            if self.last_good is not None:self.state='degraded'
            raise
        # Use measurement time, not poll time: repeatedly reading an old row
        # must never keep an estimator healthy forever.
        self.last_good=float(row['t_imu']);self.state='tracking'
        return estimate
