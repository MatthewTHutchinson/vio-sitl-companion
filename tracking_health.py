"""Remember sustained estimator loss instead of trusting returning features.

One second is an explicit simulation policy, not a proven inertial coast limit.
After loss, this instance never re-enables output. Recovery needs a new validated
alignment/session; silently trusting the old local frame can inject drift.
Transport suppression must happen AFTER this check so intentional link outages
do not masquerade as estimator loss.
"""

from integration.estimates import Health
from native_vio_adapter import convert_native


class TrackingHealth(Health):
    """Compatibility interface for the historical experiment sender."""

    def convert(self, row, alignment, watermark):
        self.check(watermark)
        try:
            estimate = convert_native(row, alignment, watermark)
        except (ValueError, KeyError):
            if self.last_good is not None:
                self.state = "degraded"
            raise
        self.accepted(float(row["t_imu"]))
        return estimate
