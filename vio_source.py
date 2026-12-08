"""Select one estimator and its matching IMU clock for an entire experiment.

Never fall back to the other estimator when one stops producing good states:
that would silently change the local frame and invalidate frozen alignment.
"""

from pathlib import Path


def source_paths(run, source):
    run = Path(run)
    if source == "direct":
        return run / "live-vio.csv", run / "sensors/mav0/imu0/data.csv"
    if source == "fc":
        return run / "fc-live-vio.csv", run / "fc-input/mav0/imu0/data.csv"
    raise ValueError("unknown VIO source: " + str(source))


def validate_alignment_source(alignment, source):
    # Older recorded alignments predate source selection and were direct only.
    if alignment.get("vio_source", "direct") != source:
        raise ValueError("alignment belongs to a different VIO source")
