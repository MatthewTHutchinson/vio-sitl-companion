"""Add a logged diagnostic beside upstream's ROS-free reference simulation.

Preserve upstream source and license headers. This test intentionally retains its
truth initialization and synthetic feature input; it is NOT image-based VIO.
"""

import argparse
from pathlib import Path

from integration.build import build


def generate(source_root, destination):
    source = (Path(source_root) / "ov_msckf/src/run_simulation.cpp").read_text()
    source = '#include <fstream>\n#include <iomanip>\n#include "state/State.h"\n' + source
    source = source.replace(
        "  // Load the config",
        """  if (argc < 3) { return 2; }
      std::ofstream trajectory(argv[2]);
      if (!trajectory) { return 3; }
      trajectory << "t_camera,t_imu,est_x,est_y,est_z,true_x,true_y,true_z,position_error_m,velocity_error_mps\\n";
      trajectory << std::setprecision(15);
      // Load the config""",
        1,
    )
    needle = (
        "        sys->feed_measurement_simulation(buffer_timecam, buffer_camids, buffer_feats);"
    )
    replacement = (
        needle
        + """
            auto state = sys->get_state();
            Eigen::Matrix<double, 17, 1> truth;
            const double t_imu = state->_timestamp + sim->get_true_parameters().calib_camimu_dt;
            if (sim->get_state(t_imu, truth)) {
              const auto p = state->_imu->pos();
              const auto g = truth.block<3,1>(5,0);
              trajectory << state->_timestamp << "," << t_imu << ","
                         << p(0) << "," << p(1) << "," << p(2) << ","
                         << g(0) << "," << g(1) << "," << g(2) << ","
                         << (p-g).norm() << ","
                         << (state->_imu->vel()-truth.block<3,1>(8,0)).norm() << "\\n";
            }
    """
    )
    if needle not in source:
        raise ValueError("reference runner injection point changed; review the upstream pin")
    Path(destination).write_text(source.replace(needle, replacement, 1))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project", default=str(Path(__file__).parent / "config/project.yaml"))
    build(parser.parse_args().project, reference=True)


if __name__ == "__main__":
    main()
