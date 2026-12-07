"""Add a logged diagnostic beside upstream's ROS-free reference simulation.

Preserve upstream source and license headers. This test intentionally retains its
truth initialization and synthetic feature input; it is NOT image-based VIO.
"""
from pathlib import Path
import subprocess
ROOT = Path('/Volumes/Extreme-SSD-APFS/Development/vio-sitl')
SOURCE = ROOT/'src/open_vins-macos/ov_msckf'
source = (SOURCE/'src/run_simulation.cpp').read_text()
source = '#include <fstream>\n#include <iomanip>\n#include "state/State.h"\n' + source
source = source.replace('  // Load the config', '''  if (argc < 3) { return 2; }
  std::ofstream trajectory(argv[2]);
  if (!trajectory) { return 3; }
  trajectory << "t_camera,t_imu,est_x,est_y,est_z,true_x,true_y,true_z,position_error_m,velocity_error_mps\\n";
  trajectory << std::setprecision(15);
  // Load the config''',1)
needle='        sys->feed_measurement_simulation(buffer_timecam, buffer_camids, buffer_feats);'
replacement=needle+'''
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
'''
assert needle in source
(SOURCE/'src/run_reference_logged.cpp').write_text(source.replace(needle,replacement,1))
p=SOURCE/'cmake/ROS1.cmake';s=p.read_text()
if 'add_executable(run_reference_logged' not in s:
 p.write_text(s+'\nadd_executable(run_reference_logged src/run_reference_logged.cpp)\ntarget_link_libraries(run_reference_logged ov_msckf_lib ${thirdparty_libraries})\n')
cmake='/Volumes/Extreme-SSD-APFS/Development/PerceptionLab/venv/bin/cmake'
# Regenerate the build graph before asking Make for a newly added target.
# Existing cache entries retain the ROS-free configuration and SSD dependencies.
subprocess.run([cmake, '-S', str(SOURCE), '-B', str(ROOT/'build/openvins')], check=True)
subprocess.run([cmake,'--build',str(ROOT/'build/openvins'),'--target','run_reference_logged','-j2'],check=True)
