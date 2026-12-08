"""Build the standalone image replay adapter in the SSD experimental worktree.

The pinned original checkout stays untouched. CMake's existing cache supplies
OpenCV/Eigen/Ceres paths and the ENABLE_ROS=OFF configuration.
"""
from pathlib import Path
import shutil
import subprocess
ROOT=Path('/Volumes/Extreme-SSD-APFS/Development/vio-sitl')
SOURCE=ROOT/'src/open_vins-macos/ov_msckf'
CMAKE='/Volumes/Extreme-SSD-APFS/Development/PerceptionLab/venv/bin/cmake'
shutil.copy2(Path(__file__).with_name('run_euroc_mono.cpp'),SOURCE/'src/run_euroc_mono.cpp')
shutil.copy2(Path(__file__).parent/'integration/openvins/FcAiding.h',SOURCE/'src/FcAiding.h')
p=SOURCE/'cmake/ROS1.cmake'
s=p.read_text()
if 'add_executable(run_euroc_mono' not in s:
    s+='\nadd_executable(run_euroc_mono src/run_euroc_mono.cpp)\ntarget_link_libraries(run_euroc_mono ov_msckf_lib ${thirdparty_libraries})\n'
feature='target_compile_features(run_euroc_mono PRIVATE cxx_std_17)'
if feature not in s:s+='\n'+feature+'\n'
p.write_text(s)
subprocess.run([CMAKE,'-S',str(SOURCE),'-B',str(ROOT/'build/openvins'),'-DENABLE_ROS=OFF'],check=True)
subprocess.run([CMAKE,'--build',str(ROOT/'build/openvins'),'--target','run_euroc_mono','-j2'],check=True)
