"""Build the shared-state updaters in the existing SSD OpenVINS worktree."""
from pathlib import Path
import shutil
import subprocess
from integration.config import read_project, expand


def build(project_file):
    _,project=read_project(project_file)
    ov=expand(project['openvins'],{'workspace':project['workspace']})
    source=Path(ov['source']);repo=Path(__file__).resolve().parents[1]
    shutil.copy2(repo/'run_euroc_mono.cpp',source/'src/run_euroc_mono.cpp')
    shutil.copy2(repo/'integration/openvins/FcAiding.h',source/'src/FcAiding.h')
    cmake_file=source/'cmake/ROS1.cmake';text=cmake_file.read_text()
    if 'add_executable(run_euroc_mono' not in text:
        text+='\nadd_executable(run_euroc_mono src/run_euroc_mono.cpp)\ntarget_link_libraries(run_euroc_mono ov_msckf_lib ${thirdparty_libraries})\n'
    feature='target_compile_features(run_euroc_mono PRIVATE cxx_std_17)'
    if feature not in text:
        text+='\n# FC sensor updaters use C++17 optional for buffered measurements.\n'+feature+'\n'
    cmake_file.write_text(text)
    subprocess.run([ov['cmake'],'-S',str(source),'-B',ov['build'],'-DENABLE_ROS=OFF'],check=True)
    subprocess.run([ov['cmake'],'--build',ov['build'],'--target','run_euroc_mono',f"-j{ov['build_jobs']}"],check=True)
