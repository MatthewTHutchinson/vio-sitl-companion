"""Create an isolated fixed-camera Iris scene; upstream assets remain unchanged."""

import shutil
import xml.etree.ElementTree as E
from pathlib import Path


def main():
    ROOT = Path("/Volumes/Extreme-SSD-APFS/Development/vio-sitl")
    UPSTREAM = ROOT / "src/ardupilot_gazebo"
    SCENE = ROOT / "simulation"
    SCENE.mkdir(exist_ok=True)
    for name in ["iris_with_ardupilot", "iris_with_standoffs"]:
        shutil.copytree(UPSTREAM / "models" / name, SCENE / "models" / name, dirs_exist_ok=True)
    p = SCENE / "models/iris_with_ardupilot/model.sdf"
    t = E.parse(p)
    # Docker publishes this port only on the Mac loopback interface.
    t.getroot().find(".//fdm_addr").text = "0.0.0.0"
    # Synchronize SITL to physics time. Upstream no_time_sync=1 silently selects
    # simulator AHRS (type 10), which cannot validate EKF-controlled flight.
    t.getroot().find(".//no_time_sync").text = "0"
    t.write(p, encoding="unicode")
    p = SCENE / "models/iris_with_standoffs/model.sdf"
    t = E.parse(p)
    m = t.getroot().find("model")
    # Preserve the generated IMU topic: ArduPilotPlugin subscribes to its scoped name.
    # Preserve upstream IMU's 180-degree X rotation. It must enter calibration.
    base = m.find("link[@name='base_link']")
    base.append(
        E.fromstring("""<sensor name="vio_camera" type="camera">
    <pose>0.12 0 0.05 0 0 0</pose><topic>/vio/camera</topic>
    <always_on>1</always_on><update_rate>20</update_rate>
    <camera><horizontal_fov>1.0471975512</horizontal_fov>
    <image><width>640</width><height>480</height><format>R8G8B8</format></image>
    <clip><near>0.05</near><far>100</far></clip></camera></sensor>""")
    )
    # Dynamic link poses supply simulation truth independently of estimator output.
    m.append(
        E.fromstring("""<plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
    <publish_link_pose>true</publish_link_pose><publish_sensor_pose>true</publish_sensor_pose>
    <publish_nested_model_pose>true</publish_nested_model_pose><use_pose_vector_msg>true</use_pose_vector_msg>
    <update_frequency>100</update_frequency></plugin>""")
    )
    t.write(p, encoding="unicode")
    t = E.parse(UPSTREAM / "worlds/iris_runway.sdf")
    w = t.getroot().find("world")
    w.set("name", "vio_lab")
    for node in list(w):
        if node.tag in ["include", "gui"]:
            w.remove(node)
    w.append(
        E.fromstring("""<model name="ground"><static>true</static><link name="ground">
    <collision name="ground"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
    <visual name="ground"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
    <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material></visual>
    </link></model>""")
    )
    w.append(
        E.fromstring(
            """<include><uri>model://iris_with_ardupilot</uri><pose>0 0 0.195 0 0 0</pose></include>"""
        )
    )
    # Several fixed landmarks give the camera a visible, nonuniform scene.
    for i, (x, y, z) in enumerate([(3, -1, 0.5), (4, 1, 1), (6, 0, 1.5)]):
        w.append(
            E.fromstring(f"""<model name="landmark{i}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose>
     <link name="link"><visual name="box"><geometry><box><size>0.6 0.6 {z * 2}</size></box></geometry>
     <material><ambient>{0.2 + i * 0.3} 0.2 {0.8 - i * 0.3} 1</ambient></material></visual></link></model>""")
        )
    # High-contrast wall patches provide repeatable visual features at varied depths.
    import random

    rng = random.Random(42)
    for i in range(800):
        y = rng.uniform(-7, 7)
        z = rng.uniform(0.15, 5)
        x = rng.choice([5.5, 7.5, 9.5])
        side = i % 4
        yaw = 0
        if side == 1:
            x = -x
        elif side == 2:
            x, y, yaw = y, x, 1.5707963267948966
        elif side == 3:
            x, y, yaw = y, -x, 1.5707963267948966
        size = rng.uniform(0.08, 0.35)
        color = rng.choice(["0.05 0.05 0.05 1", "0.95 0.95 0.95 1", "0.2 0.5 0.8 1"])
        w.append(
            E.fromstring(f"""<model name="patch{i}"><static>true</static><pose>{x} {y} {z} 0 0 {yaw}</pose>
     <link name="link"><visual name="mark"><geometry><box><size>0.03 {size} {size}</size></box></geometry>
     <material><ambient>{color}</ambient><diffuse>{color}</diffuse><emissive>{color}</emissive></material>
     </visual></link></model>""")
        )
    t.write(SCENE / "world.sdf", encoding="unicode")
    print(SCENE / "world.sdf")


if __name__ == "__main__":
    main()
