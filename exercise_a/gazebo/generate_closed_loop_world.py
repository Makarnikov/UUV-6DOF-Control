"""Generate the ROS-connected Gazebo plant from the existing geometry."""
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
from thruster_geometry import thruster_geometry

base = Path(__file__).resolve().parent
root = ET.fromstring(subprocess.check_output([sys.executable, base / "generate_world.py"]))
world = root.find("world")
world.set("name", "uuv_closed_loop")
world.find("gravity").text = "0 0 -9.81"
world.find(".//camera_pose").text = "3 -4 0.3 0 0.34 2.22"
ET.SubElement(world.find("model[@name='grid']"), "pose").text = "0 0 -3 0 0 0"
vehicle = world.find("model[@name='uuv']")
vehicle.remove(vehicle.find("plugin"))
# Gazebo world is ENU. Level with body forward north corresponds to ENU yaw +pi/2.
ET.SubElement(vehicle, "pose").text = "0 0 -1 0 0 1.5707963267949"
plant = ET.SubElement(vehicle, "plugin", filename="libClosedLoopPlant.so",
                      name="ClosedLoopPlant")
ET.SubElement(plant, "force_limit").text = "2"
failed_thruster = int(os.environ.get("UUV_FAIL_THRUSTER", "0"))
if failed_thruster not in range(9):
    raise ValueError("UUV_FAIL_THRUSTER must be between 0 and 8")
ET.SubElement(plant, "failed_thruster").text = str(failed_thruster)
positions, directions = thruster_geometry()
flu = np.array([1, -1, -1])
rows = np.column_stack((positions * flu, directions * flu))
ET.SubElement(plant, "geometry").text = "\n".join(
    " ".join(f"{value:.14g}" for value in row) for row in rows
)
odom = ET.SubElement(vehicle, "plugin", filename="gz-sim-odometry-publisher-system",
                     name="gz::sim::systems::OdometryPublisher")
for name, value in {
    "dimensions": "3", "odom_frame": "world", "robot_base_frame": "base_link",
    "odom_topic": "/uuv/odometry", "odom_publish_frequency": "50",
}.items():
    ET.SubElement(odom, name).text = value
print(ET.tostring(root, encoding="unicode"))
