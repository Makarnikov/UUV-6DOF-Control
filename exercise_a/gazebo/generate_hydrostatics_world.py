"""Generate four fully submerged, thrusters-off comparison cases."""
import math
from copy import deepcopy
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

base = Path(__file__).resolve().parent
root = ET.fromstring(subprocess.check_output([sys.executable, base / "generate_world.py"]))
world = root.find("world")
world.find("gravity").text = "0 0 -9.81"
vehicle = world.find("model[@name='uuv']")
world.remove(vehicle)
world.find(".//camera_pose").text = "0.8 -2.95 1.65 0 0.49 1.84"
for name, x, roll, volume, damping in [
    ("neutral_level", -0.975, 0, 0.011, 0),
    ("negative_buoyancy", -0.325, 0, 0.010, 0),
    ("neutral_rolled", 0.325, math.pi / 6, 0.011, 0),
    ("damped_roll", 0.975, math.pi / 6, 0.011, 0.45),
]:
    model = deepcopy(vehicle)
    model.set("name", name)
    ET.SubElement(model, "pose").text = f"{x} 0 0 {roll} 0 0"
    model.remove(model.find("plugin"))
    plugin = ET.SubElement(model, "plugin", filename="libHydrostaticsDemo.so",
                           name="HydrostaticsDemo")
    ET.SubElement(plugin, "buoyancy").text = str(1000 * 9.81 * volume)
    ET.SubElement(plugin, "roll_damping").text = str(damping)
    world.append(model)
print(ET.tostring(root, encoding="unicode"))
