"""Generate a Gazebo Harmonic rigid-body allocation demonstration."""
import numpy as np
from control_allocation import allocate_thrust
from thruster_geometry import configuration_matrix, thruster_geometry

B = configuration_matrix()
positions, directions = thruster_geometry()
# Example peak wrenches: surge, sway, heave, yaw. Not actuator limits.
targets = np.diag([6, 6, 4, 0, 0, 0.16])[:, [0, 1, 2, 5]]
forces = np.column_stack([allocate_thrust(B, target) for target in targets.T])
np.testing.assert_allclose(B @ forces, targets, atol=1e-10)
flu = np.array([1, -1, -1])
table = np.column_stack((positions * flu, directions * flu, forces))


def numbers(values):
    return " ".join(f"{x:.14g}" for x in values)


def visual(name, pos, size, color, angles=(0, 0, 0)):
    if len(size) == 2:
        shape = f"<cylinder><radius>{size[0]}</radius><length>{size[1]}</length></cylinder>"
    else:
        shape = f"<box><size>{numbers(size)}</size></box>"
    print(f"""<visual name="{name}"><pose>{numbers(pos)} {numbers(angles)}</pose>
    <geometry>{shape}</geometry><material><ambient>{color} 1</ambient>
    <diffuse>{color} 1</diffuse></material></visual>""")


print("""<sdf version="1.9"><world name="allocation">
<gravity>0 0 0</gravity><physics name="demo" type="ignored">
<max_step_size>0.002</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<gui><plugin filename="MinimalScene" name="3D View">
<gz-gui><property type="string" key="state">docked</property></gz-gui>
<engine>ogre2</engine><scene>scene</scene>
<camera_pose>1.16 -1.32 0.76 0 0.48 2.28</camera_pose></plugin>
<plugin filename="GzSceneManager" name="GzSceneManager">
<gz-gui>
<property key="state" type="string">floating</property>
<property key="showTitleBar" type="bool">false</property>
<property key="width" type="double">5</property>
<property key="height" type="double">5</property>
</gz-gui></plugin>
<plugin filename="InteractiveViewControl" name="InteractiveViewControl">
<gz-gui>
<property key="state" type="string">floating</property>
<property key="showTitleBar" type="bool">false</property>
<property key="width" type="double">5</property>
<property key="height" type="double">5</property>
</gz-gui></plugin>

</gui>
<scene><ambient>0.67 0.77 0.88 1</ambient><background>0.02 0.12 0.19 1</background></scene>
<light name="sun" type="directional"><diffuse>0.8 0.85 0.9 1</diffuse>
<direction>-0.5 0.3 -1</direction><cast_shadows>true</cast_shadows></light>
<model name="grid"><static>true</static><link name="floor">""")
visual("floor", (0,0,-.52), (6,6,.02), ".025 .15 .20")
for i in range(-10,11):
    for j in (0,1):
        visual(f"grid_{i}_{j}", (i*.25*j,i*.25*(1-j),-.509),
               (.004,5,.001) if j else (5,.004,.001), ".10 .34 .39")
print("""</link></model><model name="uuv"><link name="base_link">
<inertial><mass>11</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz>
<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
<collision name="hull_collision"><geometry><box><size>.46 .42 .26</size></box></geometry></collision>""")
navy, gold = ".035 .065 .105", "1 .57 .025"
axial = (0, np.pi/2, 0)
visual("hull", (0,0,0), (.073,.42), ".32 .46 .54", axial)
visual("camera", (.222,0,0), (.054,.035), navy, axial)
visual("lens", (.241,0,0), (.039,.006), ".03 .68 .94", axial)
for s in (-1,1):
    visual(f"float{s}", (0,s*.081,.115), (.425,.118,.074), gold)
    visual(f"skid{s}", (0,s*.12,-.137), (.49,.022,.021), navy)
    visual(f"brace{s}", (s*.12,0,.056), (.022,.44,.026), navy)
    for k in (-1,1):
        visual(f"post{s}_{k}", (k*.192,s*.12,0), (.017,.017,.26), navy)
for i,(x,y,z,dx,dy,dz) in enumerate(table[:,:6]):
    angle = (0,np.arccos(dz),np.arctan2(dy,dx))
    visual(f"T{i+1}", (x,y,z), (.055,.085), navy, angle)
    for sign in (-1,1):
        end = np.array([x,y,z]) + sign*.043*np.array([dx,dy,dz])
        visual(f"hub{i}_{sign}", end, (.021,.007), ".24 .4 .48", angle)
print('</link><plugin filename="libThrustDemo.so" name="ThrustDemo"><allocation>')
for row in table:
    print(numbers(row))
print("</allocation></plugin></model></world></sdf>")
