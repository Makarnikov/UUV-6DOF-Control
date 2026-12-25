# UUV 6-DOF Control

This project explores six-degree-of-freedom stabilization and thruster allocation for a hovering underwater vehicle. The first Python prototype converts body-frame velocity into world-frame velocity.

The selected exercises are A (6-DOF stabilization and thruster allocation) and D (active thermal control and derating). The planned integration will use thermal limits from D to constrain the thrust available to A.

## Run the rotation checks

From the repository root, use Python 3 with NumPy. Skip environment creation if you already have a virtual environment.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install numpy
.venv/bin/python -m unittest discover -s exercise_a/python -v
```

Six checks cover roll, pitch, yaw, identity, a known heading and a combined rotation. Four additional checks cover orthogonality, determinant, inverse transformation and speed preservation.

## Explore BODY orientation

The open frame, camera, floats and eight thrusters use illustrative, dimensionless coordinates. Do not use them for control allocation or vehicle dynamics. Two geometry tests check yaw direction and rigid rotation.

Install Matplotlib with `.venv/bin/python -m pip install matplotlib` and run `.venv/bin/python exercise_a/python/rotation_visualization.py`. Move the roll, pitch and yaw sliders in degrees. Short arrows represent BODY axes. For an interactive desktop run with Tk, prefix the command with `MPLBACKEND=TkAgg`. The Agg backend saves `ned_frame.png` in the working directory.

## Coordinate conventions

[rotation_body_to_ned](exercise_a/python/rotation_matrix.py) takes roll, pitch and yaw in radians and returns a 3 × 3 matrix. Apply it to a column vector with `velocity_ned = R_b_n @ velocity_body`. Both velocities use m/s.

- BODY axes point forward, right and down (FRD).
- World axes point north, east and down (NED).
- The rotation order is `Rz(psi) @ Ry(theta) @ Rx(phi)`.

At zero roll and pitch, a yaw of 90° maps forward motion to east. The combined test uses 90° roll and 90° yaw to detect reversed multiplication order.

Next steps include Euler-rate mapping and the full kinematic model. See [AI usage notes](AI_LOG.md) for the development history.

## Gazebo Harmonic allocation demo

From the repository root run `bash exercise_a/gazebo/run.sh` with Gazebo Sim 8 development headers, gz-plugin2, pkg-config, g++ and the project NumPy environment. Close Gazebo to stop. For a finite headless run append `-s --iterations 8002`.

Every four seconds a different BODY channel receives a cosine command (6 N surge, 6 N sway, 4 N heave, 0.16 N m yaw). The 16 s cycle repeats. The C++ plugin applies eight forces from the Python allocation at their FLU offsets. Console samples show Gazebo world position (m) and roll, pitch, yaw (rad). This open-loop test isolates an 11 kg rigid body with diagonal inertia 0.1 kg m², zero gravity and no fluid forces. No PX4, ROS controller or vehicle hardware is connected.

## Gazebo hydrostatics comparison

Run `bash exercise_a/gazebo/run_hydrostatics.sh` to view four fully submerged bodies with thrusters off. The cases are level neutral buoyancy, sinking, undamped roll from +30°, and damped roll from +30°. The last case applies a body-axis torque of −0.45p N m, with p in rad/s. The coefficient is illustrative. The model uses constant displaced volume and excludes a free surface and translational drag. A finite headless run uses `-s --iterations 2003` and prints poses near 0.02 and 4 s.

## Python surge simulation

Run `.venv/bin/python exercise_a/python/surge_simulation.py --output /tmp/surge-response.png` to plot north position and surge speed for a 20 N open-loop step. The example uses an assumed 11 kg rigid mass, 2 kg surge added mass and 8 N s/m linear drag. The allocation origin coincides with the center of gravity. Fixed-step RK4 is compared against the closed-form response with time constant 13/8 s and terminal speed 20/8 m/s.

## Build the C++17 allocation core

From the repository root with ROS 2 Jazzy, Eigen and ament_cmake_gtest installed:

```bash
source /opt/ros/jazzy/setup.bash
cmake -S ros2_ws/src/uuv_control -B /tmp/uuv-control-build -DBUILD_TESTING=ON
cmake --build /tmp/uuv-control-build
ctest --test-dir /tmp/uuv-control-build --output-on-failure
```

## C++ ROS 2 closed-loop Gazebo demo

From the repository root, run `bash exercise_a/gazebo/run_closed_loop.sh`. The script builds the controller node and Gazebo plant plugin, starts the odometry, actuator and clock bridges, and opens the world. The depth target is 2 m and the heading target is 45 degrees. The demonstration uses zero surge and sway setpoints. A 2 N downward load starts at 5 s.

For a headless run, append `-s --iterations 11000`. To check the closed loop, start the demo and use a second terminal with the Jazzy setup sourced, `ROS_DOMAIN_ID=86` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Run `/usr/bin/python3 ros2_ws/src/uuv_control/test/check_gazebo_loop.py` from the repository root. Start the check before tuning or changing the demo setpoints. The verifier expects 2 m and 45 degrees at 19 s and verifies the 2 N individual thrust bounds.

To track +0.4 m/s surge and −0.2 m/s sway in the same scene, start it with:

```bash
UUV_TARGET_SURGE=0.4 UUV_TARGET_SWAY=-0.2 bash exercise_a/gazebo/run_closed_loop.sh
```

For numerical verification of this moving case, pass `--velocity 0.4 -0.2` to `check_gazebo_loop.py` in the second terminal. The test checks measured BODY-FRD speeds, depth and all three attitude angles over 18–19 s, plus motor bounds throughout the captured run.

To reproduce the horizontal thruster fault during the moving run:

```bash
UUV_FAIL_THRUSTER=1 UUV_TARGET_SURGE=0.4 UUV_TARGET_SWAY=-0.2 \
  bash exercise_a/gazebo/run_closed_loop.sh
```

With the same ROS domain in the second terminal, run the Gazebo verifier with
`--velocity 0.4 -0.2 --failed-thruster 1`. The plant cuts T1 thrust at 10 s
and the verifier checks that the controller commands zero on T1 afterward.

## Launch the installed ROS 2 package

With ROS 2 Jazzy and Gazebo Sim 8 development headers installed:

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select uuv_control --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  ros2 launch uuv_control closed_loop.launch.py
```

The launch file starts Gazebo, the bridge and the C++ controller. The installed
`config/stabilization.yaml` contains gains, setpoints and thrust parameters.
Pass `config:=/absolute/path/to/custom.yaml` to override it. The controller's
`actuator_full_scale` must match the installed world's 2 N `force_limit`.
`thruster_limit` may be reduced independently up to that full scale.

For the bounded fault run, append `headless:=true iterations:=11000 failed_thruster:=1`.
Run `colcon test --packages-select uuv_control` and `colcon test-result --verbose`
from the workspace to inspect the unit tests.
