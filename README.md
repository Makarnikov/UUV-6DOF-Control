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
