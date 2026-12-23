# UUV 6-DOF Control

This project explores six-degree-of-freedom stabilization and thruster allocation for a hovering underwater vehicle. The first Python prototype converts body-frame velocity into world-frame velocity.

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
