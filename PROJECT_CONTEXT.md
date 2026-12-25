# UUV project context

Updated 25-12-26. Finish Exercise A, then implement Exercise D and integrate thermal derating into the thrust allocator. The working target is 7 January 2027 for completion. The submission deadline is 11 January 2027.

## Repository layout

| Path | Contents |
|---|---|
| `ros2_ws/src/uuv_control/` | C++17 allocation and stabilization libraries, ROS 2 node, Gazebo plant, YAML, launch file and tests |
| `exercise_a/python/` | Reference math, numerical experiments, plots and Python unit tests |
| `exercise_a/gazebo/` | Open-loop and hydrostatics demonstrations and a closed-loop launcher |
| `DESIGN.md`, `README.md`, `AI_LOG.md` | Design and provenance, reproduction steps and AI-use record |

## Verified state

- The model uses BODY-FRD and NED internally. The ROS node converts ENU/FLU odometry before computing commands. Rotation uses ZYX Euler angles with a numerical guard near the pitch singularity.
- The eight-column configuration matrix uses CLASS-Lab Heavy geometry shifted to the CG and has rank six. Eigen SVD gives the minimum-norm thrust. Uniform scaling respects the bounds. A bounded QP is formulated in DESIGN.md.
- The C++ controller combines depth PID with hydrostatic feedforward, attitude PD and surge/sway velocity control. A single allocator supplies all eight channels. Gazebo receives normalized motor commands and applies the associated force at each motor offset.
- The installed Gazebo launch reproduced depth and attitude stabilization and +0.08 m/s surge / −0.04 m/s sway under a sustained 2 N downward load. The moving T1 fault experiment reached approximately 2.00557 m and 45.15052 degrees over 24–25 s with a 2 N peak per thruster.
- The simulated fault status identifies T1. The controller excludes that motor and resumes tracking on the other seven. Isolated ROS 2 tests verified the stale-odometry watchdog and latched zero thrust after rank loss.
- The latest suite has 56 Python tests and seven C++ Google Tests. README.md documents the standalone and installed launch paths.

## Open work in Exercise A

- The Gazebo plant uses published Heavy inertia, drag and hydrostatics. The ±2 N motor bounds remain illustrative. The initial odometry velocity spike remains open.
- PX4 SITL → ROS 2 DDS telemetry and a separate ros2_control joint test previously passed. The closed-loop launch supports a verified ros2_control command path with one Gazebo actuator publisher. The final PX4 and Nav2 interfaces remain open.
- Automatic fault detection and safe recovery under insufficient thrust remain open. Zero-command shutdown after rank loss is not a depth-holding mode.
- Complete delivery telemetry and repeatable reference, disturbance, saturation and fault scenarios. The assignment's angular tolerance remains unspecified.

## Exercise D

The thermal plant, pump and bypass control, feedforward + PI, hysteresis and thermal derating remain pending. D will be implemented after the Exercise A baseline is completed.
