# AI usage log

## 2026-12-22 – Rotation checks and repository setup

This entry summarizes the initial learning sessions retrospectively.

- The developer requested a step-by-step derivation of the BODY-to-NED transformation and a review of the Python implementation.
- The developer implemented the rotation functions and corrected the multiplication order and degree-to-radian conversion after reviewing examples with the assistant.
- The assistant added the combined rotation assertion using the basis-vector mapping derived during the discussion. Forward maps to east, right to down and down to north.
- The assistant ran all six checks. Reversing the multiplication order in a temporary copy caused only the combined check to fail.
- The assistant drafted the README and this log. The developer can reproduce the checks using the README commands.

## 2026-12-22 – Rotation properties

The developer asked how validation relates to vehicle control. The assistant added four checks for a mixed orientation and verified that all ten assertions passed. The example uses an assumed BODY velocity of [2, 1, -0.5] m/s.

## 2026-12-23 – Test separation

The assistant moved the ten checks into unittest, updated the run command and verified all ten by direct execution and discovery. The rotation formulas stayed unchanged.

The assistant added a fixed NED frame plot and checked the projected directions using Matplotlib Agg.

The developer implemented BODY arrows. The assistant added Matplotlib sliders and verified five orientations with Agg and TkAgg.

The assistant added illustrative UUV geometry and verified yaw direction and rigid rotation. All twelve tests passed. Five slider settings were checked with Agg.

## 2026-12-25 — Thruster geometry

The assistant derived a simulation-only point-force matrix and compared all eight positions and thrust directions with the PX4 Classic SDF. All 15 tests passed. Heavy-specific hydrodynamics remain unverified.

The assistant implemented nominal pseudoinverse allocation and documented the bounded QP. Analytical surge, mixed wrench, null-space and rejection checks passed.

The assistant created a Gazebo allocation demo, corrected force sample timing and restored GUI rendering by adding GzSceneManager. Verified the GUI and the 16 s pose trace.

The developer supplied the hydrostatics derivation. The assistant implemented the restoring vector and verified it against three analytical tests.

The assistant verified three Gazebo hydrostatics cases against short-time analytical predictions with thrusters off.

The assistant added linear roll damping and verified the four-second Gazebo comparison.

The assistant implemented diagonal linear and quadratic damping in Python and checked sign, units by axis and dissipative power with analytical examples.

The assistant implemented ZYX pose rates and verified pure surge, tilted angular rates and singularity rejection.

The assistant combined validated Python kinematics, hydrostatics and damping into a diagonal-inertia state derivative. Verified equilibrium, force and moment response, and zero Coriolis power.

The assistant verified the open-loop surge trajectory against a closed-form linear-drag solution. All 35 tests passed.

The assistant simulated level-vehicle depth PD control with feedforward and verified the analytical nominal response and recovery after a 5 N pulse. All 38 tests passed.

The assistant added uniform scaling for thrust limits and verified depth recovery with illustrative ±2 N motor bounds. All 40 tests passed.

The assistant added conditional integration and demonstrated depth recovery with a constant disturbance and bounded thrust. All 42 tests passed.

The assistant compared passive and active roll recovery under illustrative thrust limits. All 43 tests passed.

The assistant verified bounded three-axis attitude tracking and shortest yaw error across ±180 degrees. All 45 tests passed.

The assistant verified simultaneous depth and attitude tracking with shared motor bounds and a sustained disturbance. All 46 tests passed.

The assistant verified simultaneous BODY surge and sway tracking with depth, attitude and motor bounds. All 47 tests passed.

The assistant verified reduced allocation for all single-channel removals and injected a T1 failure in the Python tracking simulation. All 50 tests passed.

The assistant ported the allocator to C++17 with Eigen and verified four Google Tests against the analytical and Python results.

The assistant ported the combined stabilization controller to C++17 and verified first-step motor parity, depth anti-windup, and yaw wrapping and singularity handling with Google Test.

The assistant built the C++ ROS 2 stabilization node and verified ENU/FLU odometry conversion, bounded force and zero thrust on odometry timeout with an isolated ROS test.

The assistant connected C++ ROS 2 stabilization to Gazebo through odometry and normalized actuator bridges, then verified tracking from measured simulator odometry. Seven C++ and 50 Python tests passed.

The assistant enabled nonzero surge and sway setpoints in the ROS 2/Gazebo demo and verified all six regulated variables and thrust bounds from simulator telemetry.

The assistant verified known T1 fault reallocation in Gazebo. A separate ROS test caught sequential fault events being overwritten by a one-message queue. Enlarging the reliable queue to eight entries restored the rank-loss shutdown behavior.

The assistant packaged the Gazebo world, plugin, controller YAML and ROS 2 launch file. The installed launch passed the moving T1 fault experiment and all seven Google Tests passed.

The assistant added a selectable ros2_control motor path and verified exclusive actuator ownership, moving T1 fault tracking, and zero commands after stopping the controller. All seven Google Tests passed.

The assistant added three offline PX4 odometry checks using analytical poses and ROS serialization. All passed. Simulation timestamps still require clock alignment before SITL publication.

The assistant added a disarmed SIH transport probe and checked PX4 ULog frames, increasing reception times and final pose and speed after a Gazebo T1 run. The listener timed out. ULog contained 606 observations for 950 ROS sends. Delivery rate and acquisition time alignment remain unverified.

The assistant compared ULog profiles 131 and 3. Profile 3 captured 943/950 positions, then 93 preliminary records and 950/950 measured positions with warmup. A 280 ms span difference persisted and DDS time sync reconverged after a reset.

The assistant added host clock diagnostics. Both SITL runs matched 950 measured positions. Temporary speed compensation was a diagnostic only. The assignment specifies no clock error threshold.

The user requested strict alignment with the assignment. The assistant captured the installed ros2_control T1 run and plotted measured tracking and actuator commands. The verifier checked the bounds and failed channel. Level initial conditions limit the attitude evidence.

The assistant added an optional tilted launch and verified recovery with the Gazebo controller and passive buoyancy together. The first velocity sample was anomalous and is disclosed in the figure and README.

The assistant aligned Gazebo heave added mass with the illustrative Python model. Verified ten unpowered depths and reran both T1 scenarios. Other added inertia coefficients remain unvalidated.

The assistant checked the published Heavy benchmark Table A1 against the demo and added a separate Python parameter set. Free heave, surge infeasibility and steady T1 allocation tests passed. Gazebo remains unchanged.

The assistant compared the CLASS-Lab URDF and published benchmark, recomputed moments, and tested Heavy tracking after T1 loss. The stock TAM moments were rejected due to geometry mismatch. All 55 Python tests passed.

The assistant ported the Heavy geometry, six-axis added inertia, drag and control gains to C++ and Harmonic. The tilted case initially exceeded 1 degree before the load. Retuned roll and pitch PD and repeated both fault runs. A 500 Hz startup trace motivated a sampled drag approximation in the free-heave test. The first velocity spike remains unresolved.
