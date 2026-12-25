# Exercise A — Static thruster geometry

The installed controller and Gazebo plant use the Heavy adaptation described at the end of this document. The earlier PX4 geometry is retained for the original Python exercises.

## Original prototype reference and scope

The eight-thruster prototype follows the [BlueROV2 Heavy SDF](https://github.com/PX4/PX4-SITL_gazebo-classic/blob/70683dc759cbd3ebccfa78429b564f8b1fb5d149/models/uuv_bluerov2_heavy/uuv_bluerov2_heavy.sdf.jinja) pinned by PX4 v1.16.2. These are simulation coordinates. Revalidate them against the final Harmonic model before integration. The illustrative Python mesh has independent dimensions.

Use base_link as the moment origin. Transform FLU to FRD with diag(1,-1,-1). For each channel in motorNumber order, rotate the local +Z axis by the SDF link pose, multiply by the motorConstant sign and transform to FRD. The [motor plugin](https://github.com/PX4/PX4-SITL_gazebo-classic/blob/70683dc759cbd3ebccfa78429b564f8b1fb5d149/src/gazebo_motor_model.cpp) applies local Z force. All channels are reversible and CCW. Round the horizontal angles to exact 45° diagonals. The [PX4 airframe](https://github.com/PX4/PX4-Autopilot/blob/v1.16.2/ROMFS/px4fmu_common/init.d-posix/airframes/1022_gazebo-classic_uuv_bluerov2_heavy) specifies different lever arms. For example channel 0 uses (0.5, 0.3, 0.2) versus the SDF-derived (0.14, 0.10, 0) m. Keep these conventions separate.

## Allocation input

For signed forces f in N, each column of B stacks the unit direction d and r × d. Then Bf gives FRD forces in N followed by moments in N m. This ideal point-force approximation omits rotor reaction torque, speed effects and actuator dynamics. Rank six establishes unconstrained instantaneous authority only. Thrust limits and the command-to-force map remain open.

## Dynamics data review

The SDF base link specifies 11 kg and diagonal inertia (0.1, 0.1, 0.1) kg m². These exclude separate links. The buoyancy origin is zero with compensation 1. Its added mass and damping vectors exactly match the [Hippocampus model](https://github.com/PX4/PX4-SITL_gazebo-classic/blob/70683dc759cbd3ebccfa78429b564f8b1fb5d149/models/uuv_hippocampus/uuv_hippocampus.sdf). Heavy-specific validation remains open. Do not treat these values as measured vehicle data.

## Unconstrained control allocation

For full row rank, minimize fᵀf/2 subject to Bf = τ_d. Stationarity gives f = Bᵀλ, so BBᵀλ = τ_d and f = B†τ_d. The Python prototype uses NumPy's SVD-based pinv. A 20 N surge requires 20/(4 cos 45°) N per horizontal thruster. This minimizes squared thrust, with no electrical power model or actuator bounds. The nominal allocator rejects lost rank. Fault handling remains separate.

For bounded allocation, minimize ||W(Bf − τ_d)||² + λ||f||² subject to f_min ≤ f ≤ f_max. W scales force and torque errors by axis and λ > 0 penalizes effort. Report the achieved wrench and residual even for feasible requests since regularization trades tracking against effort. Thermal derating can tighten the bounds. Weights, limits and solver remain open.

## Python vehicle dynamics

The prototype uses still water and a BODY origin at the center of gravity. Mass and principal inertia form the rigid diagonal. Optional diagonal added inertia is supplied independently. If the allocation reference is offset from the center of gravity, shift its moments before sending the wrench to the model.

Let V and omega be BODY linear and angular velocity. Let P and H be the corresponding momenta computed using the total diagonal inertia. The Coriolis term is [omega × P, V × P + omega × H]. This term has zero instantaneous power. The state derivative combines ZYX pose kinematics with the acceleration obtained after subtracting Coriolis, damping and hydrostatic restoring terms from the applied wrench. Test parameters are illustrative. Time integration and feedback are separate.

## Depth tracking prototype

For a level vehicle, positive heave is down and equals the depth rate. The controller applies Z = Kp(z_ref − z) − Kd z_dot + g_z. Exact hydrostatic feedforward cancels the modeled static imbalance. This experiment assumes a shared allocation and CG origin, still water and unconstrained thrust. With effective heave mass 13 kg and linear drag 8 N s/m, choosing Kp = 13 N/m and Kd = 18 N s/m gives the continuous nominal error equation e_ddot + 2e_dot + e = 0. The Python simulation holds the recomputed wrench every 20 ms. The illustrative 5 N downward pulse is applied at the CG from 5 to 6 s.

## Thrust saturation in the depth prototype

Compute nominal f = B†τ_d, then multiply all forces by the largest common factor in [0, 1] that meets the individual bounds. This preserves wrench direction and can reduce tracking authority even when redistribution would meet the request. The bounded QP remains documented separately. The level depth example applies illustrative symmetric ±2 N limits. Four vertical thrusters provide ±8 N total heave and can support the 4.905 N static imbalance. The PD prototype has no integral state.

## Depth integral action and anti-windup

Add an integral force with increment Ki (z_ref − z) dt, using Ki = 4 N/(m s) in the example. Compare requested heave with the allocation result before adding external disturbances. Skip the increment when it would increase the force mismatch caused by saturation. An increment that reduces the mismatch remains enabled. With a sustained 2 N downward step at 5 s, the PD equilibrium depth error is 2/13 m. In the PID case, the integral builds the additional upward force and the final total heave is approximately −6.905 N, within the illustrative ±8 N heave capability.

## Roll stabilization prototype

From an initial roll of +30°, compare passive hydrostatic recovery with feedback K_demand = −4φ − 1.2p in N m. This pure-roll case has zero pitch and yaw, so p equals the roll rate. Hydrostatic restoring torque remains part of the plant. Both runs use the same illustrative roll damping of 0.12 N m s/rad. The allocator applies ±2 N per-thruster bounds to the active command.

## Three-axis attitude prototype

Feedback computes Euler effort from angle error and Euler rates. Yaw error wraps to [−π, π). The BODY moment is Tᵀ times the Euler effort, which preserves instantaneous power under eta_dot_angles = T omega. The neutral vehicle starts at roll +25°, pitch −20° and yaw −30° and targets (0°, 0°, +45°). The prototype uses illustrative parameters, a static ±2 N bound and the ZYX chart guard. Hydrostatics act in the plant.

## Combined depth and attitude prototype

The third row of the BODY-to-NED matrix gives the NED down axis expressed in BODY coordinates. Project BODY linear velocity along this axis to obtain depth rate and map the requested down force back along the same axis. Combine this BODY force with the attitude moment before the bounded allocator. Project the allocated force back onto NED down for the depth anti-windup update. The 25 s demonstration tracks 2 m and (0°, 0°, 45°) from 1 m and (25°, −20°, −30°), with a 2 N downward load starting at 5 s. Surge and sway feedback are outside this experiment.

## Surge and sway velocity tracking

Add proportional feedback on BODY surge and sway with linear drag feedforward evaluated at their references. Project the added force onto the NED horizontal plane in BODY coordinates to keep its direct vertical component zero. Feed the sum of the horizontal force, down-axis force and attitude moment into the shared bounded allocator. The combined demonstration tracks BODY (0.4, −0.2) m/s with the existing depth and attitude references, sustained vertical disturbance and illustrative ±2 N motor bounds.

## Single-thruster fault demonstration

A known disabled channel is removed from the configuration matrix before computing the pseudoinverse. Reinsert zero thrust for the disabled channel and enforce limits on the available channels. Each single-channel removal retains rank six in the ideal static model. Capacity under bounds still depends on which channel fails. The simulated T1 fault occurs at 10 s and the controller keeps tracking with a sustained 2 N downward load. Fault detection and behavior after a loss of wrench authority remain separate design work.

## C++17 allocation core

The uuv_control package exports uuv_allocation, a ROS-independent Eigen library. The allocator computes an SVD pseudoinverse when constructed for a given configuration and active-channel mask. Subsequent requests reuse that matrix and return signed forces, the achieved wrench and the common saturation scale. Rebuild the allocator when the availability mask changes. Rank loss is reported to the caller for supervisory handling.

## C++17 stabilization core

The ROS-independent stabilization library consumes NED depth, ZYX orientation and FRD velocities. Depth PID produces a NED-down force with hydrostatic feedforward. Attitude PD produces BODY moments via the ZYX rate matrix transpose. Surge and sway feedback and linear plus quadratic drag feedforward produce a force projected onto the NED horizontal plane. The combined wrench goes to the existing C++ allocator. Achieved downward force feeds conditional integration. The controller rejects inputs at the numerical Euler singularity guard and exposes a reset for the depth integral.

## ROS 2 stabilization interface

The stabilization node subscribes to odometry with sensor-data QoS and a one-message queue. Pose is ENU and the child twist is FLU. The node converts to NED/FRD before calling the controller. It publishes eight signed forces in N on thruster_forces and the achieved FRD wrench on achieved_wrench. Both outputs use reliable QoS and a one-message queue. The controller advances using odometry timestamps. A 250 ms wall-time odometry timeout resets the integral and publishes zero forces. The node is the command source in the standalone ROS test. PX4 command ownership remains open.

## Gazebo closed-loop command ownership

The standalone demo uses the C++ ROS 2 stabilization node as its single command source. Gazebo publishes 50 Hz ENU/FLU odometry and the clock through ros_gz_bridge. The node's actuator message contains eight dimensionless signed commands. The Gazebo plant maps these to N using the matching 2 N limit, rotates the forces to the world frame and applies each at its SDF-derived body offset. Missing commands time out after 250 ms on the plant side.

The Heavy plant uses 13.5 kg, diagonal rigid inertia and all six added inertia terms in SDFormat 1.10. Gazebo handles body and fluid inertia. The plugin applies linear and quadratic drag in FLU, buoyancy (131.588 N) 1 cm above the CG, the downward disturbance and eight signed thrust forces. The collision box uses the URDF bounding dimensions. The visual hull is schematic. Pure heave was checked independently. The simulation tests do not independently identify every coupled hydrodynamic term.

## Fault status in the Gazebo closed loop

The plant can independently suppress one thruster at 10 s and report its 1-based channel number at 10 Hz. The controller latches reported channels out of allocation. The ROS fault subscription uses a reliable queue of eight entries to retain separate fault events while the executor is busy. Loss of rank latches zero thrust for the lifetime of the node. Zero thrust is command shutdown. For the slightly negatively buoyant model it does not hold depth or establish safe recovery. The fault status in this experiment is simulated ground truth. Detection and a recovery policy remain separate work.

The ament package installs the Gazebo world, plant plugin, ROS launch file and stabilization YAML together. The YAML separates the motor command limit from the normalization full scale. The full scale matches the Gazebo plant's SDF value. A lower command limit scales down the actual permitted force without recalibrating the actuator.

## ros2_control motor path

The installed launch exposes two mutually exclusive actuator paths. Setting
`use_ros2_control:=true` disables the stabilization node's direct actuator
publisher. The stabilization node continues to publish signed thrust commands in
N on `/uuv/thruster_forces`. The forward command controller claims eight
prismatic effort interfaces in T1–T8 order. The simulated hardware adapter is
the sole publisher of `/uuv/actuator_commands`. The existing bridge and Gazebo
plant consume the normalized messages. The URDF defines command channels only.
Vehicle feedback still comes from Gazebo odometry.

The hardware adapter clamps commands to its 2 N full scale and publishes zero
for unclaimed channels or after 250 ms without a valid thrust request. Gazebo
retains its own command timeout. The active Gazebo demo has no PX4 command
publisher. The common ROS/Gazebo command path and the PX4 telemetry experiment
remain separate.

### PX4 SITL odometry transport probe

The optional Python test check_px4_input.py mirrors /uuv/odometry into
/uuv_sih/fmu/in/vehicle_visual_odometry while a fresh disarmed VehicleStatus
is present and one subscriber is discovered. The isolated PX4 v1.16.2 SIH
quadrotor (autostart 10040) serves only as a DDS receiver. Gazebo remains
the UUV plant and ros2_control owns its actuator output. No EKF fusion or
PX4 control of this vehicle is demonstrated.

The probe sends NED pose and BODY-FRD twist with unknown variances.
Both time fields are zero on the wire so the v1.16.2 generated uCDR
deserializer stamps them at reception. This loses capture timing.
The DDS clock synchronizer reset once and reconverged during the run.
Verify measurement timing before using these observations for estimation.

### Comparing SITL odometry logs

In the v1.16.2 source, src/modules/logger/logged_topics.cpp applies the
vision profile after estimator replay. Profile 131 therefore records
vehicle_visual_odometry at a requested 30 ms interval. The first ULog
contained 606 rows spanning 18.124 s (33.38 Hz). The log count by itself
cannot measure DDS loss.

For the diagnostic only, start a fresh SIH instance with
PX4_PARAM_SDLOG_PROFILE=3 to retain estimator replay without the vision
rate override. Run check_px4_input.py with --trace sent.csv in the ROS
environment with px4_msgs. Optionally add --warmup 100 and allow 13000
Gazebo iterations. Preliminary publications are outside the 950-sample
measurement window. Compare using a Python environment with pyulog and NumPy:

```bash
python ros2_ws/src/uuv_control/test/check_px4_trace.py sent.csv flight.ulg
```

The check requires unique float32 NED positions in this moving scenario.
It compares positions in order and reports elapsed time between corresponding
endpoints on each clock. The elapsed-time difference includes simulator
pacing and delivery jitter and cannot determine one-way latency.

### Heavy benchmark feasibility

The Python HEAVY_BENCHMARK parameter set follows [the BlueROV2 benchmark,
Appendix A, Table A1](https://www.mdpi.com/2077-1312/10/12/1898#app1-jmse-10-01898).
It represents one published Heavy configuration. The paper discusses
uncertainty in the estimated added mass. Body axes are FRD at the CG.
The six diagonal entries follow u, v, w, p, q, r. Inertias use kg and kg m².
Drag coefficients multiply velocity and absolute velocity times velocity
to give N or N m. Using the table's gravity of 9.82 m/s², 13.5 kg mass
and 0.0134 m³ displacement in fresh water gives 0.982 N downward.
Effective heave inertia is 32.18 kg. The CB lies 0.01 m above the CG.

The initial feasibility calculation used the earlier PX4 geometry.
With benchmark drag, 0.4 m/s surge requires 28.04 N against a maximum
5.657 N from the original PX4 geometry and ±2 N test bounds. At level
steady motion with u = 0.08 and v = −0.04 m/s, a 2 N downward load and T1
disabled, the seven-column allocation needs at most 1.659 N per motor.
This assumes a common CG and allocation origin and retains the project's
motor layout. It establishes static feasibility only. The published layout
and real motor limits are separate from this test.

### Selected Heavy adaptation for Exercise A

Use the [CLASS-Lab eight-thruster URDF](https://github.com/CLASS-Lab/BlueROV2Heavy-Gazebo-with-IDMB-CBF-DOB/tree/a64b4cd67b409f837bdeca7dff642d385905f933/src/bluerov2_description/urdf)
as the geometry reference for the Harmonic port. Its base inertia and
added mass agree with the benchmark above. Retain the paper's CG-relative
buoyancy offset and constant linear damping. The Xacro uses a different
buoyancy origin convention and puts linear terms in forward-speed damping.
This is a documented adaptation. Upstream plugins are not installed.

Interpret joint origins in actuators.xacro as FLU link coordinates,
subtract the base.xacro inertial origin (0, 0, −0.067) m and transform both
lever arms and positive axes to FRD. Use the force directions in
[TAM.yaml](https://github.com/CLASS-Lab/BlueROV2Heavy-Gazebo-with-IDMB-CBF-DOB/blob/a64b4cd67b409f837bdeca7dff642d385905f933/src/bluerov2_control/config/TAM.yaml).
Recompute moments because the first yaw lever from the geometry is
0.2355/√2 m in FLU while the file reports 0.1888 m. The resulting FRD
matrix has rank six with and without T1. Motor signs differ from the
legacy PX4 layout. Both allocation and plant now use the same adapted layout.

The Python and C++ Heavy runs use quadratic and linear drag feedforward, the same
illustrative ±2 N limit, and 0.08 and −0.04 m/s targets. Depth gains
(Kp, Kd, Ki) = (45, 45, 7) gave the lowest peak depth error over 20–25 s
among four trial settings. This is a scenario-specific tuning result.

The tilted test exceeded the local 1° check during 4–5 s with the original roll and pitch PD gains. Increasing Kp from 4 to 10 N m/rad and Kd from 1.2 to 3 N m s/rad reduced the measured peak absolute angle to 0.60814° in the tuned run. The same gains are used in Python, YAML and the C++ defaults.
