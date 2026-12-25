# Exercise A — Static thruster geometry

## Reference and scope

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

The ROS-independent stabilization library consumes NED depth, ZYX orientation and FRD velocities. Depth PID produces a NED-down force with hydrostatic feedforward. Attitude PD produces BODY moments via the ZYX rate matrix transpose. Surge and sway feedback and linear drag feedforward produce a force projected onto the NED horizontal plane. The combined wrench goes to the existing C++ allocator. Achieved downward force feeds conditional integration. The controller rejects inputs at the numerical Euler singularity guard and exposes a reset for the depth integral.

## ROS 2 stabilization interface

The stabilization node subscribes to odometry with sensor-data QoS and a one-message queue. Pose is ENU and the child twist is FLU. The node converts to NED/FRD before calling the controller. It publishes eight signed forces in N on thruster_forces and the achieved FRD wrench on achieved_wrench. Both outputs use reliable QoS and a one-message queue. The controller advances using odometry timestamps. A 250 ms wall-time odometry timeout resets the integral and publishes zero forces. The node is the command source in the standalone ROS test. Gazebo actuation, PX4 command ownership and actuator-side command timeout remain integration work.

## Gazebo closed-loop command ownership

The standalone demo uses the C++ ROS 2 stabilization node as its single command source. Gazebo publishes 50 Hz ENU/FLU odometry and the clock through ros_gz_bridge. The node's actuator message contains eight dimensionless signed commands. The Gazebo plant maps these to N using the matching 2 N limit, rotates the forces to the world frame and applies each at its SDF-derived body offset. Missing commands time out after 250 ms on the plant side.

The demo plant uses an 11 kg rigid body, linear damping and fully submerged buoyancy with illustrative parameters. The plant omits added mass. Its 2 N disturbance is applied in the world down direction. PX4 and ros2_control are not connected in this standalone demonstration.

## Fault status in the Gazebo closed loop

The plant can independently suppress one thruster at 10 s and report its 1-based channel number at 10 Hz. The controller latches reported channels out of allocation. The ROS fault subscription uses a reliable queue of eight entries to retain separate fault events while the executor is busy. Loss of rank latches zero thrust for the lifetime of the node. Zero thrust is command shutdown. For the slightly negatively buoyant model it does not hold depth or establish safe recovery. The fault status in this experiment is simulated ground truth. Detection and a recovery policy remain separate work.

The ament package installs the Gazebo world, plant plugin, ROS launch file and stabilization YAML together. The YAML separates the motor command limit from the normalization full scale. The full scale matches the Gazebo plant's SDF value. A lower command limit scales down the actual permitted force without recalibrating the actuator.
