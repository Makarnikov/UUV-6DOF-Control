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
