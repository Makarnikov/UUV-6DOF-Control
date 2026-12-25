"""Vehicle stabilization and planar velocity tracking with one bounded allocator."""

import argparse
from pathlib import Path

import numpy as np

from attitude_simulation import attitude_moment
from control_allocation import allocate_available_thrust
from depth_simulation import heave_command, update_integral_force
from rotation_matrix import rotation_body_to_ned
from surge_simulation import rk4_step
from thruster_geometry import configuration_matrix, heavy_configuration
from vehicle_dynamics import HEAVY_BENCHMARK, VehicleParameters


def stabilization_example(*, planar_reference=None, failed_thruster=None, heavy=False):
    """Track depth, attitude and optional BODY surge/sway references in m/s."""
    parameters = HEAVY_BENCHMARK if heavy else VehicleParameters(
        mass=11, inertia=(0.1, 0.1, 0.1), added_inertia=(0, 0, 2, 0, 0, 0),
        fluid_density=1000, displaced_volume=0.0105, center_of_buoyancy=(0, 0, -0.05),
        linear_damping=(4, 4, 8, 0.12, 0.12, 0.12), quadratic_damping=(0,) * 6,
    )
    if planar_reference is not None:
        planar_reference = np.asarray(planar_reference, dtype=float)
        if planar_reference.shape != (2,) or not np.isfinite(planar_reference).all():
            raise ValueError("Expected two finite BODY velocity references")
    dt, steps = 0.02, 1250
    depth_target = 2.0
    depth_kp, depth_kd, depth_ki = (45, 45, 7) if heavy else (13, 18, 4)
    angle_target = np.deg2rad([0, 0, 45])
    kp = np.array([10, 10, 1] if heavy else [4.0, 4.0, 1.0])
    kd = np.array([3, 3, 0.5] if heavy else [1.2, 1.2, 0.5])
    B = heavy_configuration() if heavy else configuration_matrix()
    # Fossen g_z in NED is buoyancy minus weight.
    restoring_z = parameters.gravity * (parameters.fluid_density * parameters.displaced_volume - parameters.mass)
    states = np.zeros((steps + 1, 12))
    states[0, 2] = 1.0
    states[0, 3:6] = np.deg2rad([25, -20, -30])
    thrust = np.empty((steps, 8))
    integral_force = 0.0
    available = np.ones(B.shape[1], dtype=bool)
    if failed_thruster is not None and failed_thruster not in range(1, B.shape[1] + 1):
        raise ValueError("Thruster number must be between 1 and 8")
    for index in range(steps):
        state = states[index]
        angles = state[3:6]
        ned_down_in_body = rotation_body_to_ned(*angles)[2, :]
        depth_rate = ned_down_in_body @ state[6:9]
        requested_down = heave_command(state[2], depth_rate, depth_target,
                                       depth_kp, depth_kd, restoring_z) + integral_force
        moment = attitude_moment(angles, state[9:], angle_target, kp, kd)
        body_force = requested_down * ned_down_in_body
        if planar_reference is not None:
            # Drag feedforward plus feedback on the measured BODY velocities.
            effort = 8.0 * (planar_reference - state[6:8])
            effort += np.asarray(parameters.linear_damping[:2]) * planar_reference
            effort += (np.asarray(parameters.quadratic_damping[:2]) *
                       np.abs(planar_reference) * planar_reference)
            planar_force = np.r_[effort, 0.0]
            # Keep this contribution orthogonal to NED down.
            body_force += planar_force - (planar_force @ ned_down_in_body) * ned_down_in_body
        requested = np.r_[body_force, moment]
        if failed_thruster is not None and index == 500:
            available[failed_thruster - 1] = False
        thrust[index] = allocate_available_thrust(B, requested, -2.0, 2.0, available)
        applied = B @ thrust[index]
        achieved_down = ned_down_in_body @ applied[:3]
        integral_force = update_integral_force(
            integral_force, depth_ki * (depth_target - state[2]) * dt, requested_down, achieved_down
        )
        if index >= 250:
            applied[:3] += 2.0 * ned_down_in_body
        states[index + 1] = rk4_step(state, applied, parameters, dt)
    return np.arange(steps + 1) * dt, states, thrust


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--heavy", action="store_true", help="Use the Heavy reference adaptation")
    parser.add_argument("--output", type=Path, default=Path("stabilization_response.png"))
    parser.add_argument("--velocity", type=float, nargs=2, metavar=("SURGE", "SWAY"))
    parser.add_argument("--fail-thruster", type=int, choices=range(1, 5),
                        help="Disable one horizontal motor at 10 s")
    args = parser.parse_args()
    import matplotlib.pyplot as plt

    time, states, thrust = stabilization_example(
        planar_reference=args.velocity, failed_thruster=args.fail_thruster, heavy=args.heavy
    )
    row_count = 3 if args.velocity is None else 4
    fig, axes = plt.subplots(row_count, 1, sharex=True, figsize=(7.5, 2 * row_count),
                             layout="constrained")
    fig.suptitle("Tracking with a shared thruster allocator")
    axes[0].plot(time, states[:, 2], color="#126782", label="Depth")
    axes[0].axhline(2, linestyle="--", color="#6a737d", label="Target")
    axes[0].axvline(5, color="#d16c25", alpha=0.6, label="2 N load starts")
    axes[0].set_ylabel("Depth (m)")
    axes[0].legend()
    for i, label in enumerate(("Roll", "Pitch", "Yaw")):
        axes[1].plot(time, np.rad2deg(states[:, 3+i]), label=label)
    axes[1].axhline(45, linestyle="--", color="#6a737d", alpha=0.7)
    axes[1].set_ylabel("Angle (deg)")
    axes[1].legend()
    if args.velocity is not None:
        for index, label in enumerate(("Surge", "Sway")):
            line, = axes[2].plot(time, states[:, 6+index], label=label)
            axes[2].axhline(args.velocity[index], linestyle="--", color=line.get_color(),
                            alpha=0.6)
        axes[2].set_ylabel("BODY speed (m/s)")
        axes[2].legend()
        print("Final BODY surge and sway (m/s):", states[-1, 6:8])
    axes[-1].plot(time[:-1], np.max(np.abs(thrust), axis=1), color="#126782")
    axes[-1].axhline(2, linestyle="--", color="#b25326")
    axes[-1].set_ylabel("Max abs thrust (N)")
    axes[-1].set_xlabel("Time (s)")
    for ax in axes:
        ax.grid(alpha=0.25)
    if args.fail_thruster is not None:
        for ax in axes:
            ax.axvline(10, color="#a33b52", linestyle=":", alpha=0.85)
        axes[-1].plot(time[:-1], np.abs(thrust[:, args.fail_thruster - 1]), color="#a33b52",
                      label=f"T{args.fail_thruster}")
        axes[-1].legend()
    fig.savefig(args.output, dpi=160)
    print("Final depth (m):", states[-1, 2])
    print("Final angles (deg):", np.rad2deg(states[-1, 3:6]))
    print("Peak absolute thrust (N):", np.abs(thrust).max())


if __name__ == "__main__":
    main()
