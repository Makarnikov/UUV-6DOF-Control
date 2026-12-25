"""Sampled PD depth control for a level vehicle in still water."""

import argparse
from pathlib import Path

import numpy as np

from control_allocation import allocate_scaled_thrust, allocate_thrust
from hydrostatics import restoring_vector
from surge_simulation import rk4_step
from thruster_geometry import configuration_matrix
from vehicle_dynamics import VehicleParameters


def heave_command(depth, depth_rate, reference, kp, kd, restoring_z):
    """Return down-positive force (N) for a level vehicle."""
    return kp * (reference - depth) - kd * depth_rate + restoring_z


def update_integral_force(integral_force, increment, requested, achieved):
    """Freeze the integral when its increment would drive saturation deeper."""
    mismatch = requested - achieved
    if abs(mismatch) > 1e-9 and mismatch * increment > 0:
        return integral_force
    return integral_force + increment


def depth_example(with_disturbance=True, *, thrust_limit=None, ki=0.0,
                  constant_disturbance=False):
    """Run depth tracking with a 5 N pulse or a sustained 2 N step."""
    parameters = VehicleParameters(
        mass=11, inertia=(0.1, 0.1, 0.1), added_inertia=(0, 0, 2, 0, 0, 0),
        fluid_density=1000, displaced_volume=0.0105, center_of_buoyancy=(0, 0, -0.05),
        linear_damping=(0, 0, 8, 0, 0, 0), quadratic_damping=(0,) * 6,
    )
    reference, dt = 2.0, 0.02
    steps = 1500 if constant_disturbance else 600
    B = configuration_matrix()
    restoring_z = restoring_vector((0, 0, 0), parameters.mass, parameters.fluid_density,
                                    parameters.displaced_volume, (0, 0, 0),
                                    parameters.center_of_buoyancy)[2]
    states = np.zeros((steps + 1, 12))
    states[0, 2] = 1.0
    commands = np.empty(steps)
    if thrust_limit is None:
        allocate = allocate_thrust
    else:
        def allocate(matrix, wrench):
            return allocate_scaled_thrust(matrix, wrench, -thrust_limit, thrust_limit)
    integral_force = 0.0
    for index in range(steps):
        state = states[index]
        force = heave_command(state[2], state[8], reference, 13, 18, restoring_z) + integral_force
        achieved = B @ allocate(B, [0, 0, force, 0, 0, 0])
        commands[index] = achieved[2]
        increment = ki * (reference - state[2]) * dt
        integral_force = update_integral_force(integral_force, increment, force, achieved[2])
        if with_disturbance and index >= 250:
            if constant_disturbance:
                achieved[2] += 2.0
            elif index < 300:
                achieved[2] += 5.0
        states[index + 1] = rk4_step(state, achieved, parameters, dt)
    return np.arange(steps + 1)*dt, states, commands, reference


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("depth_response.png"))
    parser.add_argument("--thrust-limit", type=float, help="Symmetric per-thruster limit in N")
    parser.add_argument("--constant-disturbance", action="store_true",
                        help="Compare PID and PD after a sustained downward force")
    args = parser.parse_args()
    import matplotlib.pyplot as plt

    options = dict(thrust_limit=args.thrust_limit, constant_disturbance=args.constant_disturbance)
    time, states, commands, reference = depth_example(
        **options, ki=4 if args.constant_disturbance else 0
    )
    _, comparison, comparison_commands, _ = depth_example(
        **options, with_disturbance=args.constant_disturbance
    )
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(7.5, 5.2), layout="constrained")
    fig.suptitle("Closed-loop depth tracking")
    axes[0].plot(time, states[:, 2], color="#126782", lw=2, label="PID" if args.constant_disturbance else "With disturbance")
    axes[0].plot(time, comparison[:, 2], "--", color="#6a737d", label="PD" if args.constant_disturbance else "Nominal")
    axes[0].axhline(reference, color="#b25326", lw=1, label="Reference")
    axes[0].set_ylabel("Depth (m)")
    axes[0].legend()
    axes[1].plot(time[:-1], commands, color="#126782", lw=2)
    if args.constant_disturbance:
        axes[1].plot(time[:-1], comparison_commands, "--", color="#6a737d")
    if args.thrust_limit is not None:
        for sign in (-1, 1):
            axes[1].axhline(sign * 4 * args.thrust_limit, color="#b25326", linestyle="--")
    axes[1].set_ylabel("Allocated heave (N)")
    axes[1].set_xlabel("Time (s)")
    for ax in axes:
        ax.axvspan(5, time[-1] if args.constant_disturbance else 6, color="#f0af58", alpha=0.25)
        ax.grid(alpha=0.25)
    fig.savefig(args.output, dpi=160)
    print(f"Final depth {states[-1, 2]:.6f} m")
    print(f"Peak disturbed depth {states[:, 2].max():.6f} m")
    print(f"Final allocated heave {commands[-1]:.6f} N")


if __name__ == "__main__":
    main()
