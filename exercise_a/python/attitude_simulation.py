"""Bounded ZYX attitude feedback for an illustrative neutral vehicle."""

import argparse
from pathlib import Path

import numpy as np

from control_allocation import allocate_scaled_thrust
from kinematics import euler_rate_matrix
from surge_simulation import rk4_step
from thruster_geometry import configuration_matrix
from vehicle_dynamics import VehicleParameters


def attitude_moment(angles, angular_velocity, reference, kp, kd):
    """Return BODY moment (N m) from Euler angle and rate errors."""
    error = np.asarray(reference) - angles
    error[2] = (error[2] + np.pi) % (2 * np.pi) - np.pi
    T = euler_rate_matrix(*angles[:2])
    euler_effort = kp * error - kd * (T @ angular_velocity)
    # Match power in the Euler and body coordinates.
    return T.T @ euler_effort


def attitude_example():
    """Track level roll and pitch and a +45-degree heading."""
    parameters = VehicleParameters(
        mass=11, inertia=(0.1, 0.1, 0.1), added_inertia=(0,) * 6,
        fluid_density=1000, displaced_volume=0.011, center_of_buoyancy=(0, 0, -0.05),
        linear_damping=(0, 0, 0, 0.12, 0.12, 0.12), quadratic_damping=(0,) * 6,
    )
    dt, steps = 0.02, 400
    target = np.deg2rad([0, 0, 45])
    kp = np.array([4.0, 4.0, 1.0])
    kd = np.array([1.2, 1.2, 0.5])
    B = configuration_matrix()
    states = np.zeros((steps + 1, 12))
    states[0, 3:6] = np.deg2rad([25, -20, -30])
    thrusters = np.empty((steps, 8))
    for index in range(steps):
        state = states[index]
        moment = attitude_moment(state[3:6], state[9:], target, kp, kd)
        thrusters[index] = allocate_scaled_thrust(B, np.r_[np.zeros(3), moment], -2.0, 2.0)
        states[index + 1] = rk4_step(state, B @ thrusters[index], parameters, dt)
    return np.arange(steps + 1) * dt, states, thrusters, target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("attitude_response.png"))
    args = parser.parse_args()
    import matplotlib.pyplot as plt

    time, states, thrusters, target = attitude_example()
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(7.5, 5.2), layout="constrained")
    fig.suptitle("Bounded three-axis attitude tracking")
    for index, (label, color) in enumerate(zip(
            ("Roll", "Pitch", "Yaw"), ("#126782", "#a33b52", "#d16c25"))):
        axes[0].plot(time, np.rad2deg(states[:, 3 + index]), color=color, label=label)
        axes[0].axhline(np.rad2deg(target[index]), linestyle="--", color=color, alpha=0.5)
    axes[0].set_ylabel("Euler angle (deg)")
    axes[0].set_yticks([-30, -15, 0, 15, 30, 45])
    axes[0].legend()
    axes[1].plot(time[:-1], np.abs(thrusters).max(axis=1), color="#126782")
    axes[1].axhline(2, color="#b25326", linestyle="--", label="Thruster limit")
    axes[1].set_ylabel("Max absolute thrust (N)")
    axes[1].set_xlabel("Time (s)")
    axes[1].legend()
    for ax in axes:
        ax.grid(alpha=0.25)
    fig.savefig(args.output, dpi=160)
    print("Final Euler angles (deg):", np.rad2deg(states[-1, 3:6]))
    print("Peak absolute thrust (N):", np.abs(thrusters).max())


if __name__ == "__main__":
    main()
