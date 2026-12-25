"""Compare passive and active roll recovery for a neutrally buoyant UUV."""

import argparse
from pathlib import Path

import numpy as np

from control_allocation import allocate_scaled_thrust
from surge_simulation import rk4_step
from thruster_geometry import configuration_matrix
from vehicle_dynamics import VehicleParameters


def roll_example(active=True):
    """Simulate release from +30 degrees with a zero roll reference."""
    parameters = VehicleParameters(
        mass=11, inertia=(0.1, 0.1, 0.1), added_inertia=(0,) * 6,
        fluid_density=1000, displaced_volume=0.011, center_of_buoyancy=(0, 0, -0.05),
        linear_damping=(0, 0, 0, 0.12, 0, 0), quadratic_damping=(0,) * 6,
    )
    dt, steps = 0.02, 250
    B = configuration_matrix()
    states = np.zeros((steps + 1, 12))
    states[0, 3] = np.deg2rad(30)
    thrusters = np.zeros((steps, 8))
    for index in range(steps):
        state = states[index]
        if active:
            roll_moment = -4.0 * state[3] - 1.2 * state[9]
            thrusters[index] = allocate_scaled_thrust(B, [0, 0, 0, roll_moment, 0, 0],
                                                      -2.0, 2.0)
        states[index + 1] = rk4_step(state, B @ thrusters[index], parameters, dt)
    return np.arange(steps + 1) * dt, states, thrusters


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("roll_response.png"))
    args = parser.parse_args()
    import matplotlib.pyplot as plt

    time, active, thrusters = roll_example()
    _, passive, _ = roll_example(active=False)
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(7.5, 5.2), layout="constrained")
    fig.suptitle("Passive and active roll recovery")
    axes[0].plot(time, np.rad2deg(passive[:, 3]), "--", label="Passive", color="#6a737d")
    axes[0].plot(time, np.rad2deg(active[:, 3]), label="Roll PD", color="#126782")
    axes[0].set_ylabel("Roll (deg)")
    axes[0].legend()
    axes[1].plot(time[:-1], np.abs(thrusters).max(axis=1), color="#126782")
    axes[1].axhline(2, color="#b25326", linestyle="--", label="Thruster limit")
    axes[1].set_ylabel("Max absolute thrust (N)")
    axes[1].set_xlabel("Time (s)")
    axes[1].legend()
    for ax in axes:
        ax.grid(alpha=0.25)
    fig.savefig(args.output, dpi=160)
    for label, states in [("Passive", passive), ("PD", active)]:
        roll = np.rad2deg(states[:, 3])
        print(f"{label}: minimum {roll.min():.4f} deg, final {roll[-1]:.6f} deg")


if __name__ == "__main__":
    main()
