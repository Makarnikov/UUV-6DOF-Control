"""Open-loop surge example with a closed-form reference in still water."""

import argparse
from pathlib import Path

import numpy as np

from control_allocation import allocate_thrust
from thruster_geometry import configuration_matrix
from vehicle_dynamics import VehicleParameters, state_rate


def rk4_step(state, wrench, parameters, dt):
    """Advance the state with a wrench held fixed over one step."""
    k1 = state_rate(state, wrench, parameters)
    k2 = state_rate(state + dt * k1 / 2, wrench, parameters)
    k3 = state_rate(state + dt * k2 / 2, wrench, parameters)
    k4 = state_rate(state + dt * k3, wrench, parameters)
    return state + dt * (k1 + 2*k2 + 2*k3 + k4) / 6


def simulate_constant_wrench(initial_state, wrench, parameters, dt, steps):
    """Integrate [eta, nu] at fixed time steps using classical RK4."""
    if not np.isfinite(dt) or dt <= 0 or steps < 1:
        raise ValueError("Expected a positive time step and at least one step")
    state = np.array(initial_state, dtype=float)
    history = [state.copy()]
    for _ in range(steps):
        state = rk4_step(state, wrench, parameters, dt)
        history.append(state)
    return np.arange(steps + 1) * dt, np.asarray(history)


def surge_example():
    """Return one illustrative 10 s experiment and its analytical solution."""
    mass, added_surge_mass, drag, force = 11.0, 2.0, 8.0, 20.0
    parameters = VehicleParameters(
        mass=mass, inertia=(0.1, 0.1, 0.1), added_inertia=(added_surge_mass, 0, 0, 0, 0, 0),
        fluid_density=1000, displaced_volume=0.011, center_of_buoyancy=(0, 0, -0.05),
        linear_damping=(drag, 0, 0, 0, 0, 0), quadratic_damping=(0,) * 6,
    )
    # The allocation origin coincides with the CG in this example.
    B = configuration_matrix()
    wrench = B @ allocate_thrust(B, [force, 0, 0, 0, 0, 0])
    time, states = simulate_constant_wrench(np.zeros(12), wrench, parameters, 0.02, 500)
    time_constant = (mass + added_surge_mass) / drag
    steady_speed = force / drag
    velocity = steady_speed * (1 - np.exp(-time / time_constant))
    position = steady_speed * (time - time_constant * (1 - np.exp(-time / time_constant)))
    return time, states, position, velocity


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("surge_response.png"))
    args = parser.parse_args()
    import matplotlib.pyplot as plt

    time, states, position, velocity = surge_example()
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(7.5, 5.2), layout="constrained")
    fig.suptitle("Open-loop surge under 20 N thrust")
    for ax, simulated, exact, label in [
        (axes[0], states[:, 6], velocity, "Forward speed (m/s)"),
        (axes[1], states[:, 0], position, "North position (m)"),
    ]:
        ax.plot(time, simulated, color="#126782", lw=2.4, label="6-DOF simulation")
        ax.plot(time[::25], exact[::25], linestyle="none", marker="o",
                markerfacecolor="white", markeredgecolor="#d16c25", label="Analytical")
        ax.set_ylabel(label)
        ax.grid(alpha=0.25)
    axes[0].legend(loc="lower right")
    axes[1].set_xlabel("Time (s)")
    fig.savefig(args.output, dpi=160)
    print(f"At {time[-1]:g} s: x = {states[-1, 0]:.6f} m, u = {states[-1, 6]:.6f} m/s")
    print(f"Peak analytical errors: {np.max(abs(states[:, 0] - position)):.3g} m, "
          f"{np.max(abs(states[:, 6] - velocity)):.3g} m/s")


if __name__ == "__main__":
    main()
