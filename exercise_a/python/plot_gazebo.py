"""Plot the verified moving T1 scenario with the default stabilization YAML."""

import argparse
import json

import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry")
    parser.add_argument("output")
    args = parser.parse_args()
    with open(args.telemetry) as stream:
        data = json.load(stream)
    t, z, roll, pitch, yaw, u, v = np.asarray(data["odometry"]).T
    commands = np.asarray(data["normalized"])
    tc, thrust = commands[:, 0], commands[:, 1:] * 2.0
    fig, grid = plt.subplots(3, 2, figsize=(12, 8), sharex=True)
    axes = grid.ravel()
    blue, green, red = "#14629c", "#008477", "#b74728"
    panels = [
        ("Depth (m)", [(t, z, "Depth", blue)], [2]),
        ("Heading (deg)", [(t, yaw, "Yaw", blue)], [45]),
        ("Body velocity (m/s)", [(t, u, "Surge", blue), (t, v, "Sway", green)], [0.08, -0.04]),
        ("Attitude (deg)", [(t, roll, "Roll", blue), (t, pitch, "Pitch", green)], [0]),
        ("Commanded thrust (N)", [(tc, np.max(abs(thrust), axis=1), "Peak |T1–T8|", blue)], [2]),
        ("Horizontal thruster commands (N)",
         [(tc, thrust[:, i], f"T{i+1}", c) for i, c in enumerate([red, green, blue, "#764995"])], []),
    ]
    for ax, (title, lines, targets) in zip(axes, panels, strict=True):
        ax.set_title(title, loc="left", weight="bold", fontsize=11)
        ax.grid(axis="y", alpha=0.2)
        ax.spines[["top", "right"]].set_visible(False)
        for x, y, label, color in lines:
            ax.plot(x, y, color=color, label=label, lw=1.6)
        for target in targets:
            ax.axhline(target, color="#313c4c", ls="--", lw=1)
        for event in (5, 10):
            ax.axvline(event, color=red, ls=":", lw=1.3)
        ax.set_xlim(0, 25)
        ax.set_xticks([0, 5, 10, 15, 20, 25])
        if len(lines) > 1:
            ax.legend(loc="upper right" if ax is axes[2] else "best", ncol=len(lines), fontsize=8)
    if max(abs(u[0]), abs(v[0])) > 2 and max(abs(u[1:]).max(), abs(v[1:]).max()) < 1:
        axes[2].set_ylim(-0.12, 0.26)
        axes[2].text(0.03, 0.79, f"First sample off scale\nu = {u[0]:.2f}, v = {v[0]:.2f} m/s",
                     transform=axes[2].transAxes, fontsize=8, color=red)
    if max(abs(roll).max(), abs(pitch).max()) < 1:
        axes[3].set_ylim(-1, 1)
    for ax in grid[-1]:
        ax.set_xlabel("Simulation time (s)")
    fig.text(0.07, 0.95, "Exercise A  /  Heavy closed-loop Gazebo test", fontsize=19, weight="bold")
    fig.text(0.07, 0.91, "5 s   +2 N downward load      •      10 s   T1 disabled      •      "
             "Dashed lines mark targets or the 2 N command limit", color="#435268")
    fig.subplots_adjust(left=0.07, right=0.97, top=0.84, bottom=0.08, hspace=0.42)
    fig.savefig(args.output, dpi=160)


if __name__ == "__main__":
    main()
