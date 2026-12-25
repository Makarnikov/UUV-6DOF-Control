"""Check the first 200 ms of unpowered, level Gazebo motion from gz topic text."""

import math
from pathlib import Path
import re
import sys


def main():
    text = Path(sys.argv[1]).read_text()
    samples = re.findall(r"stamp\s*\{\s*nsec: (\d+)\s*\}.*?position\s*\{\s*z: (\S+)", text, re.S)
    if len(samples) < 10:
        raise ValueError("Capture the first ten odometry samples before one second")
    depth, speed, dt = 1.0, 0.0, 0.002
    reported_depth, reported_speed = None, 0.0
    for i, (stamp, z) in enumerate(samples[:10], 1):
        if int(stamp) != i * 20_000_000:
            raise ValueError("Expected uninterrupted 50 Hz samples starting at 20 ms")
        # Semi-implicit Euler at 500 Hz. Weight minus buoyancy is 0.982 N.
        for _ in range(10):
            drag = (33 + 190 * abs(reported_speed)) * reported_speed
            speed += dt * (0.982 - drag) / 32.18
            depth += dt * speed
            # At startup the 500 Hz trace holds the previous link state for
            # sub-micrometre changes. Only drag consumes this sampled speed.
            if reported_depth is None or abs(depth - reported_depth) >= 1e-6:
                reported_depth, reported_speed = depth, speed
        if not math.isclose(-float(z), depth, abs_tol=1e-7, rel_tol=0):
            raise AssertionError((stamp, -float(z), depth))
    print(f"10 depths matched. Depth at 200 ms: {depth:.9f} m")


if __name__ == "__main__":
    main()
