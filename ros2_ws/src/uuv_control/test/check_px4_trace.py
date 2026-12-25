"""Compare a moving SITL probe CSV with the corresponding PX4 ULog."""

import argparse
import csv

import numpy as np
from pyulog import ULog


def clock_rates(host_ns, sim_ns, receive_us):
    """Fit elapsed simulation seconds per host second, allowing fixed offsets."""
    host = np.asarray(host_ns, dtype=np.int64)
    if len(host) < 2 or np.any(np.diff(host) <= 0):
        raise ValueError("Expected increasing host timestamps")
    seconds = (host - host[0]) / 1e9
    clocks = np.column_stack(((np.asarray(sim_ns) - sim_ns[0]) / 1e9,
                              (np.asarray(receive_us) - receive_us[0]) / 1e6))
    return np.polyfit(seconds, clocks, 1)[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace")
    parser.add_argument("ulog")
    args = parser.parse_args()
    with open(args.trace, newline="") as stream:
        rows = list(csv.DictReader(stream))
    stamps = [int(row["sim_ns"]) for row in rows]
    positions = [tuple(float(row[key]) for key in ("north_m", "east_m", "down_m"))
                 for row in rows]
    # The moving scenario has unique float32 positions, unlike stationary tests.
    index = {p: i for i, p in enumerate(positions)}
    if len(index) != len(rows) or len(rows) < 2 or min(np.diff(stamps)) <= 0:
        raise ValueError("Expected unique moving positions and increasing simulation time")
    log = ULog(args.ulog)
    data = log.get_dataset("vehicle_visual_odometry").data
    received = data["timestamp"].astype(np.int64)
    if len(received) < 2 or min(np.diff(received)) <= 0:
        raise ValueError("Missing or non-increasing PX4 reception times")
    if not np.array_equal(received, data["timestamp_sample"]):
        raise ValueError("Expected reception-time stamping")
    # Ignore preliminary sends only before the first traced position.
    records = [tuple(map(float, p)) for p in zip(
        *(data[f"position[{i}]"] for i in range(3)), strict=True)]
    start = next((i for i, p in enumerate(records) if p in index), len(records))
    received = received[start:]
    matched = [index[p] for p in records[start:]]
    print(f"Unmatched leading records: {start}")
    if len(matched) < 2 or min(np.diff(matched)) <= 0:
        raise ValueError("Repeated or reordered records")
    sim_ms = (stamps[matched[-1]] - stamps[matched[0]]) / 1e6
    px_ms = (received[-1] - received[0]) / 1e3
    print(f"Profile {log.initial_parameters['SDLOG_PROFILE']}, ULog dropouts {len(log.dropouts)}")
    print(f"Matched {len(matched)}/{len(rows)} in order, {(len(matched)-1)*1000/px_ms:.2f} Hz")
    print(f"Matched span: Gazebo {sim_ms:.1f} ms, PX4 {px_ms:.1f} ms")
    if "host_ns" in rows[0]:
        host = [int(rows[i]["host_ns"]) for i in matched]
        gz_rate, px_rate = clock_rates(host, [stamps[i] for i in matched], received)
        print(f"Host span {(host[-1] - host[0])/1e6:.1f} ms")
        print(f"Seconds per host second: Gazebo {gz_rate:.6f}, PX4 {px_rate:.6f}")
    if len(matched) != len(rows):
        raise SystemExit("Incomplete ULog coverage. This alone cannot establish DDS loss.")


if __name__ == "__main__":
    main()
