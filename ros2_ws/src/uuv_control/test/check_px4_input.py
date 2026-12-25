"""Forward simulated odometry only to the dedicated disarmed SIH test namespace."""

import argparse
import csv
import time

from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry, VehicleStatus
import rclpy
from rclpy.qos import qos_profile_sensor_data

from px4_odometry import px4_sample


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace", help="Save simulation timestamps and NED positions as CSV")
    parser.add_argument("--warmup", type=int, default=0, help="Preliminary sends before tracing")
    args = parser.parse_args()
    if args.warmup < 0:
        parser.error("--warmup must be nonnegative")
    trace = []
    rclpy.init()
    node = rclpy.create_node("uuv_sih_probe")
    pub = node.create_publisher(VehicleOdometry, "/uuv_sih/fmu/in/vehicle_visual_odometry", 1)
    last_disarmed = None
    sent = 0
    preliminary = 0

    def status(msg):
        nonlocal last_disarmed
        if msg.arming_state != VehicleStatus.ARMING_STATE_DISARMED:
            raise RuntimeError("Expected disarmed SITL")
        last_disarmed = time.monotonic()

    def forward(msg):
        nonlocal sent, preliminary
        if last_disarmed is None or time.monotonic() - last_disarmed > 1.5:
            return
        if pub.get_subscription_count() != 1:
            return
        sample = px4_sample(msg)
        host_ns = time.monotonic_ns()
        pub.publish(sample)
        if preliminary < args.warmup:
            preliminary += 1
            return
        if args.trace:
            stamp = msg.header.stamp
            trace.append((stamp.sec * 10**9 + stamp.nanosec, host_ns, *map(float, sample.position)))
        sent += 1
        if sent % 100 == 0:
            print(sent, sample.position, sample.velocity, flush=True)

    node.create_subscription(VehicleStatus, "/uuv_sih/fmu/out/vehicle_status_v1",
                             status, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/uuv/odometry", forward, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 40
        while sent < 950 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        print(f"Published {preliminary} warmup and {sent} measured samples, disarmed status seen: {last_disarmed is not None}")
        if args.trace:
            with open(args.trace, "x", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("sim_ns", "host_ns", "north_m", "east_m", "down_m"))
                writer.writerows(trace)
        if sent < 100:
            raise RuntimeError("Insufficient samples; check namespace, status and DDS discovery")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
