"""Verify depth, attitude, planar BODY velocity and bounds in the Gazebo demo."""

import argparse
import json
import math
from statistics import mean
import time

from actuator_msgs.msg import Actuators
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--velocity", type=float, nargs=2, default=(0.0, 0.0),
                        metavar=("SURGE", "SWAY"))
    parser.add_argument("--failed-thruster", type=int, choices=range(1, 9))
    parser.add_argument("--ros2-control", action="store_true",
                        help="Check exclusive actuator ownership by the hardware adapter")
    parser.add_argument("--tilted", action="store_true", help="Require a tilted start and recovery")
    parser.add_argument("--telemetry", help="Write verified T1 scenario data to a new JSON file")
    args = parser.parse_args()
    if args.telemetry and (args.failed_thruster != 1 or list(args.velocity) != [0.08, -0.04]
                           or not args.ros2_control):
        parser.error("Telemetry requires --failed-thruster 1 --velocity 0.08 -0.04 --ros2-control")
    rclpy.init()
    node = rclpy.create_node("gazebo_stabilization_probe")
    samples, forces, normalized_commands = [], [], []

    def record(msg):
        position, q = msg.pose.pose.position, msg.pose.pose.orientation
        roll_flu = math.atan2(2*(q.w*q.x + q.y*q.z), 1-2*(q.x*q.x + q.y*q.y))
        pitch_flu = math.asin(max(-1, min(1, 2*(q.w*q.y - q.z*q.x))))
        yaw_enu = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        yaw_ned = math.remainder(math.pi/2 - yaw_enu, 2*math.pi)
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec*1e-9
        velocity = msg.twist.twist.linear
        samples.append((t, -position.z, math.degrees(roll_flu), -math.degrees(pitch_flu),
                        math.degrees(yaw_ned), velocity.x, -velocity.y))

    node.create_subscription(Odometry, "/uuv/odometry", record, qos_profile_sensor_data)
    node.create_subscription(Float64MultiArray, "/uuv/thruster_forces", forces.append, 10)
    node.create_subscription(Actuators, "/uuv/actuator_commands", normalized_commands.append, 10)
    deadline = time.monotonic() + 55
    try:
        while time.monotonic() < deadline and (not samples or samples[-1][0] < 25):
            rclpy.spin_once(node, timeout_sec=0.1)
        assert samples and samples[-1][0] >= 25 and forces, "Incomplete Gazebo telemetry"
        assert all(len(m.data) == 8 and max(map(abs, m.data)) <= 2 + 1e-12
                   for m in forces), "Invalid thrust command"
        settled = [sample for sample in samples if 24 <= sample[0] <= 25.02]
        assert len(settled) >= 30, "Insufficient samples in settled window"
        _, depth, roll, pitch, yaw, surge, sway = map(mean, zip(*settled, strict=True))
        print(f"{len(samples)} odometry messages, {len(forces)} motor commands")
        print(f"Mean over 24–25 s: depth={depth:.5f} m, "
              f"roll/pitch/yaw=({roll:.5f}, {pitch:.5f}, {yaw:.5f}) deg, "
              f"surge/sway=({surge:.5f}, {sway:.5f}) m/s")
        print(f"Peak absolute thrust: {max(abs(f) for m in forces for f in m.data):.5f} N")
        for sample in settled:
            _, z, phi, theta, psi, u, v = sample
            assert abs(z - 2) < 0.06, sample
            assert max(abs(phi), abs(theta), abs(psi - 45)) < 1, sample
            assert max(abs(u - args.velocity[0]), abs(v - args.velocity[1])) < 0.015, sample
        if args.tilted:
            t0, _, phi0, theta0, *_ = samples[0]
            print(f"First sample at {t0:.3f} s: roll {phi0:.3f}, pitch {theta0:.3f} deg")
            assert t0 < 0.1 and phi0 > 10 and theta0 < -6, "Missed tilted start"
            recovered = [s for s in samples if 4 <= s[0] < 5]
            assert len(recovered) >= 30, "Missing pre-disturbance samples"
            peak = max(max(abs(s[2]), abs(s[3])) for s in recovered)
            print(f"Peak absolute roll or pitch during 4–5 s: {peak:.5f} deg")
            assert peak < 1, "Attitude did not recover before the disturbance"
        if args.ros2_control:
            publishers = node.get_publishers_info_by_topic("/uuv/actuator_commands")
            assert len(publishers) == 1, "Expected exactly one actuator publisher"
            owner = publishers[0].node_name
            assert owner != "uuv_stabilization", "Direct controller output is still enabled"
            print(f"Exclusive ROS actuator publisher: {owner}")
        if args.failed_thruster is not None:
            index = args.failed_thruster - 1
            stamped = [
                (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg.normalized)
                for msg in normalized_commands
            ]
            before = [cmd[index] for stamp, cmd in stamped if 8 <= stamp < 10]
            after = [cmd[index] for stamp, cmd in stamped if stamp >= 10.3]
            assert before and max(map(abs, before)) > 0.01, "Faulted motor was not active"
            assert len(after) >= 30 and max(map(abs, after)) == 0, "Faulted motor was commanded"
            print(f"T{args.failed_thruster} commanded before fault and held at zero after 10.3 s")
            if args.telemetry:
                assert samples[0][0] < 1 and stamped[0][0] < 1, "Start verifier before launch"
                assert all(len(cmd) == 8 and all(abs(x) <= 1 for x in cmd)
                           for _, cmd in stamped), "Invalid normalized actuator command"
                with open(args.telemetry, "x") as stream:
                    json.dump({"odometry": samples,
                               "normalized": [[t, *cmd] for t, cmd in stamped]},
                              stream, allow_nan=False)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
