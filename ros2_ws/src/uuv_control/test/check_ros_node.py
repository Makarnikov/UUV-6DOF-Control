"""Smoke test for an isolated stabilization_node with zero yaw/surge/sway targets."""

import math
import time
import rclpy
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, Int32
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node('stabilization_probe')
forces, wrenches = [], []
force_subscription = node.create_subscription(Float64MultiArray, 'thruster_forces', forces.append, 10)
wrench_subscription = node.create_subscription(WrenchStamped, 'achieved_wrench', wrenches.append, 10)
odometry = node.create_publisher(Odometry, 'odometry', qos_profile_sensor_data)
fault = node.create_publisher(Int32, 'failed_thruster', 10)

def wait_for(predicate):
    end = time.monotonic() + 4
    while not predicate() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
    assert predicate()

def send(nsecs, flu_vertical_speed):
    sample = Odometry()
    sample.header.stamp.sec = 1
    sample.header.stamp.nanosec = nsecs
    sample.header.frame_id = 'world'
    sample.child_frame_id = 'base_link'
    sample.pose.pose.position.z = -1.0
    sample.pose.pose.orientation.z = math.sqrt(0.5)
    sample.pose.pose.orientation.w = math.sqrt(0.5)
    sample.twist.twist.linear.z = float(flu_vertical_speed)
    odometry.publish(sample)

wait_for(lambda: odometry.get_subscription_count() and
         force_subscription.get_publisher_count() and wrench_subscription.get_publisher_count())
send(0, 0)
wait_for(lambda: forces and wrenches)
assert max(abs(x - y) for x, y in zip(forces[-1].data, [0,0,0,0,-2,-2,-2,-2], strict=True)) < 1e-10
assert abs(wrenches[-1].wrench.force.z - 8) < 1e-10
send(20_000_000, -0.85)
wait_for(lambda: len(wrenches) >= 2)
assert abs(wrenches[-1].wrench.force.z - 5.768) < 1e-10
print('FRD achieved heave: 8.000 N, then 5.768 N with downward velocity')
wait_for(lambda: len(forces) >= 3 and not any(forces[-1].data))
print('All eight commands zero after odometry timeout')
wait_for(lambda: fault.get_subscription_count() > 0)
last_count = len(forces)
send(40_000_000, 0)
wait_for(lambda: len(forces) > last_count and any(forces[-1].data))
last_count = len(forces)
for channel in (1, 2, 3):
    fault.publish(Int32(data=channel))
wait_for(lambda: len(forces) > last_count and not any(forces[-1].data))
last_count = len(forces)
send(60_000_000, 0)
wait_for(lambda: len(forces) > last_count)
assert not any(forces[-1].data), "Control resumed despite lost wrench authority"
print('All eight commands stay zero after confirmed rank loss')
node.destroy_node()
rclpy.shutdown()
