"""Offline frame checks for Gazebo odometry. No DDS publication or clock sync."""

import math
import unittest

from nav_msgs.msg import Odometry
import numpy as np
from px4_msgs.msg import VehicleOdometry
from rclpy.serialization import deserialize_message, serialize_message


from px4_odometry import px4_sample


class TestPx4Odometry(unittest.TestCase):
    def test_east_and_body_signs_after_serialization(self):
        msg = Odometry()
        msg.header.stamp.sec = 2
        msg.header.stamp.nanosec = 3456789
        p = msg.pose.pose.position
        p.x, p.y, p.z = 3.0, 5.0, -2.0
        msg.pose.pose.orientation.w = 1.0
        v, omega = msg.twist.twist.linear, msg.twist.twist.angular
        v.x, v.y, v.z = 0.4, 0.2, -0.1
        omega.x, omega.y, omega.z = 0.1, -0.2, 0.3
        out = deserialize_message(serialize_message(px4_sample(msg)), VehicleOdometry)
        self.assertEqual((out.timestamp, out.timestamp_sample), (0, 0))
        self.assertEqual(out.pose_frame, VehicleOdometry.POSE_FRAME_NED)
        self.assertEqual(out.velocity_frame, VehicleOdometry.VELOCITY_FRAME_BODY_FRD)
        np.testing.assert_allclose(out.position, [5, 3, 2])
        np.testing.assert_allclose(out.q, np.array([1, 0, 0, 1]) / math.sqrt(2))
        np.testing.assert_allclose(out.velocity, [0.4, -0.2, 0.1])
        np.testing.assert_allclose(out.angular_velocity, [0.1, 0.2, -0.3])

    def test_north_with_positive_roll(self):
        msg = Odometry()
        q = msg.pose.pose.orientation
        # ENU yaw +90 degrees followed by body roll +90 degrees.
        q.w = q.x = q.y = q.z = 0.5
        np.testing.assert_allclose(px4_sample(msg).q, np.array([1, 1, 0, 0]) / math.sqrt(2))

    def test_invalid_quaternion(self):
        msg = Odometry()
        for value in (0.0, math.nan):
            msg.pose.pose.orientation.w = value
            with self.assertRaises(ValueError):
                px4_sample(msg)


if __name__ == "__main__":
    unittest.main()
