"""Gazebo ENU/FLU to PX4 NED/FRD for the isolated SITL transport test."""

import math

from px4_msgs.msg import VehicleOdometry


def px4_sample(msg):
    """Leave both timestamps zero for PX4 v1.16.2 receive-time stamping."""
    out = VehicleOdometry()
    out.pose_frame = VehicleOdometry.POSE_FRAME_NED
    p = msg.pose.pose.position
    out.position = [p.y, p.x, -p.z]

    # q_NED_FRD = q_NED_ENU * q_ENU_FLU * q_FLU_FRD, scalar first.
    q = msg.pose.pose.orientation
    norm = math.hypot(q.w, q.x, q.y, q.z)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("Invalid Gazebo orientation")
    w, x, y, z = (v / norm for v in (q.w, q.x, q.y, q.z))
    out.q = [v / math.sqrt(2) for v in (w + z, x + y, x - y, w - z)]

    out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_BODY_FRD
    v, omega = msg.twist.twist.linear, msg.twist.twist.angular
    out.velocity = [v.x, -v.y, -v.z]
    out.angular_velocity = [omega.x, -omega.y, -omega.z]
    out.position_variance = [math.nan] * 3
    out.orientation_variance = [math.nan] * 3
    out.velocity_variance = [math.nan] * 3
    return out
