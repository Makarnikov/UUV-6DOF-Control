#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>

#include <Eigen/Geometry>
#include <actuator_msgs/msg/actuators.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>

#include "uuv_control/stabilization.hpp"

namespace uuv_control
{

class StabilizationNode final : public rclcpp::Node
{
public:
  StabilizationNode()
  : Node("uuv_stabilization"), allocator_(reference_configuration(),
      {true, true, true, true, true, true, true, true}), controller_(load_gains())
  {
    reference_.depth = declare_parameter("target_depth", 2.0);
    reference_.angles = {0, 0, declare_parameter("target_yaw_rad", std::acos(-1.0) / 4)};
    reference_.planar_velocity = {
      declare_parameter("target_surge", 0.08), declare_parameter("target_sway", -0.04)};
    const double limit = declare_parameter("thruster_limit", 2.0);
    actuator_full_scale_ = declare_parameter("actuator_full_scale", 2.0);
    if (!std::isfinite(limit) || limit <= 0 || !std::isfinite(actuator_full_scale_) ||
      limit > actuator_full_scale_ ||
      !std::isfinite(reference_.depth) || !reference_.angles.allFinite() ||
      !reference_.planar_velocity.allFinite())
    {
      throw std::invalid_argument("Invalid stabilization node parameters");
    }
    limit_.setConstant(limit);
    thrust_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("thruster_forces", 1);
    if (declare_parameter("publish_actuator_commands", true)) {
      actuator_pub_ = create_publisher<actuator_msgs::msg::Actuators>("actuator_commands", 1);
    }
    wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>("achieved_wrench", 1);
    odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odometry", rclcpp::SensorDataQoS().keep_last(1),
      [this](const nav_msgs::msg::Odometry & message) {on_odometry(message);});
    fault_sub_ = create_subscription<std_msgs::msg::Int32>(
      "failed_thruster", rclcpp::QoS(8).reliable(),
      [this](const std_msgs::msg::Int32 & message) {on_fault(message.data);});
    watchdog_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
        if (have_stamp_ &&
          std::chrono::steady_clock::now() - last_arrival_ >= std::chrono::milliseconds(250))
        {
          stop();
        }
      });
  }

private:
  StabilizationGains load_gains()
  {
    return {
      declare_parameter("depth_kp", 45.0), declare_parameter("depth_ki", 7.0),
      declare_parameter("depth_kd", 45.0), declare_parameter("restoring_down", -0.982),
      {declare_parameter("roll_kp", 10.0), declare_parameter("pitch_kp", 10.0),
        declare_parameter("yaw_kp", 1.0)},
      {declare_parameter("roll_kd", 3.0), declare_parameter("pitch_kd", 3.0),
        declare_parameter("yaw_kd", 0.5)},
      {declare_parameter("surge_kp", 8.0), declare_parameter("sway_kp", 8.0)},
      {declare_parameter("surge_drag", 13.7), declare_parameter("sway_drag", 0.0)},
      {declare_parameter("surge_quadratic", 141.0), declare_parameter("sway_quadratic", 217.0)}
    };
  }

  static MotionState from_odometry(const nav_msgs::msg::Odometry & message)
  {
    const auto & orientation = message.pose.pose.orientation;
    Eigen::Quaterniond q(orientation.w, orientation.x, orientation.y, orientation.z);
    const double norm = q.norm();
    if (!q.coeffs().allFinite() || !std::isfinite(norm) || norm < 1e-9) {
      throw std::invalid_argument("Invalid odometry quaternion");
    }
    const Eigen::Matrix3d enu_to_ned =
      (Eigen::Matrix3d() << 0, 1, 0, 1, 0, 0, 0, 0, -1).finished();
    const Eigen::DiagonalMatrix<double, 3> frd_to_flu(1, -1, -1);
    const Eigen::Matrix3d rotation = enu_to_ned * q.normalized().toRotationMatrix() * frd_to_flu;
    const auto & v = message.twist.twist.linear;
    const auto & omega = message.twist.twist.angular;
    return {
      -message.pose.pose.position.z,
      {std::atan2(rotation(2, 1), rotation(2, 2)),
        std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0)),
        std::atan2(rotation(1, 0), rotation(0, 0))},
      {v.x, -v.y, -v.z}, {omega.x, -omega.y, -omega.z}
    };
  }

  void on_fault(int thruster)
  {
    if (thruster < 1 || thruster > static_cast<int>(available_.size())) {
      RCLCPP_WARN(get_logger(), "Ignored invalid thruster fault index %d", thruster);
      return;
    }
    if (!available_[thruster - 1]) {
      return;
    }
    available_[thruster - 1] = false;
    try {
      allocator_ = ThrusterAllocator(reference_configuration(), available_);
      RCLCPP_WARN(get_logger(), "Thruster %d disabled. Allocation reconfigured", thruster);
    } catch (const std::invalid_argument & error) {
      lost_authority_ = true;
      RCLCPP_ERROR(get_logger(), "%s. Thruster commands disabled", error.what());
      stop();
    }
  }

  void on_odometry(const nav_msgs::msg::Odometry & message)
  {
    if (lost_authority_) {
      stop();
      return;
    }
    const rclcpp::Time stamp(message.header.stamp, RCL_ROS_TIME);
    const double dt = have_stamp_ ? (stamp - last_stamp_).seconds() : 0.02;
    if (have_stamp_ && dt == 0) {
      return;
    }
    if (dt <= 0 || dt > 0.25) {
      stop();
      return;
    }
    last_stamp_ = stamp;
    last_arrival_ = std::chrono::steady_clock::now();
    have_stamp_ = true;
    try {
      const auto allocation = controller_.step(
        from_odometry(message), reference_, allocator_, -limit_, limit_, dt);
      publish(allocation.forces, allocation.achieved, message.header.stamp);
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.what());
      stop();
    }
  }

  void stop()
  {
    controller_.reset();
    have_stamp_ = false;
    publish(ThrusterForces::Zero(), Wrench::Zero(), now());
  }

  void publish(const ThrusterForces & forces, const Wrench & wrench,
    const builtin_interfaces::msg::Time & stamp)
  {
    std_msgs::msg::Float64MultiArray command;
    command.data.assign(forces.data(), forces.data() + forces.size());
    thrust_pub_->publish(command);
    if (actuator_pub_) {
      actuator_msgs::msg::Actuators actuators;
      actuators.header.stamp = stamp;
      for (Eigen::Index channel = 0; channel < forces.size(); ++channel) {
        actuators.normalized.push_back(std::clamp(forces[channel] / actuator_full_scale_, -1.0, 1.0));
      }
      actuator_pub_->publish(actuators);
    }
    geometry_msgs::msg::WrenchStamped achieved;
    achieved.header.stamp = stamp;
    achieved.header.frame_id = "base_link_frd";
    achieved.wrench.force.x = wrench[0];
    achieved.wrench.force.y = wrench[1];
    achieved.wrench.force.z = wrench[2];
    achieved.wrench.torque.x = wrench[3];
    achieved.wrench.torque.y = wrench[4];
    achieved.wrench.torque.z = wrench[5];
    wrench_pub_->publish(achieved);
  }

  ThrusterAllocator allocator_;
  Availability available_{{true, true, true, true, true, true, true, true}};
  bool lost_authority_{false};
  StabilizationController controller_;
  MotionReference reference_;
  ThrusterForces limit_;
  double actuator_full_scale_{};
  bool have_stamp_{false};
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  std::chrono::steady_clock::time_point last_arrival_{};
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr thrust_pub_;
  rclcpp::Publisher<actuator_msgs::msg::Actuators>::SharedPtr actuator_pub_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr fault_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};

}  // namespace uuv_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uuv_control::StabilizationNode>());
  rclcpp::shutdown();
  return 0;
}
