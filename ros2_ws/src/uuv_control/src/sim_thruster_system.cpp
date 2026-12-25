#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <string>

#include <actuator_msgs/msg/actuators.hpp>
#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace uuv_control
{

class SimThrusterSystem final : public hardware_interface::SystemInterface
{
  using CallbackReturn = hardware_interface::CallbackReturn;
  using Return = hardware_interface::return_type;
  using Steady = std::chrono::steady_clock;

public:
  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS ||
      params.hardware_info.joints.size() != names_.size())
    {
      return CallbackReturn::ERROR;
    }
    for (std::size_t channel = 0; channel < names_.size(); ++channel) {
      const auto & joint = params.hardware_info.joints[channel];
      if (joint.name != "thruster_" + std::to_string(channel + 1) ||
        joint.command_interfaces.size() != 1 || joint.command_interfaces[0].name != "effort")
      {
        return CallbackReturn::ERROR;
      }
      names_[channel] = joint.name + "/effort";
    }
    try {
      const auto & value = params.hardware_info.hardware_parameters.at("actuator_full_scale");
      std::size_t parsed = 0;
      full_scale_ = std::stod(value, &parsed);
      if (parsed != value.size() || !std::isfinite(full_scale_) || full_scale_ <= 0) {
        return CallbackReturn::ERROR;
      }
    } catch (const std::exception &) {
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    auto node = get_node();
    if (!node) {
      return CallbackReturn::ERROR;
    }
    publisher_ = node->create_publisher<actuator_msgs::msg::Actuators>("/uuv/actuator_commands", 1);
    request_subscriber_ = node->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/uuv/thruster_forces", 1, [this](const std_msgs::msg::Float64MultiArray & message) {
        if (message.data.size() == names_.size() &&
          std::all_of(message.data.begin(), message.data.end(),
          [](double value) {return std::isfinite(value);}))
        {
          last_request_.store(Steady::now().time_since_epoch().count());
        } else {
          last_request_.store(0);
        }
      });
    return CallbackReturn::SUCCESS;
  }

  Return perform_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override
  {
    for (std::size_t channel = 0; channel < names_.size(); ++channel) {
      if (std::find(stop.begin(), stop.end(), names_[channel]) != stop.end()) {
        claimed_[channel] = false;
      }
      if (std::find(start.begin(), start.end(), names_[channel]) != start.end()) {
        set_command(names_[channel], 0.0);
        claimed_[channel] = true;
      }
    }
    return Return::OK;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    last_request_.store(0);
    publish(get_clock()->now(), false);
    return CallbackReturn::SUCCESS;
  }

  Return read(const rclcpp::Time &, const rclcpp::Duration &) override {return Return::OK;}

  Return write(const rclcpp::Time & time, const rclcpp::Duration &) override
  {
    const auto last = Steady::time_point(Steady::duration(last_request_.load()));
    const bool fresh = last != Steady::time_point{} &&
      Steady::now() - last < std::chrono::milliseconds(250);
    publish(time, fresh);
    return Return::OK;
  }

private:
  void publish(const rclcpp::Time & time, bool enabled)
  {
    actuator_msgs::msg::Actuators message;
    message.header.stamp = time;
    message.normalized.resize(names_.size(), 0.0);
    for (std::size_t channel = 0; channel < names_.size(); ++channel) {
      if (enabled && claimed_[channel]) {
        const double command = get_command<double>(names_[channel]);
        if (std::isfinite(command)) {
          message.normalized[channel] = std::clamp(command / full_scale_, -1.0, 1.0);
        }
      }
    }
    publisher_->publish(message);
  }

  std::array<std::string, 8> names_;
  std::array<bool, 8> claimed_{};
  double full_scale_{};
  std::atomic<Steady::duration::rep> last_request_{0};
  rclcpp::Publisher<actuator_msgs::msg::Actuators>::SharedPtr publisher_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr request_subscriber_;
};

}  // namespace uuv_control

PLUGINLIB_EXPORT_CLASS(uuv_control::SimThrusterSystem, hardware_interface::SystemInterface)
