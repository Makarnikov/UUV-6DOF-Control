#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <sstream>
#include <stdexcept>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/int32.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>

namespace sim = gz::sim;
using Vector = gz::math::Vector3d;

class ClosedLoopPlant final : public sim::System, public sim::ISystemConfigure,
                              public sim::ISystemPreUpdate {
 public:
  void Configure(const sim::Entity &model, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &ecm, sim::EventManager &) override {
    link_ = sim::Link(sim::Model(model).LinkByName(ecm, "base_link"));
    if (!link_.Valid(ecm)) throw std::runtime_error("Missing base_link");
    link_.EnableVelocityChecks(ecm);
    limit_ = sdf->Get<double>("force_limit");
    failed_thruster_ = sdf->Get<int>("failed_thruster");
    if (const char * value = std::getenv("UUV_FAIL_THRUSTER")) {
      std::size_t parsed = 0;
      const std::string channel(value);
      failed_thruster_ = std::stoi(channel, &parsed);
      if (parsed != channel.size()) throw std::runtime_error("Invalid fault channel");
    }
    if (failed_thruster_ < 0 || failed_thruster_ > static_cast<int>(motors_.size())) {
      throw std::runtime_error("Invalid fault channel");
    }
    fault_publisher_ = transport_.Advertise<gz::msgs::Int32>("/uuv/failed_thruster");
    std::istringstream geometry(sdf->Get<std::string>("geometry"));
    for (auto &motor : motors_) {
      geometry >> motor.position >> motor.direction;
      if (!geometry) throw std::runtime_error("Invalid thruster geometry");
    }
    if (!transport_.Subscribe("/uuv/actuator_commands", &ClosedLoopPlant::Receive, this)) {
      throw std::runtime_error("Could not subscribe to actuator commands");
    }
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override {
    if (info.paused || info.dt.count() <= 0) return;
    const auto pose = sim::worldPose(link_.Entity(), ecm);
    const auto rotate = [&pose](const Vector &body) { return pose.Rot().RotateVector(body); };
    // Illustrative fully submerged, slightly negative buoyancy.
    link_.AddWorldForce(ecm, {0, 0, 103.005}, {0, 0, 0.05});
    const auto v = pose.Rot().RotateVectorReverse(link_.WorldLinearVelocity(ecm).value_or(Vector{}));
    const auto w = link_.WorldAngularVelocity(ecm).value_or(Vector{});
    link_.AddWorldWrench(ecm, rotate({-4*v.X(), -4*v.Y(), -8*v.Z()}), -0.12*w);

    std::array<double, 8> command{};
    {
      std::scoped_lock lock(mutex_);
      if (std::chrono::steady_clock::now() - last_command_ < std::chrono::milliseconds(250)) {
        command = command_;
      }
    }
    const bool fault_active = failed_thruster_ > 0 && info.simTime >= std::chrono::seconds(10);
    if (fault_active) {
      // The plant removes the force independently of the controller's response.
      command[failed_thruster_ - 1] = 0;
      if (info.simTime.count() % 100000000 == 0) {
        gz::msgs::Int32 status;
        status.set_data(failed_thruster_);
        fault_publisher_.Publish(status);
      }
    }
    for (std::size_t i = 0; i < motors_.size(); ++i) {
      link_.AddWorldForce(ecm, rotate(command[i] * limit_ * motors_[i].direction),
                          motors_[i].position);
    }
    if (info.simTime >= std::chrono::seconds(5)) {
      link_.AddWorldForce(ecm, {0, 0, -2});
    }
  }

 private:
  void Receive(const gz::msgs::Actuators &message) {
    std::scoped_lock lock(mutex_);
    command_.fill(0);
    if (message.normalized_size() != static_cast<int>(command_.size())) return;
    for (int i = 0; i < message.normalized_size(); ++i) {
      if (!std::isfinite(message.normalized(i)) || std::abs(message.normalized(i)) > 1) return;
    }
    for (int i = 0; i < message.normalized_size(); ++i) command_[i] = message.normalized(i);
    last_command_ = std::chrono::steady_clock::now();
  }

  struct Motor { Vector position, direction; };
  sim::Link link_;
  std::array<Motor, 8> motors_{};
  double limit_{};
  int failed_thruster_{0};
  std::mutex mutex_;
  std::array<double, 8> command_{};
  std::chrono::steady_clock::time_point last_command_{};
  gz::transport::Node transport_;
  gz::transport::Node::Publisher fault_publisher_;
};

GZ_ADD_PLUGIN(ClosedLoopPlant, sim::System, sim::ISystemConfigure, sim::ISystemPreUpdate)
