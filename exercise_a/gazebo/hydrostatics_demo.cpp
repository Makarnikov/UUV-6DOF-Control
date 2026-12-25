#include <chrono>
#include <iomanip>
#include <iostream>

#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>

namespace sim = gz::sim;

class HydrostaticsDemo final : public sim::System, public sim::ISystemConfigure,
                                public sim::ISystemPreUpdate {
 public:
  void Configure(const sim::Entity &model, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &ecm, sim::EventManager &) override {
    link_ = sim::Link(sim::Model(model).LinkByName(ecm, "base_link"));
    buoyancy_ = sdf->Get<double>("buoyancy");
    roll_damping_ = sdf->Get<double>("roll_damping");
    link_.EnableVelocityChecks(ecm);
    name_ = sim::Model(model).Name(ecm);
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override {
    if (info.paused || info.dt.count() <= 0 || !link_.Valid(ecm)) return;
    const auto pose = sim::worldPose(link_.Entity(), ecm);
    // Gazebo uses FLU. The center of buoyancy is 0.05 m above the center of mass.
    link_.AddWorldForce(ecm, {0, 0, buoyancy_}, {0, 0, 0.05});
    const auto angular_velocity = link_.WorldAngularVelocity(ecm);
    if (angular_velocity && roll_damping_ > 0) {
      const auto body_x = pose.Rot().RotateVector({1, 0, 0});
      const double roll_rate = angular_velocity->Dot(body_x);
      link_.AddWorldWrench(ecm, {}, body_x * (-roll_damping_ * roll_rate));
    }
    const auto time_ns = info.simTime.count();
    if (time_ns == 22000000 || time_ns == 4002000000LL) {
      std::cout << std::setprecision(12) << "HYDRO_SAMPLE " << name_ << " " << time_ns << " " << pose.Pos().Z()
                << " " << pose.Rot().Roll() << std::endl;
    }
  }

 private:
  sim::Link link_;
  double buoyancy_{};
  double roll_damping_{};
  std::string name_;
};

GZ_ADD_PLUGIN(HydrostaticsDemo, sim::System, sim::ISystemConfigure, sim::ISystemPreUpdate)
