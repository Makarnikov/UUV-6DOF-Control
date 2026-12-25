#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>

namespace sim = gz::sim;
using Vec = gz::math::Vector3d;

class ThrustDemo final : public sim::System, public sim::ISystemConfigure,
                         public sim::ISystemPreUpdate {
  struct Thruster {
    Vec position, direction;
    std::array<double, 4> commands;
  };
  std::array<Thruster, 8> motors{};
  sim::Link link;

 public:
  void Configure(const sim::Entity &model, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &ecm, sim::EventManager &) override {
    link = sim::Link(sim::Model(model).LinkByName(ecm, "base_link"));
    if (!link.Valid(ecm)) throw std::runtime_error("Missing base_link");
    std::istringstream rows(sdf->Get<std::string>("allocation"));
    for (auto &motor : motors) {
      rows >> motor.position >> motor.direction;
      for (double &force : motor.commands) rows >> force;
      if (!rows) throw std::runtime_error("Invalid allocation table");
    }
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override {
    if (info.paused || info.dt.count() <= 0) return;
    const double t = std::chrono::duration<double>(info.simTime).count();
    const double dt = std::chrono::duration<double>(info.dt).count();
    const auto pose = sim::worldPose(link.Entity(), ecm);
    // One four-second cosine cycle per axis. Midpoint sampling cancels net impulse.
    const double mid = t - dt/2;
    const int phase = static_cast<int>(mid / 4) % 4;
    const double scale = std::cos(1.5707963267948966 * mid);
    if (info.simTime.count() % 2000000000LL == 0)
      std::cout << "UUV_SAMPLE " << t << " " << pose.Pos() << " "
                << pose.Rot().Euler() << std::endl;
    for (const auto &motor : motors) {
      const auto force = motor.direction * (scale * motor.commands[phase]);
      link.AddWorldForce(ecm, pose.Rot().RotateVector(force), motor.position);
    }
  }
};
GZ_ADD_PLUGIN(ThrustDemo, sim::System, sim::ISystemConfigure, sim::ISystemPreUpdate)
