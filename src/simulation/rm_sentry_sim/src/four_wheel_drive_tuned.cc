#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace rm_sentry_sim {
class FourWheelDriveTuned final : public gz::sim::System,
  public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
    torqueLimit=sdf->Get<double>("max_wheel_torque",3.).first;
    gain=sdf->Get<double>("velocity_gain",2.).first;
    if (!std::isfinite(torqueLimit) || torqueLimit<=0. || torqueLimit>10. || !std::isfinite(gain) || gain<=0. || gain>10.) {
      torqueLimit=3.; gain=2.;
    }
    gz::sim::Model model(entity);
    for (std::size_t i = 0; i < joints.size(); ++i) {
      joints[i] = model.JointByName(ecm, "W" + std::to_string(i + 1) + "_Wheel");
      if (joints[i] != gz::sim::kNullEntity) gz::sim::Joint(joints[i]).EnableVelocityCheck(ecm);
    }
    node.Subscribe("/sim/cmd_vel", &FourWheelDriveTuned::OnCommand, this);
  }
  void OnCommand(const gz::msgs::Twist &msg) {
    const double x = msg.linear().x(), y = msg.linear().y(), w = msg.angular().z();
    std::lock_guard<std::mutex> lock(mutex);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(w)) {
      command = {0., 0., 0.}; valid = false; return;
    }
    command = {x, y, w}; lastCommand = std::chrono::steady_clock::now(); valid = true;
  }
  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    std::array<double, 3> cmd{};
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (valid && std::chrono::steady_clock::now() - lastCommand < std::chrono::milliseconds(300)) cmd = command;
    }
    // Source's calibrated ordering and body-frame inverse kinematics; all velocities are at the wheel output shaft.
    constexpr double matrix[4][3] = {{-10.870064842879325, 10.870064842879325, -4.778298276336207},
      {10.870064842879325, -10.870064842879325, -4.778298276336199},
      {-10.870064842879325, -10.870064842879325, -4.778298276336193},
      {10.870064842879325, 10.870064842879325, -4.778298276336207}};
    std::array<double, 4> target{}; double peak = 35.0;
    for (std::size_t i=0; i<4; ++i) {
      for (std::size_t j=0; j<3; ++j) target[i] += matrix[i][j] * cmd[j];
      if (!std::isfinite(target[i])) { target.fill(0.0); break; }
      peak = std::max(peak, std::abs(target[i]));
    }
    double scale = 35.0 / peak;
    for (std::size_t i=0; i<4; ++i) {
      if (joints[i] == gz::sim::kNullEntity) continue;
      gz::sim::Joint joint(joints[i]); auto velocity = joint.Velocity(ecm);
      if (!velocity || velocity->empty() || !std::isfinite((*velocity)[0])) continue;
      const double torque = std::clamp(gain * (target[i] * scale - (*velocity)[0]), -torqueLimit, torqueLimit);
      joint.SetForce(ecm, {torque});
    }
  }
 private:
  double torqueLimit{3.}, gain{2.};
  gz::transport::Node node; std::mutex mutex; std::array<gz::sim::Entity,4> joints{};
  std::array<double,3> command{}; std::chrono::steady_clock::time_point lastCommand{}; bool valid{false};
};
}
GZ_ADD_PLUGIN(rm_sentry_sim::FourWheelDriveTuned, gz::sim::System,
              rm_sentry_sim::FourWheelDriveTuned::ISystemConfigure,
              rm_sentry_sim::FourWheelDriveTuned::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(rm_sentry_sim::FourWheelDriveTuned, "rm_sentry_sim::FourWheelDriveTuned")
