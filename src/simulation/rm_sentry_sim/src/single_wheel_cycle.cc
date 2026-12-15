#include <algorithm>
#include <chrono>
#include <iostream>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>

namespace rm_sentry_sim {
class SingleWheelCycle final : public gz::sim::System,
  public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
                 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
    gz::sim::Model model(entity);
    fixture = model.JointByName(ecm, "FixtureLift");
    wheel = model.JointByName(ecm, "W1_Wheel");
    chassis = model.LinkByName(ecm, "Chassis");
    roller = model.JointByName(ecm, "W1_RollerJoint_01");
    if (roller != gz::sim::kNullEntity) {
      gz::sim::Joint(roller).EnablePositionCheck(ecm);
      gz::sim::Joint(roller).EnableVelocityCheck(ecm);
    }
    suspensionEntity = model.JointByName(ecm, "W1_Suspension");
    if (suspensionEntity != gz::sim::kNullEntity) gz::sim::Joint(suspensionEntity).EnablePositionCheck(ecm);
    if (fixture != gz::sim::kNullEntity) {
      gz::sim::Joint(fixture).EnablePositionCheck(ecm);
      gz::sim::Joint(fixture).EnableVelocityCheck(ecm);
    }
    if (wheel != gz::sim::kNullEntity)
      gz::sim::Joint(wheel).EnableVelocityCheck(ecm);
  }

  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || fixture == gz::sim::kNullEntity || wheel == gz::sim::kNullEntity || chassis == gz::sim::kNullEntity)
      return;
    if (!started || info.simTime < start) { start = info.simTime; started = true; lastSecond = -1; nextRollerSample = 0; }
    const double t = std::chrono::duration<double>(info.simTime - start).count();
    gz::sim::Joint fixtureJoint(fixture), wheelJoint(wheel);
    const auto pos = fixtureJoint.Position(ecm), vel = fixtureJoint.Velocity(ecm), wheelVel = wheelJoint.Velocity(ecm);
    if (!pos || pos->empty() || !vel || vel->empty() || !wheelVel || wheelVel->empty()) return;
    // The lift actuator is active only from 6 to 14 seconds; otherwise it is free.
    const bool lifted = t >= 6.0 && t < 14.0;
    const double liftForce = lifted ? std::clamp(20000.0 * (0.05 - (*pos)[0]) - 200.0 * (*vel)[0], -2000.0, 2000.0) : 0.0;
    fixtureJoint.SetForce(ecm, {liftForce});
    int second = static_cast<int>(t);
    if (second != lastSecond && second <= 16) {
      lastSecond = second;
      const auto suspension = gz::sim::Joint(suspensionEntity).Position(ecm);
      std::cout << "cycle t=" << second << " fixture=" << (*pos)[0]
                << " wheel_velocity=" << (*wheelVel)[0]
                << " suspension=" << (suspension && !suspension->empty() ? (*suspension)[0] : 0.0) << std::endl;
    }
    double target = (t >= 7.0 && t < 10.0) ? 3.0 : ((t >= 10.0 && t < 13.0) ? -3.0 : 0.0);
    wheelJoint.SetForce(ecm, {std::clamp(target - (*wheelVel)[0], -0.3, 0.3)});
    if (roller != gz::sim::kNullEntity) {
      double rollerTorque = (t >= 9.2 && t < 9.3) ? 1e-5 : ((t >= 9.6 && t < 9.7) ? -1e-5 : 0.0);
      gz::sim::Joint rollerJoint(roller);
      rollerJoint.SetForce(ecm, {rollerTorque});
      constexpr double samples[] = {9.19, 9.30, 9.60, 9.70, 10.00};
      if (nextRollerSample < 5 && t >= samples[nextRollerSample]) {
        auto p = rollerJoint.Position(ecm), v = rollerJoint.Velocity(ecm);
        if (p && !p->empty() && v && !v->empty()) {
          std::cout << "roller t=" << t << " position=" << (*p)[0]
                    << " velocity=" << (*v)[0] << std::endl;
          ++nextRollerSample;
        }
      }
    }
    if (t >= 2.0 && t < 4.0)
      gz::sim::Link(chassis).AddWorldWrench(ecm, {0.0, 0.0, -20.0}, {0.0, 0.0, 0.0});
  }
 private:
  gz::sim::Entity fixture{gz::sim::kNullEntity}, wheel{gz::sim::kNullEntity}, chassis{gz::sim::kNullEntity};
  std::chrono::steady_clock::duration start{};
  gz::sim::Entity suspensionEntity{gz::sim::kNullEntity}, roller{gz::sim::kNullEntity};
  int lastSecond{-1};
  unsigned int nextRollerSample{0};
  bool started{false};
};
}
GZ_ADD_PLUGIN(rm_sentry_sim::SingleWheelCycle, gz::sim::System,
              rm_sentry_sim::SingleWheelCycle::ISystemConfigure,
              rm_sentry_sim::SingleWheelCycle::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(rm_sentry_sim::SingleWheelCycle, "rm_sentry_sim::SingleWheelCycle")
