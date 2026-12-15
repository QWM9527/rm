// Research bench only: compliant proxy for a missing slider or hinge loop constraint.
// No axial gas force, stops, contact, or calibrated material properties.
#include <algorithm>
#include <cmath>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>

namespace rm_sentry_sim {
class GimbalSoftSlider final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
    gz::sim::Model model(entity);
    parent=model.LinkByName(ecm, sdf->Get<std::string>("parent"));
    child=model.LinkByName(ecm, sdf->Get<std::string>("child"));
    p0=sdf->Get<gz::math::Vector3d>("parent_anchor");p1=sdf->Get<gz::math::Vector3d>("child_anchor");
    a0=sdf->Get<gz::math::Vector3d>("parent_axis").Normalized();a1=sdf->Get<gz::math::Vector3d>("child_axis").Normalized();
    anchorMode=sdf->Get<std::string>("mode",std::string("slider")).first=="anchor";
    stiffness=sdf->Get<double>("linear_stiffness",1200.).first;
    damping=sdf->Get<double>("linear_damping",25.).first;
    angularStiffness=sdf->Get<double>("angular_stiffness",3.).first;
    angularDamping=sdf->Get<double>("angular_damping",0.15).first;
    maxForce=sdf->Get<double>("max_force",100.).first;maxTorque=sdf->Get<double>("max_torque",3.).first;
    valid=parent!=gz::sim::kNullEntity && child!=gz::sim::kNullEntity && p0.IsFinite() && p1.IsFinite() && a0.IsFinite() && a1.IsFinite() &&
      std::isfinite(stiffness) && stiffness>=0 && std::isfinite(damping) && damping>=0 && std::isfinite(angularStiffness) && angularStiffness>=0 &&
      std::isfinite(angularDamping) && angularDamping>=0 && std::isfinite(maxForce) && maxForce>0 && std::isfinite(maxTorque) && maxTorque>0;
    if (valid) {gz::sim::Link(parent).EnableVelocityChecks(ecm);gz::sim::Link(child).EnableVelocityChecks(ecm);}
  }
  void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm) override {
    if (!valid || info.paused) return;
    gz::sim::Link body0(parent),body1(child);
    const auto pose0=gz::sim::worldPose(parent,ecm),pose1=gz::sim::worldPose(child,ecm);
    auto v0=body0.WorldLinearVelocity(ecm,p0),v1=body1.WorldLinearVelocity(ecm,p1);
    auto w0=body0.WorldAngularVelocity(ecm),w1=body1.WorldAngularVelocity(ecm);
    if (!v0||!v1||!w0||!w1) return;
    const auto axis0=pose0.Rot().RotateVector(a0),axis1=pose1.Rot().RotateVector(a1);
    const auto point0=pose0.Pos()+pose0.Rot().RotateVector(p0),point1=pose1.Pos()+pose1.Rot().RotateVector(p1);
    const auto d=point1-point0;const auto error=anchorMode ? d : d-axis0*d.Dot(axis0);
    const auto relative=*v1-*v0-w0->Cross(d);const auto transverse=anchorMode ? relative : relative-axis0*relative.Dot(axis0);
    auto force=-stiffness*error-damping*transverse;
    const auto angularRelative=*w1-*w0;const auto angularTransverse=angularRelative-axis0*angularRelative.Dot(axis0);
    auto torque=angularStiffness*axis1.Cross(axis0)-angularDamping*angularTransverse;
    if (!force.IsFinite()||!torque.IsFinite()) return;
    if(force.Length()>maxForce)force*=maxForce/force.Length();
    if(torque.Length()>maxTorque)torque*=maxTorque/torque.Length();
    body1.AddWorldWrench(ecm,force,torque,p1);body0.AddWorldWrench(ecm,-force,-torque,p0);
  }
 private:
  gz::sim::Entity parent{gz::sim::kNullEntity},child{gz::sim::kNullEntity};
  gz::math::Vector3d p0,p1,a0,a1;double stiffness{},damping{},angularStiffness{},angularDamping{},maxForce{},maxTorque{};bool valid{false},anchorMode{false};
};
}
GZ_ADD_PLUGIN(rm_sentry_sim::GimbalSoftSlider,gz::sim::System,
              rm_sentry_sim::GimbalSoftSlider::ISystemConfigure,
              rm_sentry_sim::GimbalSoftSlider::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(rm_sentry_sim::GimbalSoftSlider,"rm_sentry_sim::GimbalSoftSlider")
