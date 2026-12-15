#include <mutex>
#include <unordered_map>
#include <gz/msgs/pose_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/transport/Node.hh>

namespace rm_sentry_sim {
class GimbalVisual final : public gz::sim::System, public gz::sim::ISystemConfigure,
                            public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
    node.Subscribe("/sim/gimbal_visual_poses", &GimbalVisual::Receive, this);
  }
  void Receive(const gz::msgs::Pose_V &message) {
    std::lock_guard<std::mutex> lock(mutex);
    poses.clear();
    for (const auto &p : message.pose()) {
      const auto &v=p.position(); const auto &q=p.orientation();
      poses.emplace(p.name(), gz::math::Pose3d(v.x(),v.y(),v.z(),q.w(),q.x(),q.y(),q.z()));
    }
  }
  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm) override {
    std::lock_guard<std::mutex> lock(mutex);
    if (poses.empty()) return;
    ecm.Each<gz::sim::components::Visual, gz::sim::components::Name, gz::sim::components::Pose>(
      [&](const gz::sim::Entity &entity, const auto *, const auto *name, const auto *) {
        auto it=poses.find(name->Data());
        if (it != poses.end() && name->Data().rfind("animated_gimbal_",0)==0) {
          const bool changed = ecm.Component<gz::sim::components::Pose>(entity)->SetData(
              it->second, [](const auto &a,const auto &b){return a==b;});
          if (changed) ecm.SetChanged(entity, gz::sim::components::Pose::typeId,
                                      gz::sim::ComponentState::OneTimeChange);
        }
        return true;
      });
  }
 private:
  gz::transport::Node node; std::mutex mutex;
  std::unordered_map<std::string,gz::math::Pose3d> poses;
};
}
GZ_ADD_PLUGIN(rm_sentry_sim::GimbalVisual, gz::sim::System,
              rm_sentry_sim::GimbalVisual::ISystemConfigure,
              rm_sentry_sim::GimbalVisual::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(rm_sentry_sim::GimbalVisual, "rm_sentry_sim::GimbalVisual")
