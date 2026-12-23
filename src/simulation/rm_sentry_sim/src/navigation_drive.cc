#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <gz/msgs/twist.pb.h>
#include <gz/msgs/clock.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace rm_sentry_sim {
class NavigationDrive final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &,
                 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
    body = gz::sim::Model(entity).LinkByName(ecm, "Chassis");
    clockPub = node.Advertise<gz::msgs::Clock>("/sim/navigation_clock");
    node.Subscribe("/world/rmul2027_assembled_physical/clock", &NavigationDrive::OnClock, this);
    node.Subscribe("/sim/cmd_vel", &NavigationDrive::OnCommand, this);
  }
  // Forward original Gazebo timestamps at 100 Hz without changing physics.
  // Always forward a backward jump so ROS nodes can reset their time caches.
  void OnClock(const gz::msgs::Clock &msg) {
    using namespace std::chrono;
    const auto now = seconds(msg.sim().sec()) + nanoseconds(msg.sim().nsec());
    if (now >= lastClock && now - lastClock < milliseconds(10)) return;
    clockPub.Publish(msg);
    lastClock = now;
  }
  void OnCommand(const gz::msgs::Twist &msg) {
    std::lock_guard<std::mutex> lock(mutex);
    const double x=msg.linear().x(), y=msg.linear().y(), w=msg.angular().z();
    valid=std::isfinite(x) && std::isfinite(y) && std::isfinite(w);
    command = valid ? std::array<double,3>{std::clamp(x,-1.0,1.0),std::clamp(y,-1.0,1.0),std::clamp(w,-2.0,2.0)} : std::array<double,3>{};
    last=std::chrono::steady_clock::now();
  }
  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || body==gz::sim::kNullEntity) return;
    std::array<double,3> c{};
    { std::lock_guard<std::mutex> lock(mutex);
      if (valid && std::chrono::steady_clock::now()-last<std::chrono::milliseconds(300)) c=command; }
    gz::sim::Link link(body);
    // Gazebo Link velocity commands are already expressed in the link frame.
    link.SetLinearVelocity(ecm, {c[0],c[1],0.0});
    link.SetAngularVelocity(ecm, {0.0,0.0,c[2]});
  }
 private:
  std::chrono::nanoseconds lastClock{-10000000};
  gz::transport::Node::Publisher clockPub;
  gz::sim::Entity body{gz::sim::kNullEntity}; gz::transport::Node node;
  std::mutex mutex; std::array<double,3> command{}; bool valid{false};
  std::chrono::steady_clock::time_point last{};
};
}
GZ_ADD_PLUGIN(rm_sentry_sim::NavigationDrive, gz::sim::System,
              rm_sentry_sim::NavigationDrive::ISystemConfigure,
              rm_sentry_sim::NavigationDrive::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(rm_sentry_sim::NavigationDrive, "rm_sentry_sim::NavigationDrive")
