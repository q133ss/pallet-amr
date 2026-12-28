#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

namespace warehouse
{

class LoadLatch final : public gz::sim::System,
  public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity & robot, const std::shared_ptr<const sdf::Element> &,
    gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    robot_ = robot;
    state_ = transport_.Advertise<gz::msgs::StringMsg>("/warehouse/latch/state");
    transport_.Subscribe("/warehouse/latch/command", &LoadLatch::receive, this);
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (info.paused) {
      return;
    }

    std::string command;
    {
      std::lock_guard<std::mutex> guard(mutex_);
      command.swap(pending_);
    }
    if (command.empty()) {
      return;
    }

    if (command == "release") {
      if (joint_ != gz::sim::kNullEntity) {
        ecm.RequestRemoveEntity(joint_);
        joint_ = gz::sim::kNullEntity;
      }
      report("released");
      return;
    }
    if (joint_ != gz::sim::kNullEntity || command.size() != 1 ||
      command.front() < '1' || command.front() > '3')
    {
      report("rejected");
      return;
    }

    const auto cart = ecm.EntityByComponents(
      gz::sim::components::Model(), gz::sim::components::Name("cart_" + command));
    const auto lift = gz::sim::Model(robot_).LinkByName(ecm, "lift");
    if (cart == gz::sim::kNullEntity || lift == gz::sim::kNullEntity) {
      report("unavailable");
      return;
    }
    const auto deck = gz::sim::Model(cart).LinkByName(ecm, "deck");
    if (deck == gz::sim::kNullEntity) {
      report("unavailable");
      return;
    }

    // Validate the physical coupling independently of camera and odometry estimates.
    const auto relative = gz::sim::worldPose(lift, ecm).Inverse() * gz::sim::worldPose(deck, ecm);
    if (std::abs(relative.Pos().Y()) > 0.095 ||
      relative.Pos().Z() < -0.410 || relative.Pos().Z() > -0.332 ||
      std::abs(relative.Rot().Yaw()) > 0.11)
    {
      report("misaligned (lift-to-carrier offset " + std::to_string(relative.Pos().X()) +
        ", " + std::to_string(relative.Pos().Y()) + ", " + std::to_string(relative.Pos().Z()) +
        "; yaw " + std::to_string(relative.Rot().Yaw()) + ")");
      return;
    }
    if (relative.Pos().X() > 0.145 || relative.Pos().X() < -0.145) {
      report(relative.Pos().X() > 0 ? "short" : "deep");
      return;
    }
    joint_ = ecm.CreateEntity();
    ecm.CreateComponent(joint_, gz::sim::components::DetachableJoint({lift, deck, "fixed"}));
    report("locked:" + command + ":" + std::to_string(relative.Pos().X()) + ":" +
      std::to_string(relative.Pos().Y()) + ":" + std::to_string(relative.Rot().Yaw()));
  }

private:
  void receive(const gz::msgs::StringMsg & message)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    pending_ = message.data();
  }

  void report(const std::string & value)
  {
    gz::msgs::StringMsg message;
    message.set_data(value);
    state_.Publish(message);
  }

  gz::sim::Entity robot_{gz::sim::kNullEntity};
  gz::sim::Entity joint_{gz::sim::kNullEntity};
  std::mutex mutex_;
  std::string pending_;
  gz::transport::Node transport_;
  gz::transport::Node::Publisher state_;
};

}  // namespace warehouse

GZ_ADD_PLUGIN(warehouse::LoadLatch, gz::sim::System,
  gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
