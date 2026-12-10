// SPDX-License-Identifier: Apache-2.0
// Simulator instrumentation only: never inject these messages into /tf or /cmd_vel.
#include <chrono>
#include <cstdint>
#include <cstddef>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <gz/plugin/Register.hh>
#include <gz/sim/Actor.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace crip {
class ActorPosePublisher final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPostUpdate {
 public:
  void Configure(const gz::sim::Entity &,
      const std::shared_ptr<const sdf::Element> &,
      gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
    // Private context: do not install global ROS signal handlers in Gazebo.
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context_).use_global_arguments(false);
    node_ = std::make_shared<rclcpp::Node>("crip_actor_ground_truth", options);
    actors_ = node_->create_publisher<tf2_msgs::msg::TFMessage>(
        "/ground_truth/pedestrians", rclcpp::QoS(10));
    robot_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/ground_truth/robot", rclcpp::QoS(10));
    RCLCPP_INFO(node_->get_logger(), "Actor ground truth ready (10 Hz simulation-time sampling)");
  }

  void PostUpdate(const gz::sim::UpdateInfo &info,
      const gz::sim::EntityComponentManager &ecm) override {
    if (!node_ || info.paused || !context_->is_valid()) return;
    using namespace std::chrono;
    const auto now = duration_cast<nanoseconds>(info.simTime).count();
    if (now < 0) return;
    if (last_ns_ && now >= *last_ns_ && now - *last_ns_ < 100000000) return;
    if (last_ns_ && now < *last_ns_) warned_missing_ = false;
    last_ns_ = now;
    // This is the ECM sampling time, not necessarily the rendering time.
    const builtin_interfaces::msg::Time stamp = rclcpp::Time(now, RCL_ROS_TIME);
    tf2_msgs::msg::TFMessage message;
    std::size_t actor_count = 0;
    ecm.Each<gz::sim::components::Actor, gz::sim::components::Name>(
        [&](const gz::sim::Entity &entity, const gz::sim::components::Actor *,
            const gz::sim::components::Name *name) {
          ++actor_count;
          const auto pose = gz::sim::Actor(entity).WorldPose(ecm);
          // Never substitute Actor::Pose() or a scripted waypoint for missing data.
          if (!pose || !pose->IsFinite()) return true;
          geometry_msgs::msg::TransformStamped tf;
          tf.header.stamp = stamp;
          tf.header.frame_id = "world";
          tf.child_frame_id = name->Data();
          tf.transform.translation.x = pose->Pos().X();
          tf.transform.translation.y = pose->Pos().Y();
          tf.transform.translation.z = pose->Pos().Z();
          tf.transform.rotation.x = pose->Rot().X();
          tf.transform.rotation.y = pose->Rot().Y();
          tf.transform.rotation.z = pose->Rot().Z();
          tf.transform.rotation.w = pose->Rot().W();
          message.transforms.push_back(tf);
          return true;
        });
    if (actor_count && message.transforms.empty() && !warned_missing_) {
      RCLCPP_WARN(node_->get_logger(), "Actor exists but animated WorldPose is unavailable; waiting for rendering system");
      warned_missing_ = true;
    }
    if (!message.transforms.empty()) actors_->publish(message);
    ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
        [&](const gz::sim::Entity &entity, const gz::sim::components::Model *,
            const gz::sim::components::Name *name) {
          if (name->Data() != "crip_robot") return true;
          const auto pose = gz::sim::worldPose(entity, ecm);
          if (!pose.IsFinite()) return true;
          geometry_msgs::msg::PoseStamped p;
          p.header.stamp = stamp;
          p.header.frame_id = "world";
          p.pose.position.x = pose.Pos().X();
          p.pose.position.y = pose.Pos().Y();
          p.pose.position.z = pose.Pos().Z();
          p.pose.orientation.x = pose.Rot().X();
          p.pose.orientation.y = pose.Rot().Y();
          p.pose.orientation.z = pose.Rot().Z();
          p.pose.orientation.w = pose.Rot().W();
          robot_->publish(p);
          return false;
        });
  }
 private:
  std::shared_ptr<rclcpp::Context> context_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr actors_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr robot_;
  std::optional<int64_t> last_ns_;
  bool warned_missing_{false};
};
}  // namespace crip
GZ_ADD_PLUGIN(crip::ActorPosePublisher, gz::sim::System,
    gz::sim::ISystemConfigure, gz::sim::ISystemPostUpdate)
