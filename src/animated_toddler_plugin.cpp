#include <cmath>
#include <memory>
#include <mutex>

#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ros/ros.h>
#include <toddler_sim/ActorFrame.h>

namespace gazebo
{
class AnimatedToddlerPlugin : public SystemPlugin
{
public:
  void Load(int, char **) override
  {
  }

  void Init() override
  {
    if (!ros::isInitialized())
    {
      gzerr << "Animated toddler requires gazebo_ros.\n";
      return;
    }
    node.reset(new ros::NodeHandle());
    bool disarmed = false;
    node->getParam("/phase9a/jethexa_disarmed", disarmed);
    if (!disarmed)
    {
      gzerr << "Animated toddler requires the disarmed demonstration.\n";
      return;
    }
    subscriber = node->subscribe("/phase9a3/internal/actor_frame", 1,
                                 &AnimatedToddlerPlugin::Receive, this);
    // Factory-spawned actors in Classic 9.0 skip model-plugin loading.
    connection = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &info) { Update(info); });
    ROS_INFO("Animated toddler system driver ready");
  }

private:
  void Bind(const std::string &worldName)
  {
    auto world = physics::get_world(worldName);
    if (!world)
      return;
    actor = boost::dynamic_pointer_cast<physics::Actor>(
        world->ModelByName("phase9a3_animated_child"));
    if (!actor)
      return;
    if (!actor->SkeletonAnimations().count("toddler"))
    {
      gzerr << "Animated toddler skeleton animation failed to load.\n";
      return;
    }
    // Classic 9 inserts sphere proxies at each joint. Disable their masks so
    // neither JetHexa nor simulated sensors interact with the visual actor.
    for (const auto &link : actor->GetLinks())
      link->SetCollideMode("none");
    trajectory.reset(new physics::TrajectoryInfo());
    trajectory->type = "toddler";
    trajectory->translated = false;
    ROS_INFO("Animated toddler bound to Gazebo actor");
  }

  void Receive(const toddler_sim::ActorFrame::ConstPtr &message)
  {
    if (!std::isfinite(message->x) || !std::isfinite(message->y) ||
        !std::isfinite(message->yaw) || !std::isfinite(message->clip_time) ||
        std::abs(message->x) > 2.1 || std::abs(message->y) > 1.6 ||
        message->clip_time < 0.)
      return;
    std::lock_guard<std::mutex> lock(mutex);
    frame = *message;
    updated = true;
  }

  void Update(const common::UpdateInfo &info)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!updated)
      return;
    if (!actor)
      Bind(info.worldName);
    if (!trajectory)
      return;
    updated = false;
    if (!actor->IsActive())
    {
      // Gazebo clears the custom trajectory during a simulation reset.
      actor->SetCustomTrajectory(trajectory);
      actor->Play();
    }
    actor->SetWorldPose(ignition::math::Pose3d(frame.x, frame.y, 0., 0., 0., frame.yaw));
    actor->SetScriptTime(frame.clip_time);
  }

  physics::ActorPtr actor;
  physics::TrajectoryInfoPtr trajectory;
  std::unique_ptr<ros::NodeHandle> node;
  std::mutex mutex;
  toddler_sim::ActorFrame frame;
  bool updated = false;
  ros::Subscriber subscriber;
  event::ConnectionPtr connection;
};
GZ_REGISTER_SYSTEM_PLUGIN(AnimatedToddlerPlugin)
}  // namespace gazebo
