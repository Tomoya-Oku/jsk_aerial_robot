// gzclient system plugin that applies the third-person camera pose from tps_camera.
// gzclient's own ~/user_camera/joy_pose handler moves the camera from the transport
// thread while the GUI thread renders, which crashes gzclient. This plugin receives the
// pose over ROS and sets it in the PreRender event, i.e. in the rendering thread.
#include <memory>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/rendering/RenderingIface.hh>
#include <gazebo/rendering/Scene.hh>
#include <gazebo/rendering/UserCamera.hh>
#include <geometry_msgs/PoseStamped.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>

namespace gazebo
{
class TpsView : public SystemPlugin
{
public:
  ~TpsView() override
  {
    update_.reset();
    sub_.shutdown();
  }

  void Load(int argc, char** argv) override
  {
    argc_ = argc;
    argv_ = argv;
  }

  void Init() override
  {
    update_ = event::Events::ConnectPreRender(std::bind(&TpsView::update, this));
  }

private:
  void connect()
  {
    // gazebo_ros_api_plugin normally initialises ROS in gzclient; plugins load in
    // command-line order, so wait for the first frame before relying on it.
    if (!ros::isInitialized())
      ros::init(argc_, argv_, "gazebo_gui", ros::init_options::NoSigintHandler);
    ros::NodeHandle pnh("~");
    pnh.setCallbackQueue(&queue_);
    const std::string topic = pnh.param<std::string>("tps_camera_topic", "tps_camera/pose");
    sub_ = pnh.subscribe(topic, 1, &TpsView::poseCallback, this);
    ROS_INFO_STREAM("tps_view: following " << sub_.getTopic());
  }

  void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
  {
    pose_ = msg;
  }

  void update()
  {
    if (!sub_)
      connect();
    // Callbacks run here, in the rendering thread, so the camera is never moved concurrently.
    queue_.callAvailable();
    if (!pose_)
      return;
    const rendering::ScenePtr scene = rendering::get_scene();
    const rendering::UserCameraPtr camera = scene ? scene->GetUserCamera(0) : nullptr;
    if (!camera)
      return;
    const auto& p = pose_->pose.position;
    const auto& q = pose_->pose.orientation;
    camera->SetWorldPose(ignition::math::Pose3d(p.x, p.y, p.z, q.w, q.x, q.y, q.z));
    pose_.reset();  // apply each pose once so the camera stays free when tps_camera stops
  }

  int argc_{0};
  char** argv_{nullptr};
  event::ConnectionPtr update_;
  ros::CallbackQueue queue_;
  ros::Subscriber sub_;
  geometry_msgs::PoseStamped::ConstPtr pose_;
};

GZ_REGISTER_SYSTEM_PLUGIN(TpsView)
}  // namespace gazebo
