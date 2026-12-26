// gzclient system plugin for the third-person camera and optional hoop views.
// gzclient's own ~/user_camera/joy_pose handler moves the camera from the transport
// thread while the GUI thread renders, which crashes gzclient. This plugin receives the
// pose over ROS and sets it in the PreRender event, i.e. in the rendering thread.
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/rendering/RenderingIface.hh>
#include <gazebo/rendering/Scene.hh>
#include <gazebo/rendering/UserCamera.hh>
#include <gazebo/rendering/Visual.hh>
#include <gazebo/rendering/ogre_gazebo.h>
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
    multi_view_ = pnh.param("multi_view", false);
    robot_ = pnh.param<std::string>("robot_ns", "dragon");
    if (pnh.param("tps_mode", true))
    {
      const std::string topic = pnh.param<std::string>("tps_camera_topic", "tps_camera/pose");
      sub_ = pnh.subscribe(topic, 1, &TpsView::poseCallback, this);
      ROS_INFO_STREAM("tps_view: following " << sub_.getTopic());
    }
    connected_ = true;
  }

  void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
  {
    pose_ = msg;
  }

  using Vector = ignition::math::Vector3d;

  // OGRE owns the cameras and viewports. Look them up on the active target so
  // reopening a world cannot leave us with pointers into the previous scene.
  void inset(Ogre::Viewport* main, int index, const Vector& focus, const Vector& direction,
             const Vector& up, double span)
  {
    auto* target = main->getTarget();
    const int order = main->getZOrder() + index;
    if (!target->hasViewportWithZOrder(order))
    {
      auto* manager = main->getCamera()->getSceneManager();
      const std::string name = "draco_view_" + std::to_string(index);
      auto* cam = manager->hasCamera(name) ? manager->getCamera(name) : manager->createCamera(name);
      cam->setProjectionType(Ogre::PT_ORTHOGRAPHIC);
      auto* view = target->addViewport(cam, order, 0.67, index == 1 ? 0. : 0.502, 0.33, 0.498);
      view->setOverlaysEnabled(false);
      view->setShadowsEnabled(false);
      // Hide the world axes and grid so they cannot be mistaken for a hoop edge.
      view->setVisibilityMask(main->getVisibilityMask() & ~GZ_VISIBILITY_GUI);
      view->setBackgroundColour(main->getBackgroundColour());
    }
    auto* view = target->getViewportByZOrder(order);
    auto* cam = view->getCamera();
    const double aspect = static_cast<double>(view->getActualWidth()) / std::max(1, view->getActualHeight());
    if (aspect <= 0.)
      return;
    // Restrict depth as well as width to keep distant hoops out of the projection.
    const double distance = span + 1.;
    cam->setNearClipDistance(distance - span / 2.);
    cam->setFarClipDistance(distance + span / 2.);
    cam->setOrthoWindow(span * std::max(1., aspect), span * std::max(1., 1. / aspect));
    cam->setFixedYawAxis(true, Ogre::Vector3(up.X(), up.Y(), up.Z()));
    const Vector eye = focus - direction * distance;
    cam->setPosition(eye.X(), eye.Y(), eye.Z());
    cam->lookAt(focus.X(), focus.Y(), focus.Z());
  }

  void drawViews(const rendering::ScenePtr& scene, const rendering::UserCameraPtr& camera)
  {
    auto* main = camera->OgreViewport();
    if (!main || !main->getTarget() || !main->getCamera() || !main->getActualWidth() || !main->getActualHeight())
      return;
    if (main->getWidth() > 0.99)
      main->setDimensions(0., 0., 0.668, 1.);
    main->getCamera()->setAspectRatio(static_cast<double>(main->getActualWidth()) / main->getActualHeight());

    // Link 3 starts at the middle joint of the four-link DRAGON.
    auto visual = scene->GetVisual(robot_ + "::link3");
    if (!visual)
      visual = scene->GetVisual(robot_);
    const Vector center = visual ? visual->WorldPose().Pos() : Vector::Zero;
    // Read the hoop poses from the rendered world. Hysteresis prevents
    // flicker at the boundary between two hoops. Other worlds use fixed axes.
    Vector hoop = center, normal = Vector::UnitY;
    double best = std::numeric_limits<double>::infinity();
    int nearest = 0;
    for (int i = 1; i <= 4; ++i)
    {
      const auto ring = scene->GetVisual("hoop" + std::to_string(i));
      if (!ring)
        continue;
      const auto pose = ring->WorldPose();
      const double distance = center.Distance(pose.Pos()) - (i == hoop_index_ ? 0.15 : 0.);
      if (distance >= best)
        continue;
      best = distance;
      nearest = i;
      hoop = pose.Pos();
      normal = pose.Rot().RotateVector(Vector::UnitZ);
    }
    hoop_index_ = nearest;
    if (!sub_)
    {
      const Vector eye = center + Vector(2., -3., 2.);
      const Vector look = center + (hoop - center) * 0.25 - eye;
      camera->SetWorldPose(ignition::math::Pose3d(eye, ignition::math::Quaterniond(
          0., -std::atan2(look.Z(), std::hypot(look.X(), look.Y())), std::atan2(look.Y(), look.X()))));
    }
    if (normal.Z() > 0.001)
      normal = -normal;
    const Vector up = std::abs(normal.Z()) > 0.99 ? Vector::UnitY : Vector::UnitZ;
    const Vector side = normal.Cross(up).Normalized();
    const Vector focus = (center + hoop) * 0.5;
    const double span = 2.4 + center.Distance(hoop);
    inset(main, 1, focus, normal, up, span);
    inset(main, 2, focus, side, Vector::UnitZ, span);
  }

  void update()
  {
    if (!connected_)
      connect();
    // Callbacks run here, in the rendering thread, so the camera is never moved concurrently.
    queue_.callAvailable();
    if (!multi_view_ && !pose_)
      return;
    const rendering::ScenePtr scene = rendering::get_scene();
    const rendering::UserCameraPtr camera = scene ? scene->GetUserCamera(0) : nullptr;
    if (!camera)
      return;
    if (multi_view_)
      drawViews(scene, camera);
    if (!pose_)
      return;
    const auto& p = pose_->pose.position;
    const auto& q = pose_->pose.orientation;
    camera->SetWorldPose(ignition::math::Pose3d(p.x, p.y, p.z, q.w, q.x, q.y, q.z));
    pose_.reset();  // apply each pose once so the camera stays free when tps_camera stops
  }

  int argc_{0};
  bool connected_{false}, multi_view_{false};
  int hoop_index_{0};
  std::string robot_;
  char** argv_{nullptr};
  event::ConnectionPtr update_;
  ros::CallbackQueue queue_;
  ros::Subscriber sub_;
  geometry_msgs::PoseStamped::ConstPtr pose_;
};

GZ_REGISTER_SYSTEM_PLUGIN(TpsView)
}  // namespace gazebo
