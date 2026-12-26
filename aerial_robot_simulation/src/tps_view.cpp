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

  // Each inset needs its own projection of the positive world axes. Keep the
  // widget in screen space so zooming out to the next hoop cannot shrink it.
  static constexpr unsigned int axis_masks[] = {0x20000000u, 0x40000000u};
  struct AxisView
  {
    Vector direction;
    int width = 0, height = 0;
  } axes_[2];

  void drawAxes(Ogre::Viewport* view, int index, const Vector& direction, const Vector& up)
  {
    auto* manager = view->getCamera()->getSceneManager();
    const std::string name = "draco_axes_" + std::to_string(index);
    const int width = view->getActualWidth(), height = view->getActualHeight();
    if (!width || !height)
      return;
    auto& last = axes_[index - 1];
    const bool exists = manager->hasManualObject(name);
    if (exists && last.width == width && last.height == height && last.direction == direction)
      return;
    last = {direction, width, height};
    auto* axes = exists ? manager->getManualObject(name) : manager->createManualObject(name);
    const std::string material = "draco_axis_colors";
    auto& materials = Ogre::MaterialManager::getSingleton();
    if (!materials.resourceExists(material))
    {
      auto mat = materials.create(material, Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);
      mat->setLightingEnabled(false);
      mat->getTechnique(0)->getPass(0)->setVertexColourTracking(Ogre::TVC_DIFFUSE);
      mat->setSceneBlending(Ogre::SBT_TRANSPARENT_ALPHA);
      mat->setDepthCheckEnabled(false);
      mat->setDepthWriteEnabled(false);
      mat->setCullingMode(Ogre::CULL_NONE);
    }
    if (!exists)
    {
      axes->setVisibilityFlags(axis_masks[index - 1]);
      axes->setUseIdentityProjection(true);
      axes->setUseIdentityView(true);
      axes->setCastShadows(false);
      axes->setRenderQueueGroup(Ogre::RENDER_QUEUE_9);
      manager->getRootSceneNode()->attachObject(axes);
    }
    axes->clear();
    axes->begin(material, Ogre::RenderOperation::OT_TRIANGLE_LIST);
    using Point = Ogre::Vector2;
    using Color = Ogre::ColourValue;
    const float scale = std::min(1.f, std::min(width, height) / 220.f);
    Color color(0.04, 0.07, 0.12, 0.72);
    auto triangle = [&](Point a, Point b, Point c) {
      for (const auto& p : {a, b, c})
      {
        axes->position(2 * scale * (p.x + 54) / width - 1, 2 * scale * (p.y + 31) / height - 1, 0);
        axes->colour(color);
      }
    };
    auto line = [&](Point a, Point b, float thickness = 2.5f) {
      const Point offset = (b - a).normalisedCopy().perpendicular() * (thickness / 2);
      triangle(a - offset, b - offset, b + offset);
      triangle(a - offset, b + offset, a + offset);
    };
    line({-49, 12}, {49, 12}, 74);
    const Vector right = direction.Cross(up).Normalized();
    const Vector vertical = right.Cross(direction);
    Point projected[3];
    for (int i = 0; i < 3; ++i)
      projected[i] = Point(right[i], vertical[i]);
    // A circled dot points towards the viewer, a circled cross away. Also
    // show depth on oblique axes whose projections can otherwise coincide.
    auto depth = [&](Point center, bool towards) {
      Point previous(6, 0);
      for (int j = 1; j <= 20; ++j)
      {
        const double angle = j * 2 * M_PI / 20;
        const Point next(6 * std::cos(angle), 6 * std::sin(angle));
        line(center + previous, center + next, 1.6f);
        if (towards)
          triangle(center, center + previous / 3, center + next / 3);
        previous = next;
      }
      if (!towards)
      {
        line(center + Point(-3, -3), center + Point(3, 3), 1.8f);
        line(center + Point(-3, 3), center + Point(3, -3), 1.8f);
      }
    };
    const Color colors[] = {Color(1, .36, .34), Color(.33, 1, .48), Color(.33, .72, 1)};
    for (int i = 0; i < 3; ++i)
    {
      color = colors[i];
      Point label(0, -16);
      if (projected[i].length() < .01)
      {
        depth(Point::ZERO, direction[i] < 0);
      }
      else
      {
        const Point dir = projected[i].normalisedCopy(), side = dir.perpendicular();
        // Separate coincident arrows, e.g. +X and +Z at the tilted hoop.
        Point start = Point::ZERO;
        for (int j = 0; j < 3; ++j)
          if (j != i && dir.dotProduct(projected[j].normalisedCopy()) > .99)
            start = side * (i < j ? -10.f : 10.f);
        const bool oblique = std::abs(direction[i]) > .01;
        if (oblique)
          depth(start + dir * 8, direction[i] < 0);
        line(start + dir * (oblique ? 14.f : 7.f), start + dir * 23);
        triangle(start + dir * 30, start + dir * 22 + side * 4, start + dir * 22 - side * 4);
        label = start + dir * 39;
      }
      const Point a = label + Point(-4, 5), b = label + Point(4, 5);
      const Point c = label + Point(-4, -5), d = label + Point(4, -5);
      if (i == 0) { line(a, d); line(b, c); }
      if (i == 1) { line(a, label); line(b, label); line(label, label + Point(0, -6)); }
      if (i == 2) { line(a, b); line(b, c); line(c, d); }
    }
    axes->end();
    axes->setBoundingBox(Ogre::AxisAlignedBox::BOX_INFINITE);
  }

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
      main->setVisibilityMask(main->getVisibilityMask() & ~(axis_masks[0] | axis_masks[1]));
      view->setVisibilityMask((main->getVisibilityMask() & ~GZ_VISIBILITY_GUI) | axis_masks[index - 1]);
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
    drawAxes(view, index, direction, up);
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
