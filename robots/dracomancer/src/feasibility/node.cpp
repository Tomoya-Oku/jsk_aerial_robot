/*
 * shape_feasibility_node
 *
 * Predicts the feasible-control force/torque volume inradius (fc_f_min /
 * fc_t_min) and coupled static-wrench feasibility of a *candidate*
 * articulated-aerial-robot shape, before the shape command is actually sent.
 * It loads the controlled robot's model (e.g.
 * DRAGON) through pluginlib. Prediction modes choose a gimbal/attitude context;
 * all margins and the common bounded allocation then use the same fixed Q.
 * This differs from the former variable-pitch Fxy metric. Context fields let
 * the caller freeze gimbals and attitude for the rate-limited recheck.
 *
 * Run this node in the controlled robot's namespace (e.g. ns="dragon") so the
 * robot model reads <robot_ns>/robot_description and rotor rosparams.
 */

#include "server.h"
#include <rosgraph_msgs/Clock.h>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "shape_feasibility_node");
  ros::NodeHandle nh;
  ros::NodeHandle nhp("~");
  ros::Subscriber clock;
  // roscpp subscribes to /clock at startup only. A later Gazebo launch can
  // supply the clock needed to check the DRAGON feedback timestamps.
  if (ros::Time::isSystemTime())
    clock = nh.subscribe<rosgraph_msgs::Clock>("/clock", 1, [&nh](const rosgraph_msgs::Clock::ConstPtr& msg)
    {
      bool use_sim_time = false;
      if (!ros::Time::isSystemTime() || (nh.getParamCached("/use_sim_time", use_sim_time) && use_sim_time))
        ros::Time::setNow(msg->clock);
    });

  // The model plugin reads its URDF during construction.
  while (ros::ok() && !nh.hasParam("robot_description"))
  {
    ROS_INFO_THROTTLE(5., "Waiting for %s", nh.resolveName("robot_description").c_str());
    ros::spinOnce();
    ros::WallDuration(0.1).sleep();
  }
  if (!ros::ok())
    return 0;
  try
    {
      dracomancer::ShapeFeasibilityServer server(nh, nhp);
      ros::spin();
    }
  catch (...)
    {
      ROS_ERROR("shape_feasibility_node: shutting down due to initialization error");
      return 1;
    }
  return 0;
}
