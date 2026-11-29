#pragma once

#include <ros/ros.h>

#include <csignal>

namespace dracomancer
{
// Keep ROS publishers valid until actuator cleanup has sent its final zero.
inline volatile std::sig_atomic_t interrupted = 0;
inline void signalHandler(int) { interrupted = 1; }

inline void watchSignals()
{
  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);
}
}
