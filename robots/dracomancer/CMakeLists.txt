cmake_minimum_required(VERSION 3.0.2)
project(dracomancer)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(catkin REQUIRED COMPONENTS
  roscpp roslib rospy rosgraph_msgs std_msgs sensor_msgs visualization_msgs geometry_msgs nav_msgs spinal
  std_srvs controller_manager_msgs aerial_robot_model aerial_robot_msgs
  dragon message_generation pluginlib
)
catkin_python_setup()
find_package(Eigen3 REQUIRED)
find_package(NLopt REQUIRED)
find_package(gazebo REQUIRED)
find_package(pybind11 REQUIRED)
find_package(OpenSSL REQUIRED)
if(NOT TARGET JsonCpp::JsonCpp)
  find_package(jsoncpp REQUIRED)
endif()
if(NOT TARGET JsonCpp::JsonCpp)
  if(TARGET jsoncpp_lib)
    add_library(JsonCpp::JsonCpp INTERFACE IMPORTED)
    set_target_properties(JsonCpp::JsonCpp PROPERTIES
      INTERFACE_LINK_LIBRARIES jsoncpp_lib
    )
  else()
    message(FATAL_ERROR "JsonCpp target not found")
  endif()
endif()
find_package(yaml-cpp REQUIRED)
add_service_files(FILES ShapeFeasibility.srv)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(CATKIN_DEPENDS roscpp roslib rospy rosgraph_msgs std_msgs sensor_msgs visualization_msgs spinal
  geometry_msgs nav_msgs std_srvs controller_manager_msgs aerial_robot_model
  aerial_robot_msgs dragon message_runtime pluginlib)
include_directories(${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS})
# Actuator output lock for the direct driver; Python uses scripts/retarget/output_lock.py.
add_library(output_lock STATIC src/control/output_lock.cpp)
target_link_libraries(output_lock OpenSSL::Crypto)
# Heavy retargeting numerics for scripts/retarget/, imported as retarget._kernel.
pybind11_add_module(retarget_kernel MODULE src/kinematics/retarget.cpp src/kinematics/bindings.cpp)
# Eigen's small fixed-size operations need optimization in Catkin's default build.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(retarget_kernel PRIVATE -O2)
endif()
set(RETARGET_KERNEL_DESTINATION "${CATKIN_GLOBAL_PYTHON_DESTINATION}/retarget")
set_target_properties(retarget_kernel PROPERTIES OUTPUT_NAME "_kernel"
  LIBRARY_OUTPUT_DIRECTORY "${CATKIN_DEVEL_PREFIX}/${RETARGET_KERNEL_DESTINATION}")
add_library(wall_contact SHARED src/simulation/wall_contact.cpp)
target_link_libraries(wall_contact ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})
add_executable(shape_feasibility_node
  src/feasibility/node.cpp
  src/feasibility/server.cpp
  src/feasibility/prediction.cpp
  src/feasibility/allocation.cpp
  src/feasibility/feedback.cpp
  src/feasibility/wrench.cpp)
# DRAGON's public model header includes nlopt.hpp; catkin does not export its path.
target_include_directories(shape_feasibility_node PRIVATE ${NLOPT_INCLUDE_DIRS})
add_dependencies(shape_feasibility_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(shape_feasibility_node ${catkin_LIBRARIES} ${NLOPT_LIBRARIES})
add_executable(direct src/device/direct.cpp)
add_executable(joystick src/device/joystick.cpp)
add_executable(observe src/device/observe.cpp)
add_executable(monitor src/device/monitor.cpp)
add_executable(backend src/simulation/backend.cpp)
add_executable(volume_radius_monitor src/safety/volume_radius_monitor.cpp)
foreach(node direct joystick observe monitor backend volume_radius_monitor)
  add_dependencies(${node} ${catkin_EXPORTED_TARGETS})
  target_link_libraries(${node} ${catkin_LIBRARIES})
endforeach()
target_link_libraries(direct JsonCpp::JsonCpp output_lock)
target_link_libraries(joystick yaml-cpp)
target_link_libraries(backend JsonCpp::JsonCpp)
catkin_install_python(PROGRAMS
  scripts/device/centerline.py
  scripts/device/panel.py
  scripts/haptics/feedback.py
  scripts/simulation/scenario.py
  scripts/teleop/control_shape.py scripts/teleop/control_position.py scripts/teleop/control_attitude.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(PROGRAMS scripts/record.sh DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS wall_contact LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(TARGETS retarget_kernel LIBRARY DESTINATION ${RETARGET_KERNEL_DESTINATION})
install(TARGETS shape_feasibility_node direct joystick observe monitor backend volume_radius_monitor
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch urdf meshes
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION} USE_SOURCE_PERMISSIONS)
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
