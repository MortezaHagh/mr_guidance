cmake_minimum_required(VERSION 3.0.2)
project(mrpp_motion)

find_package(catkin REQUIRED COMPONENTS
  rospy
  actionlib
  std_msgs
  geometry_msgs
  nav_msgs
  actionlib_msgs
)

catkin_python_setup()

add_action_files(
  FILES
  Motion.action
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
  actionlib_msgs
)

catkin_package(
  CATKIN_DEPENDS
    rospy
    actionlib
    std_msgs
    geometry_msgs
    nav_msgs
    actionlib_msgs
)

include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)