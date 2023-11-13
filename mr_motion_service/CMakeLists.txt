cmake_minimum_required(VERSION 3.0.2)
project(mr_motion_service)

# add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  rospy
  geometry_msgs
  message_generation
  actionlib_msgs
)


catkin_python_setup()


## Generate messages in the 'msg' folder
add_message_files(
  FILES
  ppoint.msg
  ppath.msg
)

## Generate services in the 'srv' folder
add_service_files(
  FILES
  GVUpdate.srv
  InitRobot.srv
  UpdateVector.srv
)

# Generate actions in the 'action' folder
add_action_files(
  FILES
  InitaRobot.action
  WPTrack.action
)

## Generate added messages and services with any dependencies listed here
generate_messages(
  DEPENDENCIES
  actionlib_msgs geometry_msgs # std_msgs  # Or other packages containing msgs
)


catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES mr_motion_service
 CATKIN_DEPENDS rospy message_runtime
#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

# add_library(${PROJECT_NAME}
#   src/${PROJECT_NAME}/mr_motion_service.cpp
# )
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
# add_executable(${PROJECT_NAME}_node src/mr_motion_service_node.cpp)
# add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
# target_link_libraries(${PROJECT_NAME}_node
#   ${catkin_LIBRARIES}
# )
