cmake_minimum_required(VERSION 2.8.3)
project(camera_utils)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS 
  roscpp rospy std_msgs sensor_msgs)


catkin_package(
 INCLUDE_DIRS # include
 LIBRARIES 
 CATKIN_DEPENDS
  roscpp 
  std_msgs
  sensor_msgs
#  DEPENDS system_lib
)
include_directories(
  ${catkin_INCLUDE_DIRS}
  # include
)


