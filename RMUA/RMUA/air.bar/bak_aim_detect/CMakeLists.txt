cmake_minimum_required(VERSION 3.15)

project(aim_detect)

set(CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR})
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --std=c++17 -Os -pthread -g")
# set(EIGEN_DIR /usr/include/eigen3)
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --std=c++17 -pthread")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  rosconsole
  sensor_msgs
  cv_bridge
  image_geometry
  image_proc
  image_transport
  message_filters
  camera_info_manager
  geometry_msgs
  tf
  dynamic_reconfigure
  # robot_cfgs
)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
# find_package(Ceres REQUIRED)
# find_package(matplotlib_cpp REQUIRED)
# find_package(catkin REQUIRED COMPONENTS
#   rospack
#   roslib
# )

# generate_dynamic_reconfigure_options(
#   cfg/RobotParam.cfg
# )

catkin_package(
 INCLUDE_DIRS include
#  LIBRARIES robot_detection
 CATKIN_DEPENDS roscpp rospy std_msgs 
 rosconsole sensor_msgs 
 cv_bridge image_geometry 
 image_proc image_transport 
 message_filters camera_info_manager 
 geometry_msgs tf dynamic_reconfigure 
#  robot_cfgs
#  DEPENDS system_lib
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN_INCLUDE_DIRS}

)
# include_directories(${robot_detecion_PACKAGE_PATH}/cmake/cfgbuild.cmake)

# add_library(robot_detection_lib
#             ${PROJECT_SOURCE_DIR}/number_DNN/number_DNN.cpp
#             ${PROJECT_SOURCE_DIR}/number_DNN/number_DNN.h 
#             ${PROJECT_SOURCE_DIR}/armor_detection/armor_detection.cpp
#             ${PROJECT_SOURCE_DIR}/armor_detection/armor_detection.h
#             ${PROJECT_SOURCE_DIR}/armor_track/spin_track.cpp
#             ${PROJECT_SOURCE_DIR}/armor_track/spin_track.h
#             ${PROJECT_SOURCE_DIR}/armor_track/armor_track.cpp
#             ${PROJECT_SOURCE_DIR}/armor_track/armor_track.h            
#             ${PROJECT_SOURCE_DIR}/armor_prediction/armor_prediction.cpp
#             ${PROJECT_SOURCE_DIR}/armor_prediction/armor_prediction.h
#             ${PROJECT_SOURCE_DIR}/armor_prediction/singer_prediction.cpp
#             ${PROJECT_SOURCE_DIR}/armor_prediction/singer_prediction.h
#             ${PROJECT_SOURCE_DIR}/gimbal_control/gimbal_control.cpp
#             ${PROJECT_SOURCE_DIR}/gimbal_control/gimbal_control.h
#             ${PROJECT_SOURCE_DIR}/robot_status/robot_status.cpp
#             ${PROJECT_SOURCE_DIR}/robot_status/robot_status.h
#             ${PROJECT_SOURCE_DIR}/buff_solution/buff_detection.cpp
#             ${PROJECT_SOURCE_DIR}/buff_solution/buff_detection.h
#             ${PROJECT_SOURCE_DIR}/buff_solution/buff_track.cpp
#             ${PROJECT_SOURCE_DIR}/buff_solution/buff_track.h
#             ${PROJECT_SOURCE_DIR}/buff_solution/buff_prediction.cpp
#             ${PROJECT_SOURCE_DIR}/buff_solution/buff_prediction.h
# )

# for auto aim
add_executable(aim_detect ./src/aim_detection.cpp)
# for buff aim
# add_executable(detect ./src/aim_detection.cpp)
# for debug buff
# add_executable(robot_detection buff_debug.cpp)
# for sentry aim
# add_executable(robot_detection sentry_detection.cpp)

# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
# add_dependencies(${PROJECT_NAME} ${PROJECT_NAME}_gencfg) 

target_link_libraries(aim_detect
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
  ${Eigen3_LIBRARIES}
  ${Boost_INCLUDE_DIRS}
#include "fmt/printf.h"
  # ${rospack_LIBRARIES}
  # ${roslib_LIBRARIES}
  # Ceres::ceres
  # robot_detection_lib
)
