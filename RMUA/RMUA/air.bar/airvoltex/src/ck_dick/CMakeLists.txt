cmake_minimum_required(VERSION 3.0.2)
project(ck_dick)

find_package(OpenCV REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  cv_bridge
  image_transport
)
catkin_package()

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES ck_dick
#  CATKIN_DEPENDS other_catkin_pkg
#  DEPENDS system_lib
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(depth src/depth.cpp src/getDepthScale.cpp)

target_link_libraries(depth
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
