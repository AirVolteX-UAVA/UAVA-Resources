cmake_minimum_required(VERSION 3.5)
project(gazebo_plugins)

# 查找依赖项
find_package(catkin REQUIRED COMPONENTS 
  gazebo_dev 
  gazebo_msgs 
  roscpp 
  std_msgs
)

# 单独查找Gazebo
find_package(gazebo REQUIRED)
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${GAZEBO_INCLUDE_DIRS}
)

# 设置C++标准
add_compile_options(-std=c++17)

# 构建插件
add_library(PayloadReleasePlugin SHARED src/PayloadReleasePlugin.cc)
target_link_libraries(PayloadReleasePlugin
  ${catkin_LIBRARIES}
  ${GAZEBO_LIBRARIES}
)

# 安装规则
install(TARGETS PayloadReleasePlugin
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)
