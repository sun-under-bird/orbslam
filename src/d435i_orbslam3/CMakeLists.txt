cmake_minimum_required(VERSION 3.8)
project(d435i_orbslam3)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Pangolin QUIET)

# ORB-SLAM3 不是标准 ROS2 包，这里通过 ORB_SLAM3_ROOT_DIR 指向源码编译目录。
set(ORB_SLAM3_ROOT_DIR "$ENV{ORB_SLAM3_ROOT_DIR}" CACHE PATH "ORB-SLAM3 源码根目录，例如 /home/user/ORB_SLAM3")
if(NOT ORB_SLAM3_ROOT_DIR)
  message(FATAL_ERROR "请先设置 ORB_SLAM3_ROOT_DIR，例如: export ORB_SLAM3_ROOT_DIR=$HOME/ORB_SLAM3")
endif()

find_path(ORB_SLAM3_INCLUDE_DIR
  NAMES System.h
  PATHS "${ORB_SLAM3_ROOT_DIR}/include"
  NO_DEFAULT_PATH
)

find_library(ORB_SLAM3_LIBRARY
  NAMES ORB_SLAM3
  PATHS "${ORB_SLAM3_ROOT_DIR}/lib"
  NO_DEFAULT_PATH
)

find_library(DBOW2_LIBRARY
  NAMES DBoW2
  PATHS "${ORB_SLAM3_ROOT_DIR}/Thirdparty/DBoW2/lib"
  NO_DEFAULT_PATH
)

find_library(G2O_LIBRARY
  NAMES g2o
  PATHS "${ORB_SLAM3_ROOT_DIR}/Thirdparty/g2o/lib"
  NO_DEFAULT_PATH
)

foreach(required_lib ORB_SLAM3_INCLUDE_DIR ORB_SLAM3_LIBRARY DBOW2_LIBRARY G2O_LIBRARY)
  if(NOT ${required_lib})
    message(FATAL_ERROR "没有找到 ${required_lib}，请确认 ORB-SLAM3 已经成功编译，且 ORB_SLAM3_ROOT_DIR=${ORB_SLAM3_ROOT_DIR}")
  endif()
endforeach()

set(ORB_SLAM3_INCLUDE_DIRS
  "${ORB_SLAM3_INCLUDE_DIR}"
  "${ORB_SLAM3_ROOT_DIR}/include/CameraModels"
  "${ORB_SLAM3_ROOT_DIR}/Thirdparty/Sophus"
)

add_executable(rgbd_node src/rgbd_node.cpp)

target_include_directories(rgbd_node PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${ORB_SLAM3_INCLUDE_DIRS}
)

ament_target_dependencies(rgbd_node
  cv_bridge
  geometry_msgs
  message_filters
  nav_msgs
  rclcpp
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

target_link_libraries(rgbd_node
  ${ORB_SLAM3_LIBRARY}
  ${DBOW2_LIBRARY}
  ${G2O_LIBRARY}
  ${OpenCV_LIBS}
)

if(Pangolin_FOUND)
  target_include_directories(rgbd_node PRIVATE ${Pangolin_INCLUDE_DIRS})
  if(TARGET Pangolin::Pangolin)
    target_link_libraries(rgbd_node Pangolin::Pangolin)
  elseif(TARGET pangolin)
    target_link_libraries(rgbd_node pangolin)
  else()
    target_link_libraries(rgbd_node ${Pangolin_LIBRARIES})
  endif()
else()
  message(WARNING "没有通过 CMake 找到 Pangolin；如果链接失败，请先安装 Pangolin 并重新编译。")
endif()

install(TARGETS rgbd_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
