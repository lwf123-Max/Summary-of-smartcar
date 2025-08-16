cmake_minimum_required(VERSION 2.8.3)
project(dzactuator)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  actionlib_msgs
  geometry_msgs
  message_generation
  nav_msgs
  nav_msgs
  roscpp
  serial
  roslib
  rospy
  sensor_msgs
  std_msgs
  tf
  tf2_ros
  tf2_geometry_msgs
  tf2
  ai_msgs
  costmap_2d
)

add_compile_options(-O3 -std=c++17)

catkin_package(
  #INCLUDE_DIRS include
  #LIBRARIES dzactuator
  #CATKIN_DEPENDS geometry_msgs message_generation nav_msgs nav_msgs roscpp roslib rospy sensor_msgs std_msgs tf
  #DEPENDS system_lib
)

include_directories(include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
include_directories(include/${PROJECT_NAME})

add_executable(dzactuator_node src/dzactuator.cpp src/Quaternion_Solution.cpp)

target_link_libraries(dzactuator_node ${catkin_LIBRARIES})

# 是否编译测试程序
option(BUILD_TESTS "Build test executables" ON)

if(BUILD_TESTS)
  message(STATUS "Building test executables")

  add_executable(test_imu tests/test_imu.cpp)
  add_executable(test_goal tests/test_goal.cpp)
  add_executable(test_ptz tests/test_ptz.cpp)
  add_executable(amcl_pose tests/amcl_pose.cpp)
  add_executable(test_subgoal tests/test_subgoal.cpp)
  add_executable(test_voices tests/test_voices.cpp)
  add_executable(test_laser tests/test_laser.cpp)
  add_executable(odom_robot_pose tests/odom_robot_pose.cpp)
  add_executable(test_mat_judge tests/test_mat_judge.cpp)
  add_executable(test_laser_arry tests/test_laser_arry.cpp)
  add_executable(test_target_move_direction tests/test_target_move_direction.cpp)
  add_executable(test_path tests/test_path.cpp)
  add_executable(test_hz_goal tests/test_hz_goal.cpp)
  add_executable(camera_joint_pose tests/camera_joint_pose.cpp)
  add_executable(test_quence tests/test_quence.cpp)

  # 统一链接
  foreach(tgt test_imu test_goal test_ptz amcl_pose test_subgoal test_voices
              test_laser odom_robot_pose test_mat_judge test_laser_arry
              test_target_move_direction test_path test_hz_goal camera_joint_pose test_quence)
    target_link_libraries(${tgt} ${catkin_LIBRARIES})
  endforeach()
endif()
