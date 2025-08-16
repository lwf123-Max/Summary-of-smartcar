cmake_minimum_required(VERSION 3.0.2)
project(dz_bt)

add_compile_options(-std=c++17)
set(behaviortree_cpp_DIR /usr/local/lib/cmake/behaviortree_cpp)
set(yaml-cpp_DIR /usr/local/lib/cmake/yaml-cpp)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2")

find_package(catkin REQUIRED COMPONENTS
  behaviortree_cpp
  geometry_msgs
  roscpp
  rospy
  std_msgs
  actionlib
  actionlib_msgs
  message_generation
  tf2
  tf2_ros
  ai_msgs
  sensor_msgs
  visualization_msgs
  nav_msgs
  costmap_2d
)

find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES dz_bt
#  CATKIN_DEPENDS behaviortree_cpp geometry_msgs roscpp rospy std_msgs
#  DEPENDS system_lib
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  behaviortree_cpp
  yaml-cpp
  OpenCV
)

add_executable(main src/main.cpp)
add_executable(demo demo/demo.cpp)
add_executable(demo_thread demo/demo_thread.cpp)
add_executable(costmap_test demo/costmap_test.cpp)
add_executable(change_param demo/change_param.cpp)
add_dependencies(main ai_msgs_generate_messages_cpp)

target_link_libraries(main
  ${catkin_LIBRARIES}
  behaviortree_cpp
  yaml-cpp
  ${OpenCV_LIBRARIES}
)
target_link_libraries(demo
  ${catkin_LIBRARIES}
  behaviortree_cpp
  yaml-cpp
  ${OpenCV_LIBRARIES}
)
target_link_libraries(demo_thread
  ${catkin_LIBRARIES}
  behaviortree_cpp
  yaml-cpp
  ${OpenCV_LIBRARIES}
)
target_link_libraries(costmap_test
  ${catkin_LIBRARIES}
)
target_link_libraries(change_param
  ${catkin_LIBRARIES}
)
install(TARGETS main
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(TARGETS change_param
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
