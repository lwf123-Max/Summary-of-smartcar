cmake_minimum_required(VERSION 3.0.2)
project(rknn_pt_fifteen)

set(RKNN_RT_LIB ${CMAKE_SOURCE_DIR}/rknn_pt_fifteen/lib/librknnrt.so)
set(RGA_LIB ${CMAKE_SOURCE_DIR}/rknn_pt_fifteen/lib/librga.so)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  cv_bridge
  image_transport
  ai_msgs
)

find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES rknn_pt
#  CATKIN_DEPENDS roscpp std_msgs
#  DEPENDS system_lib
)

include_directories(
  include
  include/rga
  include/rknn_api
  include/det
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(det_fifteen 
src/det_fifteen.cc 
src/det/postprocess.cc
src/det/preprocess.cc
src/det/rkpt.cc)
add_executable(test_fifteen
tests/test_fifteen.cpp)
add_executable(test_resize
tests/test_resize.cpp)
add_dependencies(det_fifteen ai_msgs_generate_messages_cpp)
add_dependencies(test_fifteen ai_msgs_generate_messages_cpp)
add_dependencies(test_resize ai_msgs_generate_messages_cpp)

target_link_libraries(
  det_fifteen
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${RKNN_RT_LIB}
  ${RGA_LIB}
  yaml-cpp
)
target_link_libraries(
  test_fifteen
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${RKNN_RT_LIB}
  ${RGA_LIB}
)
target_link_libraries(
  test_resize
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${RKNN_RT_LIB}
  ${RGA_LIB}
)
install(TARGETS det_fifteen
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(TARGETS test_fifteen
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(TARGETS test_resize
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

