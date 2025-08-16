cmake_minimum_required(VERSION 3.0.2)
project(rknn_pt_light)

set(RKNN_RT_LIB ${CMAKE_SOURCE_DIR}/rknn_pt_light/lib/librknnrt.so)
set(RGA_LIB ${CMAKE_SOURCE_DIR}/rknn_pt_light/lib/librga.so)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  cv_bridge
  image_transport
  ai_msgs
)

find_package(yaml-cpp REQUIRED)

find_package(OpenCV REQUIRED)

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES rknn_pt_light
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

add_executable(det_node 
	src/det_node.cc 
	src/det/postprocess.cc
        src/det/preprocess.cc
        src/det/rkpt.cc)
add_executable(capture
  src/capture.cpp)
add_executable(capture_pic
  src/capture_pic.cpp)
add_dependencies(det_node ai_msgs_generate_messages_cpp)
add_executable(show_images
  src/show_images.cpp)
target_link_libraries(
  det_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${RKNN_RT_LIB}
  ${RGA_LIB}
  yaml-cpp
)
target_link_libraries(
  capture
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${RKNN_RT_LIB}
  ${RGA_LIB}
)
target_link_libraries(
  capture_pic
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${RKNN_RT_LIB}
  ${RGA_LIB}
)
target_link_libraries(
  show_images
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${RKNN_RT_LIB}
  ${RGA_LIB}
)

# target_link_libraries(
#   func
#   ${catkin_LIBRARIES}
#   ${OpenCV_LIBRARIES}
#   ${RKNN_RT_LIB}
#   ${RGA_LIB}
# )

install(TARGETS det_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(TARGETS capture
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(TARGETS capture_pic
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)