cmake_minimum_required(VERSION 3.8)
project(ilqr)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

find_path(CASADI_INCLUDE_DIR
  NAMES casadi/casadi.hpp
  HINTS /usr/local/include $ENV{CASADI_PREFIX}/include
)
find_library(CASADI_LIBRARY
  NAMES casadi
  HINTS /usr/local/lib $ENV{CASADI_PREFIX}/lib
)

if(NOT CASADI_INCLUDE_DIR OR NOT CASADI_LIBRARY)
  message(FATAL_ERROR "CasADi was not found. Set CASADI_PREFIX or install CasADi before building ilqr.")
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ControllerTime.msg"
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(${PROJECT_NAME}_node
  src/ilqr_node.cpp
  src/utils/dynamics.cpp
  src/utils/cost.cpp
  src/utils/ilqr.cpp
  src/utils/utils.cpp
)

target_include_directories(${PROJECT_NAME}_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${CASADI_INCLUDE_DIR}
)

ament_target_dependencies(${PROJECT_NAME}_node
  geometry_msgs
  nav_msgs
  rclcpp
  tf2
  tf2_geometry_msgs
)

target_link_libraries(${PROJECT_NAME}_node
  Eigen3::Eigen
  ${CASADI_LIBRARY}
  ${cpp_typesupport_target}
)

install(TARGETS
  ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
