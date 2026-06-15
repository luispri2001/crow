cmake_minimum_required(VERSION 3.8)
project(wp_gen)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CropLine.msg"
)

install(PROGRAMS
  scripts/wp_gen_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/wp_gen_core.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
