cmake_minimum_required(VERSION 3.20)
project(turtlesim_examples)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/Bumber.msg
)

install(PROGRAMS
  scripts/draw_map.py
  scripts/fake_bumber.py
  scripts/fake_laser.py
  scripts/tf_broadcaster.py
  DESTINATION lib/${PROJECT_NAME}
)
# Imported by the nodes, which find it because it is next to them
install(FILES scripts/utils.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch maps params rviz
  DESTINATION share/${PROJECT_NAME}
)
install(FILES LICENSE
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
