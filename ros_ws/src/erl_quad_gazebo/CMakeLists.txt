cmake_minimum_required(VERSION 3.10)
project(erl_quad_gazebo)

find_package(ament_cmake REQUIRED)

# Resource directories consumed at runtime by Gazebo / launch / RViz.
install(DIRECTORY worlds models launch config rviz
        DESTINATION share/${PROJECT_NAME})

# Expose the Python nodes as `ros2 run erl_quad_gazebo <name>`.
install(PROGRAMS scripts/circle_flight.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME circle_flight)
install(PROGRAMS scripts/oren_mapping_node.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME oren_mapping_node)
install(PROGRAMS scripts/trajectory_planner.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME trajectory_planner)
install(PROGRAMS scripts/depth_gate.py
        DESTINATION lib/${PROJECT_NAME}
        RENAME depth_gate)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
