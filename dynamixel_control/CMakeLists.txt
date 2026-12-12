cmake_minimum_required(VERSION 3.5)
project(dynamixel_control)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

install(
    DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(
    PROGRAMS
    scripts/feedback_node.py
    scripts/command_node.py
    scripts/combined_node.py  # Add this line
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
