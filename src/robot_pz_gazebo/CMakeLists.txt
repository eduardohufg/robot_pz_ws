cmake_minimum_required(VERSION 3.16)
project(robot_pz_gazebo)
find_package(ament_cmake REQUIRED)
install(DIRECTORY worlds models semantica launch config DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/revisa_lidar.py DESTINATION lib/${PROJECT_NAME})
ament_package()
