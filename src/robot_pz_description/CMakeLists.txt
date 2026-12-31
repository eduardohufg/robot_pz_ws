cmake_minimum_required(VERSION 3.16)
project(robot_pz_description)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf meshes launch rviz cad DESTINATION share/${PROJECT_NAME})

ament_package()
