cmake_minimum_required(VERSION 3.16)
project(rob_rnd_2_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch meshes rviz urdf DESTINATION share/${PROJECT_NAME})

ament_package()
