cmake_minimum_required(VERSION 3.8)
project(robot_description)

find_package(ament_cmake REQUIRED)

# Install the STL meshes
install(
  DIRECTORY dual_arm_description/meshes
  DESTINATION share/${PROJECT_NAME}
)

# Install the URDF
install(
  FILES dual_arm_description/dual_arm_view.urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
