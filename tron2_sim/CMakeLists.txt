cmake_minimum_required(VERSION 3.8)
project(tron2_sim)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch meshes policy rviz urdf worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/tron2_policy.py scripts/posture.py scripts/kinematics.py scripts/ws_api.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
