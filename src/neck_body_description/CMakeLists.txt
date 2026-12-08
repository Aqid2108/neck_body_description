cmake_minimum_required(VERSION 3.8)
project(neck_body_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes launch rviz config recordings
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/motion_recorder.py
  scripts/motion_player.py
  scripts/joint_command_relay.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
