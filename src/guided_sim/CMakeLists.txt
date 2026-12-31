# 提供四旋翼模型、TF 和只读 RViz 预览。
cmake_minimum_required(VERSION 3.16)
project(guided_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY
  urdf
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY
  rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/pose_to_tf.py
    scripts/avoidance_preview.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
