cmake_minimum_required(VERSION 3.8)
project(k7_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds
  DESTINATION share/${PROJECT_NAME}
)

# RENAME 不能省：install(PROGRAMS) 默认保留原文件名，ros2 run 按不带扩展名的名字查找
install(PROGRAMS scripts/odom_tf_broadcaster.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME odom_tf_broadcaster
)

install(PROGRAMS scripts/formation_mission.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME formation_mission
)

ament_package()
