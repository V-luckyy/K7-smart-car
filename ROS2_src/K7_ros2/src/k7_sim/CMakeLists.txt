cmake_minimum_required(VERSION 3.8)
project(k7_sim)

# 纯数据包：只装 launch / config / worlds，没有可编译目标。
# 这样实车构建时用 --packages-skip k7_sim 就能完全绕开 Gazebo 依赖：
#     colcon build --packages-skip k7_sim
# 若实车流程里跑 rosdep，也要把 Gazebo 包排掉，否则会往车上装：
#     rosdep install --from-paths src --ignore-src -y \
#         --skip-keys ros_gz_sim --skip-keys ros_gz_bridge
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds
  DESTINATION share/${PROJECT_NAME}
)

# 从 /odom 广播 odom → base_footprint 的小节点。
# 装到 lib/${PROJECT_NAME} 下，用 ros2 run k7_sim odom_tf_broadcaster 启动。
# RENAME 不能省：install(PROGRAMS) 默认保留原文件名，
# 装成 odom_tf_broadcaster.py 的话 ros2 run 按不带扩展名的名字找不到它。
install(PROGRAMS scripts/odom_tf_broadcaster.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME odom_tf_broadcaster
)

ament_package()
