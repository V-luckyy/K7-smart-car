cmake_minimum_required(VERSION 3.8)
project(k7_bringup)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# wjwwood serial 库（MIT）已 vendor 到 third_party/serial，不再依赖系统 serial 包
add_library(k7_serial_lib STATIC
  third_party/serial/src/serial.cc
  third_party/serial/src/impl/unix.cc
  third_party/serial/src/impl/list_ports/list_ports_linux.cc
)
target_include_directories(k7_serial_lib PUBLIC third_party/serial/include)

# vendored 的 wjwwood/serial 是第三方代码，不改进它的源码。
# 它内部 third_party/serial/src/impl/list_ports/list_ports_linux.cc 有两处会触发我们的严格警告：
#   :57  glob_retval set but not used
#   :246 vsnprintf 的 int 返回值去比 size_t（已先判过 <0，逻辑安全）
# 只对这个库关掉这两条，免得第三方噪音把自家代码的警告淹掉。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  target_compile_options(k7_serial_lib PRIVATE
    -Wno-sign-compare
    -Wno-unused-but-set-variable
  )
endif()

# ROS-only 11/24-byte bridge.
add_executable(serial_bridge src/serial_bridge.cpp)
ament_target_dependencies(serial_bridge
  rclcpp rcl_interfaces std_msgs sensor_msgs nav_msgs geometry_msgs
  tf2_ros
)
target_link_libraries(serial_bridge k7_serial_lib)

install(TARGETS serial_bridge
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch udev
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
