cmake_minimum_required(VERSION 3.20)
project(ros2_cpp_pid)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ⚠️ 本机 ~/.local/bin 里有 uv 装的 python3.11（没装 catkin_pkg），CMake 的 FindPython3
#    会先抓到它 → package_xml_2_cmake 报 "No module named catkin_pkg"
#    必须在 find_package(ament_cmake) 之前设，强制用系统的 /usr/bin/python3（3.14，有 catkin_pkg）
set(Python3_EXECUTABLE "/usr/bin/python3")

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)   # Day 4: 订阅 /joint_state (sensor_msgs/JointState)

add_executable(pid_node src/pid_node.cpp)
# Lyrical 的 ament_cmake 已经没有 ament_target_dependencies 了 → 用现代 CMake 写法：
target_link_libraries(pid_node PUBLIC rclcpp::rclcpp std_msgs::std_msgs sensor_msgs::sensor_msgs)

install(TARGETS pid_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
