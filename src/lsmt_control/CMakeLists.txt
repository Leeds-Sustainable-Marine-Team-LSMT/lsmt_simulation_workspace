cmake_minimum_required(VERSION 3.8)
project(lsmt_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(X11 REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

add_executable(keyboard_teleop src/keyboard_teleop.cpp)
ament_target_dependencies(keyboard_teleop rclcpp std_msgs)
target_link_libraries(keyboard_teleop ${X11_LIBRARIES})

add_executable(veltarget_toforce src/veltarget_toforce.cpp)
ament_target_dependencies(veltarget_toforce rclcpp geometry_msgs nav_msgs std_msgs)

install(TARGETS
  keyboard_teleop
  veltarget_toforce
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/pid_tuner_gui.py
  scripts/pose_to_odom.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
