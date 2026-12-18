cmake_minimum_required(VERSION 3.8)
project(rm_bringup)

find_package(ament_cmake_auto REQUIRED)
find_package(ament_cmake_python REQUIRED)

# 安装 Python 脚本
install(PROGRAMS
  scripts/dynamic_camera_tf.py
  scripts/calibrate_gimbal2camera_pitch.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_launch_guards test/test_launch_guards.py)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
)
