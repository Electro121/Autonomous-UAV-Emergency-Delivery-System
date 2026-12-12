cmake_minimum_required(VERSION 3.8)
project(hexctl)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

ament_python_install_package(scripts)

install(PROGRAMS
  scripts/battery_monitor.py
  scripts/takeoff_hold.py
  scripts/aruco_detector.py
  scripts/aruco_compressed.py
  scripts/aruco_landing.py
  scripts/aruco_land_hold.py
  scripts/takeoff_hold_fix.py
  scripts/hold_release.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
