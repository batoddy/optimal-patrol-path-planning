cmake_minimum_required(VERSION 3.8)
project(plan_patrol)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Programların ortak kullandığı kod
add_library(patrol_common STATIC
  src/art_gallery.cpp
  src/candidates.cpp
  src/drawing.cpp
  src/map_utils.cpp
  src/points_file.cpp
  src/tsp.cpp)
target_include_directories(patrol_common PUBLIC include)
ament_target_dependencies(patrol_common nav2_map_server nav_msgs)
target_link_libraries(patrol_common ${OpenCV_LIBS})

# 1) Planlama: devriye noktalarını hesaplar
add_executable(plan_patrol_node src/plan_patrol_node.cpp)
ament_target_dependencies(plan_patrol_node ament_index_cpp rclcpp)
target_link_libraries(plan_patrol_node patrol_common)

# 2) Devriye: noktaları NavigateToPose ile sırayla gezer
add_executable(patrol_node src/patrol_node.cpp)
ament_target_dependencies(patrol_node nav2_msgs rclcpp rclcpp_action)
target_link_libraries(patrol_node patrol_common)

# 3) Ölçüm: robot gezerken görülen alanı kaydeder
add_executable(coverage_node src/coverage_node.cpp)
ament_target_dependencies(coverage_node ament_index_cpp rclcpp sensor_msgs tf2_ros)
target_link_libraries(coverage_node patrol_common)

install(TARGETS plan_patrol_node patrol_node coverage_node
  DESTINATION lib/${PROJECT_NAME})

# 4) Grafik betiği
install(PROGRAMS scripts/plot_coverage.py
  DESTINATION lib/${PROJECT_NAME})

# Nav2 ayarları ve harita
install(DIRECTORY config maps
  DESTINATION share/${PROJECT_NAME})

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
