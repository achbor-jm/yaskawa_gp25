cmake_minimum_required(VERSION 3.8)
project(yaskawa_moveit)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(yaskawa_moveit src/yaskawa_moveit.cpp)
add_executable(click_to_target src/click_to_target.cpp)
target_include_directories(yaskawa_moveit PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(yaskawa_moveit PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  yaskawa_moveit
  "moveit_ros_planning_interface"
  "rclcpp"
)
ament_target_dependencies(
  click_to_target
  "moveit_ros_planning_interface"
  "rclcpp"
)
install(PROGRAMS scripts/target_selector.py scripts/send_target.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY 
  scripts/grinding_detection 
  scripts/updated_grinding_detection
  DESTINATION lib/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN ".git" EXCLUDE
)
install(TARGETS 
  yaskawa_moveit
  click_to_target
  DESTINATION lib/${PROJECT_NAME}
   )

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
