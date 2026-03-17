cmake_minimum_required(VERSION 3.8)
project(my_second_package)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. 기본 의존성
find_package(ament_cmake REQUIRED)

# =========================================================
# 2. 추가된 의존성 패키지 (Action Server 빌드용)
# =========================================================
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(turtlesim REQUIRED)
find_package(my_first_package_msgs REQUIRED)

# ---------------------------------------------------------
# 기존 노드 (my_second_node) 설정
# ---------------------------------------------------------
add_executable(my_second_node src/my_second_node.cpp)
target_include_directories(my_second_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(my_second_node PUBLIC c_std_99 cxx_std_17)

# ---------------------------------------------------------
# 신규 Action Server 노드 설정
# ---------------------------------------------------------
# src 폴더 안에 dist_turtle_action_server.cpp 가 있다고 가정합니다.
add_executable(dist_turtle_action_server src/dist_turtle_action_server.cpp)
target_include_directories(dist_turtle_action_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(dist_turtle_action_server PUBLIC c_std_99 cxx_std_17)

# 노드에 의존성 패키지들을 링크해 줍니다.
ament_target_dependencies(dist_turtle_action_server
  rclcpp
  rclcpp_action
  geometry_msgs
  turtlesim
  my_first_package_msgs
)

# =========================================================
# 3. Install 설정 (실행 파일 설치)
# =========================================================
# 기존 my_second_node와 새로운 dist_turtle_action_server를 모두 설치합니다.
install(TARGETS 
  my_second_node
  dist_turtle_action_server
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