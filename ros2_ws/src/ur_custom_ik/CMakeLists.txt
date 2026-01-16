cmake_minimum_required(VERSION 3.8)
project(ur_custom_ik)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. 의존성 패키지 찾기
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# 2. 헤더 파일 경로 포함
include_directories(
  include
  include/ur_custom_ik
  ${Eigen3_INCLUDE_DIRS}
)

# 3. Kinematics 라이브러리 빌드
add_library(ur_kinematics
  src/Kinematics.cpp
)
target_link_libraries(ur_kinematics Eigen3::Eigen)

# 4. 실행 파일 빌드 1: interactive_ik_node
add_executable(interactive_ik_node src/interactive_ik_node.cpp)
ament_target_dependencies(interactive_ik_node
  rclcpp
  sensor_msgs
  std_msgs
  trajectory_msgs
)
target_link_libraries(interactive_ik_node ur_kinematics Eigen3::Eigen)

# 5. 실행 파일 빌드 2: txt_ik_executor (★ 이게 꼭 있어야 합니다!)
add_executable(txt_ik_executor src/txt_ik_executor.cpp)
ament_target_dependencies(txt_ik_executor
  rclcpp
  sensor_msgs
  std_msgs
  trajectory_msgs
)
target_link_libraries(txt_ik_executor ur_kinematics Eigen3::Eigen)

# 6. 설치 규칙 (여기에 포함되어야 ros2 run으로 실행 가능)
install(TARGETS
  ur_kinematics
  interactive_ik_node
  txt_ik_executor
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
