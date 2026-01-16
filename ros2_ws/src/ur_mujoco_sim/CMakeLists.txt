cmake_minimum_required(VERSION 3.8)
project(urp_cvt_sampling)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. 의존성 패키지 찾기
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED) # 파이썬과 공존하기 위해 필요
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

# =========================================
# 2. C++ 노드 빌드 설정 (Clicked Point Node)
# =========================================
add_executable(clicked_point_node src/clicked_point_node.cpp)
ament_target_dependencies(clicked_point_node rclcpp geometry_msgs)

# C++ 실행 파일 설치 위치 지정
install(TARGETS
  clicked_point_node
  DESTINATION lib/${PROJECT_NAME}
)

# =========================================
# 3. Python 노드 설치 설정 (기존 코드 유지)
# =========================================
# setup.py 대신 CMake가 파이썬 패키지를 설치하도록 함
ament_python_install_package(${PROJECT_NAME})

# 파이썬 실행 스크립트(entry points) 설치
# (setup.py의 console_scripts 역할을 여기서 대신합니다)
install(PROGRAMS
  urp_cvt_sampling/cvt_sampler_node.py
  urp_cvt_sampling/path_planner_node.py
  DESTINATION lib/${PROJECT_NAME}
)
# 주의: 위 install(PROGRAMS...) 부분은, 파이썬 파일이
# 'urp_cvt_sampling' 폴더 안에 있고 이름이 정확해야 작동합니다.
# 만약 실행이 안 되면, 기존 setup.py 방식대로 빌드해도 되지만, 
# C++과 섞어 쓰려면 이 방식이 정석입니다.

# =========================================
# 4. 기타 파일 설치 (Launch 파일 등)
# =========================================
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
