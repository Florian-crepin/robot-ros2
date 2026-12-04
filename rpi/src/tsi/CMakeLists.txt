cmake_minimum_required(VERSION 3.5...4.0)
project(tsi)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

# Exécutable TSI : B (base) / I (image) / V (vidéo classique ou barycentre selon l'IHM, publiée sur ROS2)
add_executable(tsi
  src/src/main.cpp
  src/src/base.cpp
  src/src/image.cpp
  src/src/video.cpp
)
target_include_directories(tsi PRIVATE src/src)
ament_target_dependencies(tsi rclcpp std_msgs sensor_msgs geometry_msgs cv_bridge)
target_link_libraries(tsi ${OpenCV_LIBS})

install(TARGETS tsi
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
