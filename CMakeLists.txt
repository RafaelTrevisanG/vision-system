cmake_minimum_required(VERSION 3.8)
project(vision_system)

# Compilador
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# =========================
# DEPENDÊNCIAS
# =========================
find_package(ament_cmake REQUIRED)

# C++
find_package(rclcpp REQUIRED)

# Python (continua usando)
find_package(rclpy REQUIRED)

# Mensagens / services
find_package(hera_msgs REQUIRED)

find_package(PCL REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# =========================
# EXECUTÁVEL C++
# =========================
add_executable(
  image_processer
  src/image_processer.cpp
)

ament_target_dependencies(
  image_processer
  rclcpp
  hera_msgs
  sensor_msgs
  pcl_conversions
  tf2_eigen
  tf2_geometry_msgs
  tf2_ros
  geometry_msgs
)
target_link_libraries(image_processer
  ${PCL_LIBRARIES}
)

# =========================
# INSTALAÇÃO DO BINÁRIO C++
# =========================
install(
  TARGETS image_processer
  DESTINATION lib/${PROJECT_NAME}
)

# =========================
# INSTALAÇÃO DE SCRIPTS PYTHON
# =========================
install(
  PROGRAMS
  src/detector.py
  src/face_recog.py
  src/processing.py
  src/gesture_handler.py
  src/base_recognition.py
  DESTINATION lib/${PROJECT_NAME}
)

# =========================
# ARQUIVOS AUXILIARES
# =========================
install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# =========================
# TESTES
# =========================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
