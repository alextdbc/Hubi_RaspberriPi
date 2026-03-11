cmake_minimum_required(VERSION 3.8)
project(hubi_robot_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED) # Ergänzt, da Hardware Interfaces Lifecycle-Methoden nutzen

add_library(hubi_robot_hardware SHARED src/hubi_hardware_interface.cpp)

# WICHTIG: Erlaube den Zugriff auf die Header
target_include_directories(hubi_robot_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(hubi_robot_hardware 
  hardware_interface 
  rclcpp 
  pluginlib 
  rclcpp_lifecycle
)

# Exportiert die Plugin-Beschreibung
pluginlib_export_plugin_description_file(hardware_interface hubi_robot_hardware.xml)

# Installation der Library und Header
install(TARGETS hubi_robot_hardware
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include)

# Exportiert Abhängigkeiten für andere Pakete
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(hardware_interface rclcpp pluginlib rclcpp_lifecycle)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()