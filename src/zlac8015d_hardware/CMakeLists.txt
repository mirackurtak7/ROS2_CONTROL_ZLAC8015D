cmake_minimum_required(VERSION 3.8)
project(zlac8015d_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# Find libmodbus using pkg-config
find_package(PkgConfig REQUIRED)
pkg_check_modules(MODBUS REQUIRED libmodbus)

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

# Include directories
include_directories(include)

# Driver library
add_library(zlac8015d_driver SHARED
  src/zlac8015d_driver.cpp
)
ament_target_dependencies(zlac8015d_driver
  rclcpp
)
target_link_libraries(zlac8015d_driver
  ${MODBUS_LIBRARIES}
)
target_include_directories(zlac8015d_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${MODBUS_INCLUDE_DIRS}
)

# Hardware interface library
add_library(zlac8015d_hardware SHARED
  src/zlac8015d_system.cpp
)
ament_target_dependencies(zlac8015d_hardware
  rclcpp
  hardware_interface
  pluginlib
  rclcpp_lifecycle
)
target_link_libraries(zlac8015d_hardware
  zlac8015d_driver
)
target_include_directories(zlac8015d_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Install libraries
install(TARGETS zlac8015d_driver zlac8015d_hardware
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install headers
install(DIRECTORY include/
  DESTINATION include
)

# Install plugin description
install(FILES zlac8015d_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

# Register plugin with pluginlib
pluginlib_export_plugin_description_file(hardware_interface zlac8015d_hardware.xml)

# Install URDF file
install(FILES robot.urdf.xacro
  DESTINATION share/${PROJECT_NAME}
)

# Install config files
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
