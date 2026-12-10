cmake_minimum_required(VERSION 3.16)
project(c3_hardware LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)  # cho IntelliSense trong VS Code

find_package(ament_cmake REQUIRED)
set(THIS_PACKAGE_INCLUDE_DEPENDS hardware_interface pluginlib rclcpp rclcpp_lifecycle)
foreach(dep IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

add_library(c3_hardware SHARED
  src/mecanum_system.cpp
  src/serial_port.cpp
)
target_include_directories(c3_hardware PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/c3_hardware>
)
ament_target_dependencies(c3_hardware PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})

pluginlib_export_plugin_description_file(hardware_interface c3_hardware.xml)

install(DIRECTORY include/ DESTINATION include/c3_hardware)
install(TARGETS c3_hardware
  EXPORT export_c3_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Test giao thuc (khong can phan cung)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_include_directories(test_protocol PRIVATE include)
endif()

ament_export_targets(export_c3_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
