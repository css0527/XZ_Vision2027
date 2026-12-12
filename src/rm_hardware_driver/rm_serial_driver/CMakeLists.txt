cmake_minimum_required(VERSION 3.10)
project(rm_serial_driver)

## Use C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror -O3)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

###########
## Build ##
###########

if(auto_aim_interfaces_FOUND)
  set(virtual_only_default OFF)
else()
  set(virtual_only_default ON)
endif()
option(RM_SERIAL_VIRTUAL_ONLY "Build only the simulated telemetry component" ${virtual_only_default})

if(RM_SERIAL_VIRTUAL_ONLY)
  message(STATUS "rm_serial_driver: virtual telemetry only (no UART or mode services)")
  ament_auto_add_library(${PROJECT_NAME} SHARED src/virtual_serial_node.cpp)
  target_compile_definitions(${PROJECT_NAME} PRIVATE RM_SERIAL_VIRTUAL_ONLY)
else()
  find_package(auto_aim_interfaces REQUIRED)
  ament_auto_add_library(${PROJECT_NAME} SHARED DIRECTORY src)
  rclcpp_components_register_node(${PROJECT_NAME}
    PLUGIN fyt::serial_driver::SerialDriverNode
    EXECUTABLE ${PROJECT_NAME}_node
  )
  target_include_directories(${PROJECT_NAME}_node PUBLIC include)
endif()

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN fyt::serial_driver::VirtualSerialNode
  EXECUTABLE virtual_serial_node
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_uncrustify
    ament_cmake_cpplint
  )
  ament_lint_auto_find_test_dependencies()
  if(RM_SERIAL_VIRTUAL_ONLY)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(virtual_telemetry test/test_virtual_telemetry.py TIMEOUT 30
      ENV "SERIAL_TEST_PREFIX=${CMAKE_INSTALL_PREFIX}")
  else()
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_fixed_packet_tool test/test_fixed_packet_tool.cpp)
    target_link_libraries(test_fixed_packet_tool ${PROJECT_NAME})
  endif()
endif()

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
)
