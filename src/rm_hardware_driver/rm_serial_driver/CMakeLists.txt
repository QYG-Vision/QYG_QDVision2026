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

ament_auto_add_library(${PROJECT_NAME} SHARED
DIRECTORY src
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN qd::serial_driver::SerialDriverNode
  EXECUTABLE ${PROJECT_NAME}_node
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN qd::serial_driver::VirtualSerialNode
  EXECUTABLE virtual_serial_node
)

target_include_directories(${PROJECT_NAME}_node PUBLIC include)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_serial_monitor test/test_serial_monitor.py
    ENV "SERIAL_TEST_BUILD=${CMAKE_CURRENT_BINARY_DIR}" TIMEOUT 35)
  ament_add_pytest_test(test_feedback_timing test/test_feedback_timing.py
    ENV "SERIAL_TEST_BUILD=${CMAKE_CURRENT_BINARY_DIR}" TIMEOUT 40)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_uncrustify
    ament_cmake_cpplint
  )
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest)

  ament_add_gtest(test_fixed_packet_tool test/test_fixed_packet_tool.cpp)
  target_link_libraries(test_fixed_packet_tool ${PROJECT_NAME})

  ament_add_gtest(test_uart_transporter test/test_uart_transporter.cpp)
  target_link_libraries(test_uart_transporter ${PROJECT_NAME})

  ament_add_gtest(test_protocol_encoding test/test_protocol_encoding.cpp)
  target_link_libraries(test_protocol_encoding ${PROJECT_NAME})
endif()

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
)
