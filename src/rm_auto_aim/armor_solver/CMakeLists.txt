cmake_minimum_required(VERSION 3.10)
project(armor_solver)

## Use C++14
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
  PLUGIN qd::auto_aim::ArmorSolverNode
  EXECUTABLE ${PROJECT_NAME}_node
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

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bullet_speed_state test/test_bullet_speed_state.cpp)
  target_include_directories(test_bullet_speed_state PRIVATE include ${rm_utils_INCLUDE_DIRS})

  ament_add_gtest(test_tracker_prediction test/test_tracker_prediction.cpp)
  target_link_libraries(test_tracker_prediction ${PROJECT_NAME})

  ament_add_gtest(test_solver_safety test/test_solver_safety.cpp)
  target_link_libraries(test_solver_safety ${PROJECT_NAME})

  ament_add_gtest(test_yaw_timestamp_alignment test/test_yaw_timestamp_alignment.cpp)
  target_link_libraries(test_yaw_timestamp_alignment ${PROJECT_NAME})

  ament_add_gtest(test_spin_imm test/test_spin_imm.cpp)
  target_link_libraries(test_spin_imm ${PROJECT_NAME})

endif()

#############
## Install ##
#############

ament_auto_package()
