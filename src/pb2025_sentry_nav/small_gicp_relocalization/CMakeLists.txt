cmake_minimum_required(VERSION 3.11)
project(small_gicp_relocalization)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
# add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
ament_auto_find_build_dependencies()

# Add small_gicp dependency
include(FetchContent)
fetchcontent_declare(
  small_gicp
  GIT_REPOSITORY https://github.com/koide3/small_gicp.git
  GIT_TAG "master"
)
fetchcontent_makeavailable(small_gicp)

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_link_libraries(${PROJECT_NAME} OpenMP::OpenMP_CXX small_gicp)

rclcpp_components_register_nodes(${PROJECT_NAME}
  "small_gicp_relocalization::SmallGicpRelocalizationNode"
)

ament_auto_add_executable(${PROJECT_NAME}_node
  app/small_gicp_relocalization_main.cpp
)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME})

ament_auto_add_executable(${PROJECT_NAME}_mt_node
  app/small_gicp_relocalization_mt_main.cpp
)
target_link_libraries(${PROJECT_NAME}_mt_node ${PROJECT_NAME})

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frame_alignment test/test_frame_alignment.cpp)
  target_include_directories(test_frame_alignment PRIVATE include ${EIGEN3_INCLUDE_DIRS})
  ament_add_pytest_test(test_tf_timestamp_static test/test_tf_timestamp_static.py)
  ament_add_pytest_test(test_registration_result_static test/test_registration_result_static.py)
  ament_add_pytest_test(test_resource_input_runtime test/test_resource_input_runtime.py
    TIMEOUT 90
    ENV "ROS_DOMAIN_ID=229" "ROS_LOCALHOST_ONLY=1"
      "GICP_NODE_EXE=$<TARGET_FILE:${PROJECT_NAME}_mt_node>"
  )
  set(ament_cmake_clang_tidy_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-tidy")
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
  launch
)
