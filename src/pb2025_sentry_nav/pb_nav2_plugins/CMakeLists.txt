cmake_minimum_required(VERSION 3.5)
project(pb_nav2_plugins)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(pb_back_up_frees_space_behavior SHARED
  src/behaviors/back_up_free_space.cpp
)

ament_auto_add_library(layers SHARED
  src/layers/intensity_voxel_layer.cpp
)

ament_auto_add_library(footprint_safe_global_planner SHARED NO_TARGET_LINK_LIBRARIES
  src/footprint_safe_global_planner.cpp
)

if(BUILD_TESTING)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  set(ament_cmake_clang_tidy_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-tidy")
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(nlohmann_json REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_gtest(test_footprint_safe_global_planner
    test/test_footprint_safe_global_planner.cpp)
  target_link_libraries(test_footprint_safe_global_planner footprint_safe_global_planner)
  ament_target_dependencies(test_footprint_safe_global_planner nav2_costmap_2d ament_index_cpp)
  ament_add_gtest(test_real_2027_costmap test/real_costmap_regression.cpp)
  target_link_libraries(test_real_2027_costmap footprint_safe_global_planner nlohmann_json::nlohmann_json)
  ament_target_dependencies(test_real_2027_costmap nav2_costmap_2d)
  set_tests_properties(test_real_2027_costmap PROPERTIES
    ENVIRONMENT "PB_COSTMAP_SNAPSHOT=${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/real_2027_costmap_snapshot.json")
  ament_add_pytest_test(
    test_intensity_voxel_layer_parameter_lifecycle
    test/test_intensity_voxel_layer_parameter_lifecycle.py)
endif()

pluginlib_export_plugin_description_file(nav2_core behavior_plugin.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
)
