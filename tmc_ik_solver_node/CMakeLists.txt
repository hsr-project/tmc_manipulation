cmake_minimum_required(VERSION 3.8)
project(tmc_ik_solver_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tmc_manipulation_msgs REQUIRED)
find_package(tmc_manipulation_types REQUIRED)
find_package(tmc_manipulation_types_bridge REQUIRED)
find_package(tmc_robot_collision_detector REQUIRED)
find_package(tmc_utils REQUIRED)

add_library(map_convolution SHARED src/map_convolution.cpp)
target_include_directories(map_convolution PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
  ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(map_convolution Eigen3 pluginlib rclcpp tmc_utils)

add_library(ik_solver_plugin SHARED src/ik_solver_plugin.cpp)
ament_target_dependencies(ik_solver_plugin tmc_manipulation_msgs tmc_manipulation_types tmc_robot_collision_detector)
target_link_libraries(ik_solver_plugin map_convolution)

add_library(ik_solver_node_lib SHARED src/ik_solver_node.cpp)
ament_target_dependencies(ik_solver_node_lib rclcpp_components tf2_eigen tmc_manipulation_types_bridge)
target_link_libraries(ik_solver_node_lib ik_solver_plugin)
rclcpp_components_register_node(ik_solver_node_lib PLUGIN "tmc_ik_solver_node::IkSolverNode" EXECUTABLE ik_solver_node)

pluginlib_export_plugin_description_file(${PROJECT_NAME} convolution_plugins.xml)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(
  TARGETS ik_solver_node_lib ik_solver_plugin map_convolution
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  TARGETS ik_solver_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(tmc_manipulation_tests REQUIRED)

  add_library(mock_plugins SHARED test/ik_solver_plugin_mock.cpp)
  target_link_libraries(mock_plugins ik_solver_plugin)

  pluginlib_export_plugin_description_file(${PROJECT_NAME} test/mock_plugins.xml)
  install(
    TARGETS mock_plugins
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
  )

  ament_add_gtest(test_ik_solver_node test/test_ik_solver_node.cpp)
  ament_target_dependencies(test_ik_solver_node tmc_manipulation_tests)
  target_link_libraries(test_ik_solver_node ik_solver_node_lib)

  ament_add_gmock(test_ik_solver_plugin test/test_ik_solver_plugin.cpp)
  ament_target_dependencies(test_ik_solver_plugin tmc_manipulation_tests)
  target_link_libraries(test_ik_solver_plugin ik_solver_plugin)

  ament_add_gtest(test_map_convolution test/test_map_convolution.cpp)
  target_link_libraries(test_map_convolution map_convolution)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  Eigen3
  rclcpp
  tf2_eigen
  tmc_manipulation_msgs
  tmc_manipulation_types
  tmc_manipulation_types_bridge
  tmc_robot_collision_detector
  tmc_utils
)

ament_export_include_directories(include)
ament_export_libraries(ik_solver_node_lib ik_solver_plugin map_convolution)

ament_package()
