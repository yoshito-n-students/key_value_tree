cmake_minimum_required(VERSION 3.8)
project(key_value_tree)

find_package(ament_cmake REQUIRED)
find_package(Boost REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

# message
rosidl_generate_interfaces(${PROJECT_NAME} msg/FlattenTree.msg DEPENDENCIES std_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

# header-only library
add_library(tree INTERFACE)
target_include_directories(
  tree
  INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(
  tree
  INTERFACE
  ${cpp_typesupport_target}
  Boost::headers
  rclcpp::rclcpp
  yaml-cpp::yaml-cpp
)

# nodes
add_executable(echo src/echo.cpp)
target_link_libraries(echo tree)
add_executable(extract_value src/extract_value.cpp)
target_link_libraries(extract_value tree ${std_msgs_TARGETS})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS tree EXPORT ${PROJECT_NAME}Targets)
install(TARGETS echo extract_value DESTINATION lib/${PROJECT_NAME})
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(Boost rclcpp rosidl_default_runtime std_msgs yaml-cpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  ament_add_gtest(
    unit_tests
    test/unit_tests_flatten_tree.cpp
    test/unit_tests_from_yaml.cpp
    test/unit_tests_tree.cpp
  )
  target_link_libraries(unit_tests tree)

  ament_add_gtest_executable(extract_value_test test/extract_value_test.cpp)
  target_link_libraries(extract_value_test tree ${std_msgs_TARGETS})
  add_launch_test(
    test/extract_value_test.launch.py
    ARGS test_executable:=$<TARGET_FILE:extract_value_test>
  )
endif()

ament_package()
