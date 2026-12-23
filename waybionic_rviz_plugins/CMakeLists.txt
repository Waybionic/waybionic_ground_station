cmake_minimum_required(VERSION 3.13)
project(waybionic_rviz_plugins)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  diagnostic_msgs
  pluginlib
  rclcpp
  rviz_common
  rviz_default_plugins
)

add_library(${PROJECT_NAME} SHARED
  include/waybionic_rviz_plugins/diagnostics_source.hpp
  include/waybionic_rviz_plugins/diagnostics_panel.hpp
  include/waybionic_rviz_plugins/motion_test_panel.hpp
  include/waybionic_rviz_plugins/ros_diagnostics_source.hpp
  src/diagnostics_panel.cpp
  src/mock_diagnostics_source.cpp
  src/ros_diagnostics_source.cpp
  src/motion_test_panel.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} Qt5::Widgets)
ament_target_dependencies(${PROJECT_NAME} ${THIS_PACKAGE_INCLUDE_DEPENDS})

add_executable(ground_station_rviz src/ground_station_rviz.cpp)
target_compile_features(ground_station_rviz PRIVATE cxx_std_17)
target_link_libraries(ground_station_rviz Qt5::Widgets)
ament_target_dependencies(ground_station_rviz rclcpp rviz_common)

if(APPLE)
  # RoboStack exports optional Python type-support dylibs through RViz targets.
  # Do not retain those unused dylibs in this C++-only plugin.
  target_link_options(${PROJECT_NAME} PRIVATE "LINKER:-dead_strip_dylibs")
  target_link_options(ground_station_rviz PRIVATE "LINKER:-dead_strip_dylibs")
endif()

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS ground_station_rviz
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  DIRECTORY config launch docs
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/temporary_diagnostics_publisher.py
    scripts/diagnostics_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_lint_cmake()
  ament_xmllint()

  ament_add_pytest_test(
    test_package_metadata
    test/test_package_metadata.py
    TIMEOUT 60
  )

  ament_add_pytest_test(
    test_diagnostics_recorder
    test/test_diagnostics_recorder.py
    TIMEOUT 60
  )

  ament_add_pytest_test(
    test_diagnostics_recorder_roundtrip
    test/test_diagnostics_recorder_roundtrip.py
    TIMEOUT 120
  )

  ament_add_pytest_test(
    test_temporary_diagnostics_launch
    test/test_temporary_diagnostics_launch.py
    TIMEOUT 60
  )

  # Built from sources directly so the stress test links neither Qt nor RViz and
  # can run headless.
  ament_add_gtest(test_ros_diagnostics_source
    test/test_ros_diagnostics_source.cpp
    src/ros_diagnostics_source.cpp
    TIMEOUT 300
  )
  if(TARGET test_ros_diagnostics_source)
    target_include_directories(test_ros_diagnostics_source PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    ament_target_dependencies(test_ros_diagnostics_source
      diagnostic_msgs
      rclcpp
    )
  endif()

  ament_add_gtest(test_alert_text test/test_alert_text.cpp)
  if(TARGET test_alert_text)
    target_include_directories(test_alert_text PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    ament_target_dependencies(test_alert_text rclcpp)
  endif()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
