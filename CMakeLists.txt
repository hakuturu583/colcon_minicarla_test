cmake_minimum_required(VERSION 3.14)
project(colcon_minicarla_test)

find_package(autoware_cmake REQUIRED)
autoware_package()

find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11_vendor REQUIRED)
find_package(pybind11 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

ament_python_install_package(${PROJECT_NAME})

# rclcpp executors and composable nodes, stepped from Python (docs/design.md).
pybind11_add_module(_native src/python_bindings.cpp)
target_link_libraries(_native PRIVATE
  rclcpp::rclcpp
  rclcpp_components::component_manager
)
install(TARGETS _native DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")

install(PROGRAMS scripts/install_scenario_env.sh DESTINATION lib/${PROJECT_NAME})
# find_package() reads it from here; the extras file includes it.
install(FILES cmake/add_planning_scenario_test.cmake DESTINATION share/${PROJECT_NAME}/cmake)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(std_msgs REQUIRED)

  # The bindings against a tiny in-tree component: no Autoware planner, no simulator.
  add_library(io_test_component SHARED test/io_test_component.cpp)
  target_link_libraries(io_test_component
    rclcpp::rclcpp rclcpp_components::component ${std_msgs_TARGETS})
  rclcpp_components_register_nodes(io_test_component "colcon_minicarla_test::test::Doubler")
  install(TARGETS io_test_component LIBRARY DESTINATION lib)

  foreach(test_name native ground_truth launch_slice run_slot scenario_test)
    ament_add_pytest_test(test_${test_name} test/test_${test_name}.py
      TIMEOUT 60
      APPEND_ENV PYTHONPATH=${CMAKE_INSTALL_PREFIX}/${PYTHON_INSTALL_DIR}
    )
  endforeach()

  # Closed loop: slices of Autoware Core's planning launch file through the stop-sign
  # scenario. Skipped where the scenario environment is not installed.
  include(cmake/add_planning_scenario_test.cmake)
  foreach(slice lane_driving behavior)
    add_planning_scenario_test(core_${slice}_stop_sign
      POLICY core_planning_slices:${slice}
      SCENARIO stop_sign
      MAP town10hd_opt
      TIMEOUT 300
    )
  endforeach()
endif()

ament_package(CONFIG_EXTRAS cmake/colcon_minicarla_test-extras.cmake)
