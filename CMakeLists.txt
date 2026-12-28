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
  ${CMAKE_DL_LIBS}
)
install(TARGETS _native DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")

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
  add_library(timer_test_component SHARED test/timer_test_component.cpp)
  target_link_libraries(timer_test_component
    rclcpp::rclcpp rclcpp_components::component ${std_msgs_TARGETS})
  rclcpp_components_register_nodes(timer_test_component "colcon_minicarla_test::test::Timers")
  install(TARGETS io_test_component timer_test_component LIBRARY DESTINATION lib)

  # A node that unloads its own plugin. With GNU_UNIQUE symbols in the plugin, glibc would never
  # unload it, and there would be nothing to test.
  add_library(unloading_test_plugin SHARED test/unloading_test_plugin.cpp)
  target_compile_options(unloading_test_plugin PRIVATE
    $<$<CXX_COMPILER_ID:GNU>:-fno-gnu-unique>)
  target_link_libraries(unloading_test_plugin rclcpp::rclcpp ${std_msgs_TARGETS})
  add_library(unloading_test_component SHARED test/unloading_test_component.cpp)
  target_link_libraries(unloading_test_component
    rclcpp::rclcpp rclcpp_components::component ${CMAKE_DL_LIBS})
  # dlopen() finds the plugin beside it.
  set_target_properties(unloading_test_component PROPERTIES INSTALL_RPATH "$ORIGIN")
  rclcpp_components_register_nodes(unloading_test_component
    "colcon_minicarla_test::test::PluginOwner")
  install(TARGETS unloading_test_plugin unloading_test_component LIBRARY DESTINATION lib)

  foreach(test_name native ground_truth launch_slice run_slot scenario_env scenario_test)
    ament_add_pytest_test(test_${test_name} test/test_${test_name}.py
      TIMEOUT 60
      APPEND_ENV PYTHONPATH=${CMAKE_INSTALL_PREFIX}/${PYTHON_INSTALL_DIR}
    )
  endforeach()

  # Closed loop: slices of Autoware Core's planning launch file through the stop-sign
  # scenario. Skipped where there is no pipx to make the scenario environment.
  include(cmake/add_planning_scenario_test.cmake)
  # The vehicle: the scenario's is not described as an Autoware vehicle yet.
  set(vehicle_info "$(find-pkg-share autoware_test_utils)/config/test_vehicle_info.param.yaml")
  set(core_planning
    MAP town10hd_opt
    LAUNCH_PACKAGE autoware_core_planning
    LAUNCH_FILE autoware_core_planning.launch.xml
    LAUNCH_ARGS is_simulation:=true "vehicle_param_file:=${vehicle_info}"
    GLOBAL_PARAM_FILES "${vehicle_info}"
    TIMEOUT 300
    VIDEO
  )
  # Everything but the mission planner: the scenario gives the route.
  add_planning_scenario_test(core_lane_driving_stop_sign ${core_planning}
    SCENARIO stop_sign
    EXCLUDE_NODES mission_planner
  )
  # motion_velocity_planner cut out: the smoother reads the converted behavior path instead.
  set(motion_planning /planning/scenario_planning/lane_driving/motion_planning)
  add_planning_scenario_test(core_behavior_stop_sign ${core_planning}
    SCENARIO stop_sign
    INCLUDE_NODES
      path_generator
      behavior_velocity_planner
      path_to_trajectory_converter
      velocity_smoother
    REMAPS "velocity_smoother:~/input/trajectory:=${motion_planning}/path_optimizer/trajectory"
  )
  # A logical scenario: every case of it, judged by its gate.
  add_planning_scenario_test(core_lane_driving_logical_stop_sign ${core_planning}
    EXCLUDE_NODES mission_planner
    SCENARIO logical_stop_sign
    SCENARIO_PACKAGE
      "logical-stop-sign-scenario @ file://${CMAKE_CURRENT_SOURCE_DIR}/test/logical_stop_sign_scenario"
    GATE
  )
endif()

ament_package(CONFIG_EXTRAS cmake/colcon_minicarla_test-extras.cmake)
