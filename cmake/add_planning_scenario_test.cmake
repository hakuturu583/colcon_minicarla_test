# Copyright 2026 The Autoware Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Add a closed-loop planning scenario test.
#
# The planners of a launch file drive the ego of SCENARIO in the scenario
# framework's own runner (autoware_carla_scenario, simulator backend from the
# scenario config), in the environment `pipx run` makes from SCENARIO_PACKAGE when
# the test runs, and keeps in its cache for later runs.
# Without pipx the test is skipped, or fails if AUTOWARE_PLANNING_SCENARIO_REQUIRED=1.
#
# add_planning_scenario_test(<name>
#   SCENARIO <scenario config, e.g. stop_sign>
#   [SCENARIO_PACKAGE <requirement>]    pip requirement of the package that has SCENARIO, e.g.
#                                       "<name> @ git+https://<repository>@<commit>", with
#                                       "#subdirectory=<folder>" if it is in a folder there; default:
#                                       stop_sign, of autoware_eval_scenarios at the commit
#                                       scenario_env.py pins
#   [GATE]                              SCENARIO is a logical scenario: run every case the
#                                       framework expands it to, and pass when the gate its
#                                       document states does (scenario-gate); TIMEOUT is for all
#   [JOBS <n>]                          with GATE, run n cases at a time, each on a simulator of its
#                                       own; default 1. AUTOWARE_PLANNING_SCENARIO_JOBS in the
#                                       environment of colcon test sets it for every test
#   [VIDEO]                             draw every run as an MP4, a bird's-eye view, beside its
#                                       trajectory log; AUTOWARE_PLANNING_SCENARIO_VIDEO=1 in the
#                                       environment of colcon test does so for every test
#   [VIDEO_ON_FAILURE]                  the same, only when the test fails
#   [MAP <map config, e.g. town10hd_opt>]
#   LAUNCH_FILE <file>                  in the package's launch directory
#   [LAUNCH_PACKAGE <package>]          default: this package
#   [LAUNCH_ARGS <name>:=<value> ...]
#   [GLOBAL_PARAM_FILES <file> ...]     given to every node, as the top-level launch does
#   [INCLUDE_NODES <node> ...]          default: every node of the launch file
#   [EXCLUDE_NODES <node> ...]
#   [REMAPS <node>:<from>:=<to> ...]    over the launch file's
#   [PARAMS <node>:<name>:=<value> ...] over the launch file's
#   [OUTPUT_TOPIC <topic>]              default: the trajectory the slice ends in
#   [MAP_SOURCE scenario|map_set]       see docs/design.md
#   [ARGS <hydra override> ...]         further overrides
#   [ENV <KEY=VALUE> ...]               environment of the scenario run
#   [TIMEOUT <seconds>])                default 600
#
# LAUNCH_ARGS and GLOBAL_PARAM_FILES take launch substitutions:
# "$(find-pkg-share my_vehicle_description)/config/vehicle_info.param.yaml".
#
# Planners that are not in a launch file are built in Python: give, instead of
# LAUNCH_FILE and its options,
#   POLICY <module:factory>       returns a colcon_minicarla_test.carla_scenario.PlanningScenarioDriver
#   [PYTHONPATH <dir> ...]        where the module is (default: test/scenario)
#
# The run's output (result JSON, per-tick planner record, log, summary.json, videos) is
# in ${CMAKE_BINARY_DIR}/planning_scenario/<name>.
function(add_planning_scenario_test name)
  # Options passed on to colcon_minicarla_test.scenario_test, and their flags there.
  set(slice_single LAUNCH_PACKAGE OUTPUT_TOPIC MAP_SOURCE)
  set(slice_multi LAUNCH_ARGS GLOBAL_PARAM_FILES INCLUDE_NODES EXCLUDE_NODES REMAPS PARAMS)
  cmake_parse_arguments(PARSE_ARGV 1 pst "GATE;VIDEO;VIDEO_ON_FAILURE"
    "SCENARIO;SCENARIO_PACKAGE;MAP;TIMEOUT;JOBS;LAUNCH_FILE;POLICY;${slice_single}"
    "PYTHONPATH;ARGS;ENV;${slice_multi}")
  if(pst_UNPARSED_ARGUMENTS)
    message(FATAL_ERROR
      "add_planning_scenario_test(${name}): unknown arguments ${pst_UNPARSED_ARGUMENTS}")
  endif()
  if(NOT pst_SCENARIO)
    message(FATAL_ERROR "add_planning_scenario_test(${name}): SCENARIO is required")
  endif()
  if((pst_LAUNCH_FILE AND pst_POLICY) OR NOT (pst_LAUNCH_FILE OR pst_POLICY))
    message(FATAL_ERROR
      "add_planning_scenario_test(${name}): give either LAUNCH_FILE or POLICY")
  endif()
  if(NOT pst_TIMEOUT)
    set(pst_TIMEOUT 600)
  endif()
  set(output_dir "${CMAKE_BINARY_DIR}/planning_scenario/${name}")
  set(result_file "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/${name}.xunit.xml")
  set(cmd "${Python3_EXECUTABLE}" -m colcon_minicarla_test.scenario_test
    --name "${name}"
    --output-dir "${output_dir}" --junit "${result_file}"
    --timeout "${pst_TIMEOUT}")
  if(pst_POLICY)
    if(NOT pst_PYTHONPATH)
      set(pst_PYTHONPATH "${CMAKE_CURRENT_SOURCE_DIR}/test/scenario")
    endif()
    list(APPEND cmd "--policy=${pst_POLICY}")
    foreach(dir IN LISTS pst_PYTHONPATH)
      list(APPEND cmd "--pythonpath=${dir}")
    endforeach()
  else()
    if(NOT pst_LAUNCH_PACKAGE)
      set(pst_LAUNCH_PACKAGE "${PROJECT_NAME}")
    endif()
    list(APPEND cmd "--launch-file=${pst_LAUNCH_FILE}")
    # EXCLUDE_NODES a b -> --exclude-node=a --exclude-node=b
    foreach(option IN LISTS slice_single slice_multi)
      string(TOLOWER "${option}" flag)
      string(REPLACE "_" "-" flag "${flag}")
      if(option IN_LIST slice_multi)
        string(REGEX REPLACE "s$" "" flag "${flag}")
      endif()
      foreach(value IN LISTS pst_${option})
        list(APPEND cmd "--${flag}=${value}")
      endforeach()
    endforeach()
  endif()
  if(pst_SCENARIO_PACKAGE)
    list(APPEND cmd "--scenario-package=${pst_SCENARIO_PACKAGE}")
  endif()
  if(pst_GATE)
    list(APPEND cmd --gate)
  endif()
  if(pst_JOBS)
    list(APPEND cmd "--jobs=${pst_JOBS}")
  endif()
  if(pst_VIDEO)
    list(APPEND cmd --video)
  endif()
  if(pst_VIDEO_ON_FAILURE)
    list(APPEND cmd --video-on-failure)
  endif()
  foreach(item IN LISTS pst_ENV)
    list(APPEND cmd --env "${item}")
  endforeach()
  list(APPEND cmd -- "scenario=${pst_SCENARIO}")
  if(pst_MAP)
    list(APPEND cmd "map=${pst_MAP}")
  endif()
  list(APPEND cmd ${pst_ARGS})

  # The runner stops the scenario at TIMEOUT itself, within STOP_TIMEOUT_S (scenario_test.py,
  # 45 s), and pipx at INSTALL_TIMEOUT_S (scenario_env.py, 600 s), and the videos at
  # VIDEO_TIMEOUT_S (scenario_test.py, 300 s); this is the backstop.
  math(EXPR ctest_timeout "${pst_TIMEOUT} + 1005")
  ament_add_test(${name}
    COMMAND ${cmd}
    RESULT_FILE "${result_file}"
    TIMEOUT ${ctest_timeout}
  )
  set_tests_properties(${name} PROPERTIES LABELS "planning_scenario")
  if(pst_JOBS)
    # What it takes of ctest -j.
    set_tests_properties(${name} PROPERTIES PROCESSORS "${pst_JOBS}")
  endif()
endfunction()
