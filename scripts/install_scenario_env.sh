#!/usr/bin/env bash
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

# Install the scenario environment: the scenario framework with mini-carla, and
# Autoware's evaluation scenarios, in a virtual environment on the ROS Python.
#
#   ros2 run colcon_minicarla_test install_scenario_env.sh [<venv directory>]
#
# The tests look for it in ~/.local/share/colcon_minicarla_test/venv, the default;
# for another directory, set AUTOWARE_PLANNING_SCENARIO_PYTHON=<directory>/bin/python.
#
# EVAL_SCENARIOS  the scenario package, a pip requirement; it pins the framework

set -euo pipefail

: "${EVAL_SCENARIOS:=stop-sign-scenario @ git+https://github.com/autowarefoundation/autoware_eval_scenarios@fccf949031b13df219eb5d2e85d566dad8ee258f}"
venv="${1:-${HOME}/.local/share/colcon_minicarla_test/venv}"

# The planners load into this Python, so it has to be the one ROS was built for;
# --system-site-packages keeps what ROS's Python packages import (yaml, numpy, ...).
python3 -m venv --system-site-packages "${venv}"
# ROS's setup scripts put its site-packages on PYTHONPATH: pip must not count them
# as installed in the venv.
env -u PYTHONPATH "${venv}/bin/python" -m pip install --upgrade "autoware-carla-scenario[map]" "${EVAL_SCENARIOS}"
echo "scenario environment: ${venv}"
