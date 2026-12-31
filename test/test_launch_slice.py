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
"""Reading a launch file and planning a slice of it (no planner is loaded)."""

import os

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from colcon_minicarla_test.node_ticker import ComponentConfig
from colcon_minicarla_test.ground_truth import make_pose
from colcon_minicarla_test.interfaces import TickState
from colcon_minicarla_test.launch_slice import DEFAULT_INPUTS
from colcon_minicarla_test.launch_slice import LaunchSlice
from colcon_minicarla_test.launch_slice import LaunchSliceError
from colcon_minicarla_test.launch_slice import plan_slice
from colcon_minicarla_test.launch_slice import read_launch
import pytest

LAUNCH = os.path.join(os.path.dirname(__file__), "launch", "slice_test.launch.xml")
TRAJECTORY = "autoware_planning_msgs/msg/Trajectory"
PATH = "autoware_planning_msgs/msg/Path"
ODOMETRY = "nav_msgs/msg/Odometry"


def _names(nodes):
    return [n.fully_qualified_name for n in nodes]


def test_read_launch_evaluates_namespaces_remaps_and_conditions():
    nodes = read_launch("colcon_minicarla_test", LAUNCH)
    assert _names(nodes) == [
        "/planning/upstream",
        "/planning/motion/downstream",
        "/planning/uses_missing",
    ]
    upstream, downstream = nodes[0], nodes[1]
    assert (upstream.package, upstream.executable) == ("colcon_minicarla_test", "upstream_exe")
    assert upstream.remappings == [("~/output/echo", "/test/chain")]
    assert downstream.remappings == [("~/input/value", "/test/chain")]
    assert not upstream.use_intra_process_comms  # a process: rclcpp's default
    # <param name= value=> become a parameter file, as ros2 launch passes them.
    assert upstream.parameter_args[0] == "--params-file"


def test_read_launch_arguments_and_global_params(tmp_path):
    global_params = tmp_path / "vehicle.param.yaml"
    global_params.write_text("/**:\n  ros__parameters:\n    wheel_radius: 0.4\n")
    nodes = read_launch(
        "colcon_minicarla_test",
        LAUNCH,
        {"topic_prefix": "/other", "with_extra": "true"},
        [str(global_params)],
    )
    assert "/planning/extra" in _names(nodes)
    assert nodes[0].remappings == [("~/output/echo", "/other/chain")]
    assert nodes[0].parameter_args[:2] == ["--params-file", str(global_params)]


def test_an_argument_that_cannot_be_evaluated_only_fails_its_users():
    nodes = {n.name: n for n in read_launch("colcon_minicarla_test", LAUNCH)}
    assert nodes["upstream"].error is None
    assert "needs_missing_package" in nodes["uses_missing"].error
    with pytest.raises(LaunchSliceError, match="uses_missing.*needs_missing_package"):
        LaunchSlice("colcon_minicarla_test", LAUNCH, include=["uses_missing"]).components()


def test_arguments_take_launch_substitutions():
    nodes = read_launch(
        "colcon_minicarla_test", LAUNCH, {"topic_prefix": "$(find-pkg-share colcon_minicarla_test)"}
    )
    prefix = get_package_share_directory("colcon_minicarla_test")
    assert nodes[0].remappings == [("~/output/echo", f"{prefix}/chain")]


def _component(name, namespace="/planning"):
    return ComponentConfig(
        package="p", plugin="p::N", name=name, namespace=namespace, executor=f"{namespace}/{name}"
    )


def _endpoints(**nodes):
    return {f"/planning/{name}": spec for name, spec in nodes.items()}


def test_plan_slice_inputs_output_and_order():
    # Declared out of order: the order comes from the topics, not the list.
    components = [_component("smoother"), _component("behavior")]
    endpoints = _endpoints(
        behavior=(
            {"/path": [PATH]},
            {
                "/odom": [ODOMETRY],
                "/pointcloud": ["sensor_msgs/msg/PointCloud2"],
                "/steering": ["autoware_vehicle_msgs/msg/SteeringReport"],
            },
        ),
        smoother=(
            {"/planning/trajectory": [TRAJECTORY], "/debug/x": [TRAJECTORY]},
            {"/path": [PATH], "/odom": [ODOMETRY]},
        ),
    )
    config, report = plan_slice([], components, endpoints, None, DEFAULT_INPUTS)
    assert config.execution_order == ["/planning/behavior", "/planning/smoother"]
    assert {k: v.topic for k, v in config.inputs.items()} == {
        "odometry": "/odom",
        "pointcloud": "/pointcloud",
    }
    assert config.inputs["odometry"].transient_local  # reaches any subscriber QoS
    assert list(config.input_sources) == ["pointcloud"]
    assert config.outputs["trajectory"].topic == "/planning/trajectory"
    assert report.inputs["/steering"] is None  # reported, not fed
    assert report.internal == ["/path"]


def test_every_topic_of_a_ground_truth_type_is_fed():
    endpoints = _endpoints(
        a=({"/planning/trajectory": [TRAJECTORY]}, {"/odom_a": [ODOMETRY], "/odom_b": [ODOMETRY]})
    )
    config, report = plan_slice([], [_component("a")], endpoints, None, DEFAULT_INPUTS)
    assert config.inputs["odometry"].topic == "/odom_a"
    assert config.inputs["odom_b"].topic == "/odom_b"
    assert config.input_copies == {"odom_b": "odometry"}
    assert report.inputs["/odom_b"] == "ground truth (odometry)"


def test_a_topic_named_like_a_ground_truth_input_has_its_own_name():
    endpoints = _endpoints(
        a=({"/planning/trajectory": [TRAJECTORY]}, {"/a": [ODOMETRY], "/odometry": [ODOMETRY]})
    )
    config, _ = plan_slice([], [_component("a")], endpoints, None, DEFAULT_INPUTS)
    assert sorted(spec.topic for spec in config.inputs.values()) == ["/a", "/odometry"]


def test_the_map_projector_info_is_sent_before_the_first_tick():
    info = "autoware_map_msgs/msg/MapProjectorInfo"
    endpoints = _endpoints(
        a=({"/planning/trajectory": [TRAJECTORY]}, {"/map/map_projector_info": [info]})
    )
    config, _ = plan_slice([], [_component("a")], endpoints, None, DEFAULT_INPUTS)
    assert config.inputs["map__map_projector_info"].topic == "/map/map_projector_info"
    assert config.startup_inputs["map__map_projector_info"].projector_type == "Local"
    assert not config.input_sources


def test_the_default_occupancy_grid_is_free_space_around_the_ego():
    tick = TickState(Time(sec=3), False, make_pose(100.0, -20.0, 1.0, (0.0, 0.0, 0.0, 1.0)))
    grid = DEFAULT_INPUTS["nav_msgs/msg/OccupancyGrid"](tick)
    assert len(grid.data) == grid.info.width * grid.info.height and not any(grid.data)
    length = grid.info.width * grid.info.resolution
    assert grid.info.origin.position.x + length / 2 == 100.0
    assert grid.info.origin.position.y + length / 2 == -20.0


def test_plan_slice_needs_one_trajectory():
    components = [_component("a"), _component("b")]
    endpoints = _endpoints(a=({"/ta": [TRAJECTORY]}, {}), b=({"/tb": [TRAJECTORY]}, {}))
    with pytest.raises(LaunchSliceError, match="2 trajectories"):
        plan_slice([], components, endpoints, None, DEFAULT_INPUTS)
    config, _ = plan_slice([], components, endpoints, "/tb", DEFAULT_INPUTS)
    assert config.outputs["trajectory"].topic == "/tb"


def test_plan_slice_breaks_a_cycle_in_launch_order():
    components = [_component("a"), _component("b")]
    endpoints = _endpoints(
        a=({"/x": [PATH], "/planning/trajectory": [TRAJECTORY]}, {"/y": [PATH]}),
        b=({"/y": [PATH]}, {"/x": [PATH]}),
    )
    config, report = plan_slice([], components, endpoints, None, DEFAULT_INPUTS)
    assert config.execution_order == ["/planning/a", "/planning/b"]
    assert report.cycles == ["/planning/a"]
