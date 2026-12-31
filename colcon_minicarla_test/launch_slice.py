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
"""Planners cut out of a real launch file, ticked as the scenario test's planners.

The launch file stays the one place the planners are described: which nodes, with which
parameters and remappings. A slice picks some of its nodes; this module reads the launch
file without starting anything, turns the picked nodes into components
(:class:`~colcon_minicarla_test.node_ticker.ComponentConfig`), loads them once to read
from the ROS graph what each one publishes and subscribes to, and from that decides

- the slice's inputs: topics a node of the slice reads and none publishes. The scenario's
  ground truth feeds those it can (odometry, objects, route, map, ...), a default message
  feeds a few more (an empty pointcloud, the operation mode), and the rest are reported;
- the slice's output: the trajectory it ends in;
- the order the planners run in each tick: upstream first, from the topics they share.

A node a launch file starts as a process (``<node>``) has intra-process comms off; it is
loaded the same way. A composable node keeps its ``use_intra_process_comms`` unless the
slice turns it off (Autoware's polled readers do not hear intra-process publications).

    slice_ = LaunchSlice(
        "autoware_core_planning", "autoware_core_planning.launch.xml",
        launch_arguments={"vehicle_param_file": ...},
        include=["path_generator", "behavior_velocity_planner", ...],
    )
    planner_config = slice_.planner_config(lanelet2_map_path)
"""

from __future__ import annotations

from array import array
from dataclasses import dataclass
from dataclasses import field
import logging
import os
from pathlib import Path
import re
import time
from typing import Any
from typing import Callable
from typing import Iterable
from typing import Mapping
from typing import Optional
from typing import Sequence

from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory

from .node_ticker import ComponentConfig
from .node_ticker import InputSource
from .node_ticker import NodeTickerConfig
from .node_ticker import parameter_args
from .interfaces import INPUT_TYPES
from .interfaces import OUTPUT_TYPES
from .interfaces import TickState
from .interfaces import TopicSpec

_LOG = logging.getLogger(__name__)

#: Carries a slice given on scenario_test's command line to the policy that runs it.
SLICE_ENV = "PLANNING_SCENARIO_SLICE"

#: Topics every node has; never a slice's input or output.
_INFRASTRUCTURE_TOPICS = frozenset({"/rosout", "/parameter_events", "/clock"})
#: The inputs the scenario's ground truth fills, by message type.
GROUND_TRUTH_INPUTS: dict[str, str] = {
    INPUT_TYPES[name]: name for name in ("odometry", "acceleration", "predicted_objects", "route")
}
TRAJECTORY_TYPE = OUTPUT_TYPES["trajectory"]


# -- reading the launch file -------------------------------------------------------------------


@dataclass
class LaunchNode:
    """A node as the launch file starts it, its substitutions performed."""

    package: str
    name: str
    namespace: str
    #: The executable (``<node exec=...>``); None for a composable node.
    executable: Optional[str] = None
    #: The component plugin; for an executable, read from its build (:func:`resolve_plugin`).
    plugin: Optional[str] = None
    parameter_args: list[str] = field(default_factory=list)
    remappings: list[tuple[str, str]] = field(default_factory=list)
    use_intra_process_comms: bool = False
    #: Why the launch file does not give all of it; an error only if a slice picks the node.
    error: Optional[str] = None

    @property
    def fully_qualified_name(self) -> str:
        return f"{self.namespace.rstrip('/')}/{self.name}"


class LaunchSliceError(RuntimeError):
    """The launch file or the slice cannot be turned into planners."""


def read_launch(
    package: str,
    launch_file: str,
    launch_arguments: Optional[Mapping[str, str]] = None,
    global_parameter_files: Sequence[str] = (),
) -> list[LaunchNode]:
    """Read every node the launch file would start, without starting anything.

    Arguments, groups, namespaces, includes and conditions are evaluated as ``ros2 launch``
    would. An argument whose default cannot be evaluated (a package that is not installed)
    is left unresolved: that is an error only for the nodes that use it.
    ``launch_arguments`` and ``global_parameter_files`` may hold launch substitutions, as in a
    launch file (``$(find-pkg-share my_package)/config/x.yaml``).

    ``global_parameter_files`` go to every node first, as Autoware's top-level launch gives
    them (``global_params``: the vehicle info) through autoware_global_parameter_loader.
    """
    from launch import LaunchContext
    from launch.launch_description_sources import AnyLaunchDescriptionSource

    path = launch_file
    if not os.path.isabs(path):
        path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    context = LaunchContext()
    for name, value in (launch_arguments or {}).items():
        context.launch_configurations[name] = _substitute(value, context)
    if global_parameter_files:
        context.launch_configurations["global_params"] = [
            _substitute(os.fspath(p), context) for p in global_parameter_files
        ]
    description = AnyLaunchDescriptionSource(path).get_launch_description(context)
    nodes: list[LaunchNode] = []
    _walk([description], context, nodes)
    return nodes


def _substitute(text: str, context: Any) -> str:
    if "$(" not in text:
        return text
    from launch.frontend import Parser
    from launch.frontend.parse_substitution import parse_substitution
    from launch.utilities import perform_substitutions

    # Registers the substitutions other packages add, find-pkg-share among them.
    Parser.load_launch_extensions()
    return perform_substitutions(context, parse_substitution(text))


class _Unresolved:
    """The value of a launch argument that cannot be evaluated: not a string, so using it raises."""


def _walk(entities: Iterable[Any], context: Any, nodes: list[LaunchNode]) -> None:
    from launch import Action
    from launch.actions import DeclareLaunchArgument
    from launch.actions import ExecuteProcess
    from launch.actions import SetLaunchConfiguration
    from launch.utilities import perform_substitutions
    from launch_ros.actions import ComposableNodeContainer
    from launch_ros.actions import LoadComposableNodes
    from launch_ros.actions import Node

    for entity in entities:
        if isinstance(entity, Action) and entity.condition is not None:
            if not entity.condition.evaluate(context):
                continue
        if isinstance(entity, (DeclareLaunchArgument, SetLaunchConfiguration)):
            try:
                entity.visit(context)
            except Exception as error:  # noqa: B902 (any substitution failure)
                name = entity.name
                if not isinstance(name, str):
                    name = perform_substitutions(context, name)
                _LOG.info("launch: argument %s is unresolved: %s", name, error)
                context.launch_configurations[name] = _Unresolved()
            continue
        if isinstance(entity, (ComposableNodeContainer, LoadComposableNodes)):
            # launch_ros has no public accessor for them.
            owner = (
                "ComposableNodeContainer"
                if isinstance(entity, ComposableNodeContainer)
                else "LoadComposableNodes"
            )
            for description in getattr(entity, f"_{owner}__composable_node_descriptions") or []:
                condition = description.condition()
                if condition is None or condition.evaluate(context):
                    nodes.append(_composable(description, context))
            continue
        if isinstance(entity, Node):
            node = _process_node(entity, context)
            if node is not None:
                nodes.append(node)
            continue
        if isinstance(entity, ExecuteProcess):
            _LOG.info("launch: skipping a process that is not a ROS node: %s", entity)
            continue
        children = entity.visit(context)
        if children:
            _walk(children, context, nodes)


def _process_node(action: Any, context: Any) -> Optional[LaunchNode]:
    from launch.utilities import perform_substitutions

    error: Optional[str] = None
    try:
        # What Node.execute() does first; the public way to it also starts the process.
        action._perform_substitutions(context)
    except Exception as failure:  # noqa: B902 (any substitution failure)
        unresolved = [
            n for n, v in context.launch_configurations.items() if isinstance(v, _Unresolved)
        ]
        error = f"{failure} (unresolved launch arguments: {unresolved})"
    try:
        namespace, _, name = action.node_name.rpartition("/")
    except RuntimeError:
        _LOG.warning("launch: skipping a node whose name cannot be evaluated: %s", error)
        return None
    node = LaunchNode(package="", name=name, namespace=namespace or "/", error=error)
    if error is None:
        node.package = perform_substitutions(context, action.node_package)
        node.executable = perform_substitutions(context, action.node_executable)
        # No public accessor for these.
        for argument, is_file in action._Node__expanded_parameter_arguments or []:
            node.parameter_args += ["--params-file" if is_file else "-p", argument]
        node.remappings = list(action.expanded_remapping_rules or [])
    return node


def _composable(description: Any, context: Any) -> LaunchNode:
    from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
    from rclpy.parameter import parameter_value_to_python

    request = get_composable_node_load_request(description, context)
    args: list[str] = []
    for parameter in request.parameters:
        args += parameter_args(parameter.name, parameter_value_to_python(parameter.value))
    ipc = any(
        p.name == "use_intra_process_comms" and parameter_value_to_python(p.value)
        for p in request.extra_arguments
    )
    return LaunchNode(
        package=request.package_name,
        plugin=request.plugin_name,
        name=request.node_name,
        namespace=request.node_namespace or "/",
        parameter_args=args,
        remappings=[tuple(rule.split(":=", 1)) for rule in request.remap_rules],
        use_intra_process_comms=ipc,
    )


_FACTORY = re.compile(rb"NodeFactoryTemplate<([A-Za-z_][A-Za-z0-9_:]*)>")


def resolve_plugin(package: str, executable: str) -> str:
    """Return the component an executable runs.

    ``rclcpp_components_register_node(... EXECUTABLE <exe>)`` builds an executable that loads
    its component by its ``NodeFactoryTemplate<plugin>`` class name; read it from the
    executable. A package that registers one component only needs no reading.
    """
    from ament_index_python.resources import get_resource

    content, _ = get_resource("rclcpp_components", package)
    registered = [line.split(";")[0] for line in content.splitlines() if line.strip()]
    if len(registered) == 1:
        return registered[0]
    binary = Path(get_package_prefix(package)) / "lib" / package / executable
    found = set(_FACTORY.findall(binary.read_bytes())) if binary.exists() else set()
    names = sorted(name.decode() for name in found if name.decode() in registered)
    if len(names) != 1:
        raise LaunchSliceError(
            f"{package}/{executable}: cannot tell which of its components {registered} it runs "
            f"(found {names}); name it in LaunchSlice(plugins={{'<node>': '<plugin>'}})"
        )
    return names[0]


# -- the slice ----------------------------------------------------------------------------------


@dataclass
class SliceReport:
    """What the slice reads, feeds and leaves out; logged at start and kept for the test."""

    nodes: list[str]
    execution_order: list[str]
    #: Slice inputs and what feeds them: a ground-truth input, a default, or None (nothing).
    inputs: dict[str, Optional[str]]
    output: str
    internal: list[str]
    cycles: list[str] = field(default_factory=list)

    def describe(self) -> str:
        fed = {t: s for t, s in self.inputs.items() if s}
        unfed = sorted(t for t, s in self.inputs.items() if not s)
        lines = [
            f"slice: {' -> '.join(self.execution_order)}",
            f"  output: {self.output}",
            *(f"  input {t} <- {s}" for t, s in sorted(fed.items())),
            *(f"  input {t} <- nothing (no ground truth for it)" for t in unfed),
        ]
        if self.cycles:
            lines.append(f"  cycles (read one tick late): {', '.join(self.cycles)}")
        return "\n".join(lines)


def _empty_pointcloud(tick: TickState) -> Any:
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Header

    return PointCloud2(header=Header(stamp=tick.stamp, frame_id="base_link"))


def _no_traffic_signals(tick: TickState) -> Any:
    from autoware_perception_msgs.msg import TrafficLightGroupArray

    return TrafficLightGroupArray(stamp=tick.stamp)


def _autonomous(tick: TickState) -> Any:
    from autoware_adapi_v1_msgs.msg import OperationModeState

    if not tick.first:
        return None
    return OperationModeState(
        stamp=tick.stamp,
        mode=OperationModeState.AUTONOMOUS,
        is_autoware_control_enabled=True,
        is_in_transition=False,
        is_stop_mode_available=True,
        is_autonomous_mode_available=True,
    )


#: The free space around the ego: as far as Autoware's own occupancy grid reaches.
_GRID_LENGTH_M = 150.0
_GRID_RESOLUTION_M = 0.5


def _free_space(tick: TickState) -> Any:
    from nav_msgs.msg import OccupancyGrid

    cells = int(_GRID_LENGTH_M / _GRID_RESOLUTION_M)
    grid = OccupancyGrid()
    grid.header.stamp = tick.stamp
    grid.header.frame_id = "map"
    grid.info.map_load_time = tick.stamp
    grid.info.resolution = _GRID_RESOLUTION_M
    grid.info.width = grid.info.height = cells
    grid.info.origin.position.x = tick.ego_pose.position.x - _GRID_LENGTH_M / 2
    grid.info.origin.position.y = tick.ego_pose.position.y - _GRID_LENGTH_M / 2
    grid.info.origin.position.z = tick.ego_pose.position.z
    grid.data = array("b", bytes(cells * cells))
    return grid


#: Makes the slice inputs no ground truth covers, by message type.
DEFAULT_INPUTS: dict[str, InputSource] = {
    "sensor_msgs/msg/PointCloud2": _empty_pointcloud,
    "autoware_perception_msgs/msg/TrafficLightGroupArray": _no_traffic_signals,
    "autoware_adapi_v1_msgs/msg/OperationModeState": _autonomous,
    "nav_msgs/msg/OccupancyGrid": _free_space,
}


def startup_message(type_name: str) -> Optional[Any]:
    """Make a slice input that is sent once, before the first tick; None if it is not one."""
    if type_name != "autoware_map_msgs/msg/MapProjectorInfo":
        return None
    from autoware_map_msgs.msg import MapProjectorInfo

    # The map loader publishes the map on it. map = Lanelet2 local_x/local_y.
    return MapProjectorInfo(projector_type=MapProjectorInfo.LOCAL)


def lanelet2_map_loader(lanelet2_map_path: str) -> ComponentConfig:
    """Autoware's Lanelet2 map loader: publishes the scenario's map as ``/map/vector_map``."""
    return ComponentConfig(
        package="autoware_map_loader",
        plugin="autoware::map_loader::Lanelet2MapLoaderNode",
        name="lanelet2_map_loader",
        namespace="/map",
        executor="/map/lanelet2_map_loader",
        parameter_files=[
            os.path.join(
                get_package_share_directory("autoware_map_loader"),
                "config",
                "lanelet2_map_loader.param.yaml",
            )
        ],
        parameters={
            "lanelet2_map_path": lanelet2_map_path,
            "enable_selected_map_loading": False,
            "lanelet2_map_metadata_path": "",
        },
        use_intra_process_comms=False,
        # Its publisher is created when the projector info arrives.
        late_topics={"/map/vector_map": INPUT_TYPES["vector_map"]},
    )


@dataclass
class LaunchSlice:
    """Some nodes of a launch file, as the planners of a scenario test."""

    package: str
    launch_file: str
    launch_arguments: Mapping[str, str] = field(default_factory=dict)
    #: Parameter files every node gets first, as from the top-level launch (``global_params``).
    global_parameter_files: Sequence[str] = ()
    #: Node names (or fully qualified names) to keep; None: every node of the launch file.
    include: Optional[Sequence[str]] = None
    exclude: Sequence[str] = ()
    #: Per node: remappings that override the launch file's (e.g. to bypass a cut-out node).
    rewire: Mapping[str, Mapping[str, str]] = field(default_factory=dict)
    #: Per node: parameters that override the launch file's.
    parameters: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    #: Per node: the plugin, where it cannot be read from the executable.
    plugins: Mapping[str, str] = field(default_factory=dict)
    #: The trajectory topic the slice ends in; None: the one trajectory no node of it reads.
    output_topic: Optional[str] = None
    #: Nodes outside the launch file that provide inputs (built from the scenario's map).
    providers: Callable[[str], Sequence[ComponentConfig]] = lambda path: [lanelet2_map_loader(path)]
    default_inputs: Mapping[str, InputSource] = field(default_factory=lambda: dict(DEFAULT_INPUTS))
    discovery_timeout_s: float = 10.0
    report: Optional[SliceReport] = None
    #: The slice's components and their endpoints, kept for the next scenario of a batch.
    _loaded: Optional[tuple[list[ComponentConfig], Endpoints]] = field(default=None, repr=False)

    # -- building -----------------------------------------------------------------------

    def components(self) -> list[ComponentConfig]:
        """Turn the slice's nodes into components, each on an executor of its own."""
        nodes = read_launch(
            self.package, self.launch_file, self.launch_arguments, self.global_parameter_files
        )
        picked = [n for n in nodes if self._picked(n)]
        if self.include is not None:
            missing = [
                i
                for i in self.include
                if not any(i in (n.name, n.fully_qualified_name) for n in picked)
            ]
            if missing:
                raise LaunchSliceError(
                    f"{self.launch_file} starts no node named {missing}; "
                    f"it starts {[n.fully_qualified_name for n in nodes]}"
                )
        components = []
        for node in picked:
            if node.error is not None:
                raise LaunchSliceError(
                    f"{self.launch_file}: cannot evaluate {node.fully_qualified_name}: {node.error}"
                )
            plugin = self.plugins.get(node.name) or node.plugin
            if plugin is None:
                plugin = resolve_plugin(node.package, node.executable or "")
            components.append(
                ComponentConfig(
                    package=node.package,
                    plugin=plugin,
                    name=node.name,
                    namespace=node.namespace,
                    executor=node.fully_qualified_name,
                    launch_parameter_args=node.parameter_args,
                    launch_remappings=node.remappings,
                    remappings=dict(self.rewire.get(node.name, {})),
                    parameters=dict(self.parameters.get(node.name, {})),
                    use_intra_process_comms=node.use_intra_process_comms,
                )
            )
        return components

    def _picked(self, node: LaunchNode) -> bool:
        names = (node.name, node.fully_qualified_name)
        if any(name in self.exclude for name in names):
            return False
        return self.include is None or any(name in self.include for name in names)

    def planner_config(self, lanelet2_map_path: str) -> NodeTickerConfig:
        """Load the slice once to read its topics, then describe it as the test's planners."""
        providers = list(self.providers(lanelet2_map_path))
        if self._loaded is None:
            components = self.components()
            self._loaded = (
                components,
                discover_endpoints([*providers, *components], self.discovery_timeout_s),
            )
        components, endpoints = self._loaded
        config, self.report = plan_slice(
            providers, components, endpoints, self.output_topic, self.default_inputs
        )
        _LOG.info("%s", self.report.describe())
        return config


# -- the graph ----------------------------------------------------------------------------------


Endpoints = dict[str, tuple[dict[str, list[str]], dict[str, list[str]]]]


def discover_endpoints(components: Sequence[ComponentConfig], timeout_s: float) -> Endpoints:
    """Load the components once and read each one's publishers and subscriptions."""
    from colcon_minicarla_test import _native as native

    context = native.Context(["colcon_minicarla_test_slice_discovery"])
    try:
        executor = native.SingleThreadedExecutor(context)
        io = native.IoNode(context, "planning_slice_discovery")
        executor.add_node(io.node_base())
        loader = native.ComponentLoader(context, "planning_slice_discovery_container")
        for component in components:
            try:
                loader.load(
                    executor,
                    component.package,
                    component.plugin,
                    component.name,
                    component.namespace,
                    component.ros_arguments(),
                    component.use_intra_process_comms,
                )
            except RuntimeError as error:
                raise LaunchSliceError(
                    f"cannot load {component.fully_qualified_name} ({component.plugin}): {error}"
                ) from error
        # The graph is local to the process, but it settles over a few rounds.
        deadline = time.monotonic() + timeout_s
        previous: Optional[Endpoints] = None
        while True:
            executor.spin_some(0.01)
            current = {
                c.fully_qualified_name: _strip(
                    io.node_endpoints(c.name, _namespace(c.fully_qualified_name))
                )
                for c in components
            }
            settled = all(pubs or subs for pubs, subs in current.values())
            if (settled and current == previous) or time.monotonic() > deadline:
                break
            previous = current
            time.sleep(0.05)
        loader.unload_all()
        for c in components:
            for topic, type_name in c.late_topics.items():
                current[c.fully_qualified_name][0].setdefault(topic, [type_name])
        return current
    finally:
        context.shutdown()


def _namespace(fully_qualified_name: str) -> str:
    return fully_qualified_name.rsplit("/", 1)[0] or "/"


def _strip(endpoints: Any) -> tuple[dict[str, list[str]], dict[str, list[str]]]:
    pubs, subs = endpoints
    keep = lambda t: t not in _INFRASTRUCTURE_TOPICS  # noqa: E731
    return (
        {t: list(v) for t, v in pubs.items() if keep(t)},
        {t: list(v) for t, v in subs.items() if keep(t)},
    )


def plan_slice(
    providers: Sequence[ComponentConfig],
    components: Sequence[ComponentConfig],
    endpoints: Endpoints,
    output_topic: Optional[str],
    default_inputs: Mapping[str, InputSource],
) -> tuple[NodeTickerConfig, SliceReport]:
    """Decide the slice's inputs, output and execution order from its nodes' endpoints."""
    everything = [*providers, *components]
    published: dict[str, str] = {}
    for c in everything:
        for topic, types in endpoints[c.fully_qualified_name][0].items():
            published.setdefault(topic, types[0])
    read: dict[str, str] = {}
    for c in everything:
        for topic, types in endpoints[c.fully_qualified_name][1].items():
            read.setdefault(topic, types[0])

    # Inputs: read by the slice, published by none of it.
    inputs: dict[str, TopicSpec] = {}
    input_sources: dict[str, InputSource] = {}
    input_copies: dict[str, str] = {}
    startup_inputs: dict[str, Any] = {}
    fed_by: dict[str, Optional[str]] = {}
    for topic, type_name in sorted(read.items()):
        if topic in published:
            continue
        # Reliable and transient local: compatible with every subscriber's QoS, and a
        # message sent once (the operation mode) still reaches a late reader.
        spec = TopicSpec(topic, _message(type_name), depth=1, transient_local=True)
        field_name = GROUND_TRUTH_INPUTS.get(type_name)
        if field_name is not None:
            if field_name not in inputs:
                inputs[field_name] = spec
            else:
                name = _input_name(topic)
                inputs[name] = spec
                input_copies[name] = field_name
            fed_by[topic] = f"ground truth ({field_name})"
        elif type_name in default_inputs:
            name = _input_name(topic)
            inputs[name] = spec
            input_sources[name] = default_inputs[type_name]
            fed_by[topic] = f"default {type_name.rsplit('/', 1)[-1]}"
        elif (message := startup_message(type_name)) is not None:
            name = _input_name(topic)
            inputs[name] = spec
            startup_inputs[name] = message
            fed_by[topic] = f"{type_name.rsplit('/', 1)[-1]} (once, before the first tick)"
        else:
            fed_by[topic] = None

    # Output: the trajectory the slice ends in.
    terminal = sorted(
        t
        for t, ty in published.items()
        if ty == TRAJECTORY_TYPE and t not in read and "/debug/" not in t
    )
    if output_topic is None:
        if "/planning/trajectory" in terminal:
            output_topic = "/planning/trajectory"
        elif len(terminal) == 1:
            output_topic = terminal[0]
        else:
            raise LaunchSliceError(
                f"the slice ends in {len(terminal)} trajectories {terminal}; "
                "name one with output_topic (or rewire a cut-out node)"
            )
    elif output_topic not in published:
        raise LaunchSliceError(f"no node of the slice publishes {output_topic}")

    order, cycles = _execution_order(everything, endpoints)
    config = NodeTickerConfig(
        components=everything,
        execution_order=order,
        inputs=inputs,
        outputs={"trajectory": TopicSpec(output_topic, _message(TRAJECTORY_TYPE))},
        input_copies=input_copies,
        input_sources=input_sources,
        startup_inputs=startup_inputs,
    )
    report = SliceReport(
        nodes=[c.fully_qualified_name for c in components],
        execution_order=order,
        inputs=fed_by,
        output=output_topic,
        internal=sorted(t for t in read if t in published),
        cycles=cycles,
    )
    return config, report


def _execution_order(
    components: Sequence[ComponentConfig], endpoints: Endpoints
) -> tuple[list[str], list[str]]:
    """Upstream first (by the topics the nodes share); launch order breaks ties and cycles."""
    names = [c.fully_qualified_name for c in components]
    upstream: dict[str, set[str]] = {n: set() for n in names}
    for reader in names:
        for topic in endpoints[reader][1]:
            for writer in names:
                if writer != reader and topic in endpoints[writer][0]:
                    upstream[reader].add(writer)
    order: list[str] = []
    cycles: list[str] = []
    remaining = list(names)
    while remaining:
        ready = [n for n in remaining if upstream[n] <= set(order)]
        if not ready:
            # A cycle: run the earliest in launch order; it reads the rest one tick late.
            ready = [remaining[0]]
            cycles.append(remaining[0])
        order.append(ready[0])
        remaining.remove(ready[0])
    return order, cycles


def _input_name(topic: str) -> str:
    name = topic.strip("/").replace("/", "__")
    # The names of the ground truth's inputs are taken.
    return f"{name}__topic" if name in GROUND_TRUTH_INPUTS.values() else name


def _message(type_name: str) -> type:
    from rosidl_runtime_py.utilities import get_message

    return get_message(type_name)
