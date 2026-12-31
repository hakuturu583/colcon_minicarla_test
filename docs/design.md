# Design

`colcon_minicarla_test` runs Autoware planners, as the stock composable nodes they are,
inside a scenario test's Python process, and steps them one tick at a time against a
simulated world. A closed-loop scenario test then drives the ego with the planners' own
trajectory and judges the run with the scenario framework's evaluators.

## Purpose / Use cases

- Closed-loop scenario tests for a planner (or a chain of planners) in the planner's own
  package, or for a launch file in its launch package, registered with one CMake call and run by `colcon test`.
- Open-loop tick-by-tick tests from pytest: build the inputs, `tick()`, check the outputs.
- Deterministic runs: no background thread spins a planner, time is simulated (for wall timers
  too), and a tick returns only after every planner has handled the inputs of that tick.

## Design

```text
 scenario process (the scenario environment: a venv on the ROS Python)
 ┌──────────────────────────────────────────────────────────────────────────────────────┐
 │ autoware_carla_scenario runner (Hydra config, mini-carla / CARLA, evaluators)        │
 │   └─ carla_driver ego, transport=direct                                              │
 │        └─ driver.policy = the launch file slice of the CMake call, or POLICY       │
 │             PlanningScenarioDriver (colcon_minicarla_test.carla_scenario)        │
 │               ground truth ─► NodeTicker.tick() ─► TickOutput              │
 │                                                  │                     │             │
 │               timed poses (rig frame) ◄──────────┼─────── trajectory ◄─┘             │
 │                                                  ▼                                   │
 │   _native (pybind11)                                                        │
 │     rclcpp default Context ─ ComponentManager (factories only, no services)          │
 │     SingleThreadedExecutor per planner group ─ spin_all() only when tick() asks      │
 │     IoNode: GenericPublisher / GenericSubscription (CDR bytes from rclpy.serialization)│
 └──────────────────────────────────────────────────────────────────────────────────────┘
```

Everything is stock ROS 2: `rclcpp_components::ComponentManager` builds the nodes from their
`rclcpp_components` registrations (`get_component_resources` + `create_component_factory`,
the same calls its `LoadNode` service makes) and `rclcpp::executors::SingleThreadedExecutor`
runs them. There is no custom container, scheduler, service or message; the executor is a subclass
only to reach `rclcpp::Executor::execute_subscription` and `execute_timer`, which are protected.

### One tick

`NodeTicker.tick(stamp, messages)`:

1. stops at every moment since the last tick at which a timer of a planner is due. It moves time
   there, runs the planners as in step 4, and looks for the next one. A 100 Hz timer runs five
   times in a 20 Hz tick, each time with its own `now()`, on the inputs of the last tick;
2. moves time to `stamp`: publishes `/clock` (`rosgraph_msgs/Clock`) and has every planner
   handle it before anything else runs, so no callback sees the time of the last tick. A planner
   that does not get it is an error. Every planner runs with `use_sim_time:=true`, and the
   components are built with `use_clock_thread(false)`;
3. publishes every message given, then waits until every reliable subscriber acknowledged
   it (`wait_for_all_acked`): when the planners run, the inputs are in their queues;
4. runs each executor in `execution_order` (a planner group per executor, so a downstream planner
   sees what its upstream published in the same tick): first the messages waiting, then the
   timers due, and again until nothing is left; node by node, in the order each made them.
   `spin_all` alone would run a due timer before the messages it works on, and callbacks that are
   ready together in any order. It only gets the rest: services, intra-process messages, events;
5. spins the I/O executor and returns the latest message of every output, with which of
   them were updated in this tick (`TickOutput.updated()`, `age()`).

Wall timers (`create_wall_timer`, or any timer on a steady clock) run on the same time. An
`rcl_clock_t` holds the function that reads it, and `Executor::step_wall_timers` puts one there that
returns the time the test has set. Only the timers' clocks are changed: they stand still until the
first tick, which is their time 0.

Before the first tick, with no `/clock` yet, `NodeTickerConfig.startup_inputs` are delivered and
handled the same way: the map projector info, on which the map loader publishes the map. A
planner that subscribes to both the map and its trigger (motion_velocity_planner) handles two
messages waiting in one spin in an order rclcpp does not define; with the map in the first tick,
it planned in that tick in some runs and in the next one in others.

Nothing runs between ticks: `test_no_tick_no_work` checks that a planner whose timer is due
publishes nothing until the next `tick()`.

### Messages between Python and C++

Inputs and outputs cross the boundary as CDR bytes: `rclpy.serialization.serialize_message`
on the Python side and `rclcpp::GenericPublisher` / `GenericSubscription` on the C++ side. A
new message type needs no binding.

### Ground truth

`colcon_minicarla_test.ground_truth` turns simulator state into what Autoware's
upstream stack would publish:

| Input                | Type                                              | From                                                         |
| -------------------- | ------------------------------------------------- | ------------------------------------------------------------ |
| `/clock`             | `rosgraph_msgs/Clock`                             | the tick's sim time                                          |
| `odometry`           | `nav_msgs/Odometry` (`map`→`base_link`)           | the ego pose (rear axle), velocity in `base_link`            |
| `acceleration`       | `geometry_msgs/AccelWithCovarianceStamped`        | the ego's acceleration                                       |
| `predicted_objects`  | `autoware_perception_msgs/PredictedObjects`       | every other actor; constant-velocity path, uuid5 of actor id |
| `vector_map`         | `autoware_map_msgs/LaneletMapBin`                 | Autoware's own `map_loader` component, from the scenario map |
| `map_projector_info` | `autoware_map_msgs/MapProjectorInfo`              | `LOCAL` (map = Lanelet2 `local_x`/`local_y`)                 |
| `route`              | `autoware_planning_msgs/LaneletRoute`             | the scenario's route, map-matched onto the Lanelet2 map      |
| `traffic_signals`    | `autoware_perception_msgs/TrafficLightGroupArray` | empty (not yet mapped, see limits)                           |

The map frame is the Lanelet2 map's local frame. The scenario framework's own local frame is
the OpenDRIVE frame; `map = local + (MapManager.mgrs_offset, MapManager.z_offset)`.

### Where the map comes from

`MAP_SOURCE` (`ScenarioDriverConfig.map_source`) picks the Lanelet2 map the planners load and routes are
matched on:

- `"scenario"` (default): the file the scenario's `MapManager` loaded, in its own frame
  (the offset above).
- `"map_set"`: the map set the scenario framework writes under `driver.map_dir` at scenario
  start (`ctx.map`): the world's OpenDRIVE converted to Lanelet2 by roadgen, or
  `driver.lanelet2_path` copied. roadgen writes it in the OpenDRIVE frame, so the offset is 0. The planners start on the first tick, when the set is known. This is the source for a
  map that is only an OpenDRIVE file; the scenario framework then places the scenario on the
  same roadgen conversion (its `MapManager` with no `map.lanelet2_path`), so the planners,
  the route and the conditions all read one map.

```bash
python3 -m colcon_minicarla_test.scenario_test --name stop_sign_on_opendrive \
  --output-dir <out> --map-source map_set \
  --launch-package <package> --launch-file <file> --exclude-node mission_planner \
  -- scenario=... map=... map.lanelet2_path=null driver.map_dir=<dir>
```

The scenario environment needs roadgen 0.47.2 or later for it (`autoware-carla-scenario[map]`).

### Following the plan

The planned `Trajectory` (from the point nearest the ego on, since a planner's trajectory
starts `backward_path_length` behind it) becomes poses at the times its speeds reach them,
resampled at 0.1 s; at the first stop point it ends and holds the pose. The scenario
framework's trajectory follower tracks it (`driver.control.longitudinal_controller:
time_indexed`).

## PoC findings

Each one has a test in `test/test_native.py` or was found by the closed-loop run.

| #   | Finding                                                                                                                                                                                                        | Consequence                                                                                       |
| --- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------- |
| 1   | `ComponentManager`'s public `get_component_resources` + `create_component_factory` build components without its services.                                                                                      | The stock manager, no services, no container process.                                             |
| 2   | `tf2_ros::TransformListener` (behavior_velocity_planner) uses the global default context.                                                                                                                      | The binding initialises the default context; one ticker per process at a time.                    |
| 3   | A timer on sim time fires once when `/clock` passes it, however many periods went by; the first tick fires every overdue timer.                                                                                  | Time stops at each deadline between two ticks (`test_timers_run_at_their_own_times_between_ticks`). |
| 4   | An RMW (generic) publisher reaches a polled `take()` subscriber even when the planner has intra-process comms on.                                                                                              | Test inputs work for every planner.                                                               |
| 5   | Planner → planner over intra-process comms into a polled reader (`InterProcessPollingSubscriber`) delivers nothing.                                                                                            | Such planners load with `use_intra_process_comms=False` (`test_planner_to_polled_planner`).       |
| 6   | ROS's setup scripts put the ROS site-packages ahead of a venv's.                                                                              | The runner starts `<venv>/bin/python -m ...` with the venv's site-packages first on `PYTHONPATH`. |
| 7   | simple-lanelet2 (the scenario framework's Lanelet2 wheel) and ROS's `liblanelet2_core.so` load side by side in one process.                                                                                    | The planners and the scenario's Lanelet2 queries share the process.                               |
| 8   | The driver contract carries timed poses only; the framework's default `pid` follower re-derives speeds and stalls on a 0.25 m/s engage profile. `time_indexed` follows the poses' timing.                      | `+planning_test=default` selects `time_indexed`; see "Proposed framework extension".              |
| 9   | On mini-carla, the MKZ in first gear does not pull away at the default `throttle_deadband` of 0.3.                                                                                                             | `+planning_test=default` uses 0.4.                                                                |
| 10  | A plugin built from a newer source tree than the binaries it loads into (stop_line 1.10.0 into a 1.9.0 behavior_velocity_planner) breaks loading of a later component in the same process (velocity_smoother). | Build a planner chain from one source tree (as AWF CI does).                                      |
| 11  | A node that owns its plugins' loader (mission_planner up to Autoware Core 1.9) unloads their library in its destructor, before the base `Node` releases the weak pointers to the subscriptions the plugins made: a crash on closing.    | `ComponentLoader` keeps every loaded library until all its nodes are gone (`test_a_node_that_unloads_its_plugin_is_closed`). |
| 12  | A node still alive when the default context is initialised again crashes, and a second shutdown of a closed `Context` ends the next ticker's: both happened when a closed ticker was still referenced.        | `NodeTicker.close()` lets go of every node, and `Context` shuts down once.                        |
| 13  | `spin_all` may run a subscription in a callback group of its own ahead of the `/clock` one: it saw the time of the last tick.                                                                                     | `/clock` is handled on its own, first (`test_an_input_is_handled_at_the_ticks_time`).             |
| 14  | `rclcpp::Executor` keeps its subscriptions and timers in maps keyed by address: those ready together run in an order that differs between runs.                                                               | `Executor::run_ready` runs them in the order they were made (`test_the_machines_speed_does_not_matter`). |

## Per-planner I/O

| Planner (component)                                                | Inputs                                                                                                                                                                                     | Outputs                             | Trigger                     |
| ------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ----------------------------------- | --------------------------- |
| `autoware::map_loader::Lanelet2MapLoaderNode`                      | `/map/map_projector_info` (transient local)                                                                                                                                                | `/map/vector_map` (transient local) | callback                    |
| `autoware::path_generator::PathGenerator`                          | polled: `~/input/route`, `~/input/vector_map`, `~/input/odometry`                                                                                                                          | `~/output/path` (`PathWithLaneId`)  | 10 Hz timer (`planning_hz`) |
| `autoware::behavior_velocity_planner::BehaviorVelocityPlannerNode` | callback: `~/input/path_with_lane_id`; polled: accel, dynamic objects, no-ground pointcloud, odometry, traffic signals, occupancy grid, vector map, external velocity limit; TF (listener) | `~/output/path` (`Path`)            | callback on the path        |
| `autoware::planning_topic_converter::PathToTrajectory`             | `input_topic`                                                                                                                                                                              | `output_topic` (`Trajectory`)       | callback                    |
| `autoware::velocity_smoother::VelocitySmootherNode`                | callback: `~/input/trajectory`; `/localization/kinematic_state`, acceleration, external velocity limit, operation mode state                                                               | `/planning/trajectory`              | callback on the trajectory  |

## Inputs / Outputs / API

### Tick by tick (pytest)

```python
from colcon_minicarla_test import ComponentConfig, NodeTicker, NodeTickerConfig

config = NodeTickerConfig(
    components=[ComponentConfig(package="autoware_path_generator",
                                plugin="autoware::path_generator::PathGenerator",
                                name="path_generator", executor="path_generator",
                                parameter_files=[...], remappings={...},
                                use_intra_process_comms=False)],
    execution_order=["path_generator"],
    inputs={"odometry": "/localization/kinematic_state", ...},
    outputs={"path_with_lane_id": "/planning/path_with_lane_id"},
)
with NodeTicker(config) as ticker:
    out = ticker.tick(0.05, odometry=..., route=..., vector_map=...)
    assert out.updated("path_with_lane_id")
    path = out["path_with_lane_id"]
```

It is not only for planners: any composable node can be ticked. The names of `INPUT_TYPES` and
`OUTPUT_TYPES` (Autoware's planning topics) need no more than a topic; any other name takes a
`TopicSpec("/topic", MessageType)`.

A topic can carry several messages a tick, each of which counts: the CAN frames of a vehicle
interface, say. Give a list as the input, published in its order, and read
`out.all("<name>")`, every message received since the last tick, oldest first. Both need a
`TopicSpec.depth`, and a queue in the node, that holds them all.

`pytest_plugins = ["colcon_minicarla_test.fixtures"]` adds the `node_ticker` and
`planning_scenario` fixtures.

### Closed loop (CMake)

`package.xml`:

```xml
<test_depend>colcon_minicarla_test</test_depend>
```

`CMakeLists.txt`, in `if(BUILD_TESTING)`:

```cmake
add_planning_scenario_test(rule_based_stop_sign
  SCENARIO stop_sign
  GATE
  MAP town10hd_opt
  LAUNCH_FILE planning.launch.xml
  LAUNCH_ARGS is_simulation:=true
  GLOBAL_PARAM_FILES
    "$(find-pkg-share sample_vehicle_description)/config/vehicle_info.param.yaml"
  EXCLUDE_NODES mission_planner  # the scenario gives the route
  TIMEOUT 300
)
```

The options say what to cut out of the launch file (next section). Planners that are not in a
launch file are built in Python instead: `POLICY <module>:<factory>` names a function of
`test/scenario/<module>.py` that returns a `PlanningScenarioDriver`, from a `NodeTickerConfig`
factory that is given the scenario's Lanelet2 map path, or from a `LaunchSlice` with the options
CMake does not have (`plugins`, `providers`, `default_inputs`).
The test writes a JUnit result (`<name>.xunit.xml`) and, in
`build/<pkg>/planning_scenario/<name>/`, the scenario's result JSON, a per-tick planner
record (`planning.jsonl`: what updated, spin time per planner, the plan's speeds) and a
`summary.json`.

A sweep runs as a batch: pass `--multirun` and a pattern as the scenario
(`SCENARIO <name>* ARGS --multirun` runs the cases of the scenario's own sweep). The batch writes to `batch/` under the output directory, and the test
reads its `batch_results.json`. It passes when there is at least one case and every case
passes. The JUnit result has one `<testcase>` per case, `<name>[<the case's overrides>]`.

With `GATE` (`--gate`) the scenario is a logical one, and the test does what the framework
documents for it: a batch of every case the scenario expands to, then `scenario-gate` on the
batch's gate records. Its exit status is the verdict, not the cases': a gate may allow some to
fail. JUnit therefore has one test case per criterion (colcon counts any failed one), and the cases
are in `summary.json`. The test also fails when the batch did not finish (a timeout, a crash),
whatever the records it left say, and when there is nothing to judge (no gate in the document).
The runner expands a scenario only in a batch and makes a batch only of a pattern, so
`stop_sign` is passed as `stop_sig[n]`, which matches nothing else.

With `JOBS n` (`--jobs`), or `AUTOWARE_PLANNING_SCENARIO_JOBS`, the framework runs n cases of the
batch at a time (`launcher=local launcher.jobs=n`) and leaves the results one job would. It takes the
jobs' ports and ROS domains by locks of its own, so it starts looking above the ones of
`run_slot.py`.

With `VIDEO` (`--video`), or `AUTOWARE_PLANNING_SCENARIO_VIDEO=1`, the framework's `scenario-video`
draws each run's own log (`*.trajectory.jsonl`) as an MP4 once the run is over, as `scenario-gate`
judges a batch: in the scenario environment, so this package knows neither the log's format nor
how to draw it. It costs the closed loop nothing, and a run that was killed still has a video up to
there. When it fails (no `ffmpeg`, a framework release without `scenario-video`) or takes longer
than 300 s in all, the verdict stands and the test's output says so. `VIDEO_ON_FAILURE`
(`--video-on-failure`) does so only for a test that failed: this package's CI keeps the output of
no other.

Tests may run side by side (colcon tests packages in parallel, and `ctest -j` a package's tests):
each run takes a slot of its own, a range of ports for its mini-carla and a ROS domain
(`run_slot.py`).

It is skipped when the scenario environment is not installed;
`AUTOWARE_PLANNING_SCENARIO_REQUIRED=1` makes that a failure (for CI).

### Slices of a launch file

A hand-written pipeline (above) tests one planner fast; it does not test the planners as
they are deployed. A slice cuts some nodes out of a real launch file and runs them with
the launch file's own parameters and remappings, so the launch file stays the one
description of the planners:

```cmake
add_planning_scenario_test(core_behavior_stop_sign
  SCENARIO stop_sign
  GATE
  MAP town10hd_opt
  LAUNCH_PACKAGE autoware_core_planning
  LAUNCH_FILE autoware_core_planning.launch.xml
  LAUNCH_ARGS is_simulation:=true "vehicle_param_file:=${vehicle_info}"
  GLOBAL_PARAM_FILES "${vehicle_info}"  # as autoware_global_parameter_loader
  INCLUDE_NODES
    path_generator behavior_velocity_planner path_to_trajectory_converter velocity_smoother
  # motion_velocity_planner is cut out: the smoother reads the converted path instead
  REMAPS "velocity_smoother:~/input/trajectory:=.../path_optimizer/trajectory"
)
```

`scenario_test` hands these to the policy in the scenario's process as JSON
(`PLANNING_SCENARIO_SLICE`), where they become a `LaunchSlice`.

1. **Read** (`read_launch`): the launch file is evaluated as `ros2 launch` would (arguments,
   groups, namespaces, includes, conditions), but nothing is started. A `<node>` becomes
   its component: `rclcpp_components_register_node` builds an executable that loads its
   component by its `NodeFactoryTemplate<plugin>` name, which is read from the executable
   (`resolve_plugin`). A `<node>` is a process with intra-process comms off, and is loaded
   that way. An argument whose default cannot be evaluated (the uninstalled mission
   planner's) is an error only for the nodes that use it.
2. **Cut**: `INCLUDE_NODES` / `EXCLUDE_NODES` by node name; `REMAPS` prepends remappings (ROS
   applies the first matching rule) to bypass a cut-out node; `PARAMS` override per node.
   They go in a parameter file under both the node's full name, as launch gives a `<param>`,
   and `/**`, as most parameter files do: of these two, ROS lets the one first named later win.
3. **Discover** (`discover_endpoints`): the slice and its providers (Autoware's Lanelet2 map
   loader, from the scenario's map) are loaded once (once per batch, too) and the ROS graph gives what each node
   publishes and subscribes to.
4. **Plan** (`plan_slice`): a topic the slice reads and none of it publishes is an input.
   The ground truth feeds those of its types (odometry, acceleration, objects, route), a
   default feeds a few more (empty pointcloud, free space around the ego as the occupancy
   grid, no traffic signals, the operation mode, the map projector info), and the rest are reported. The trajectory no node of the slice reads
   is the output. Nodes run upstream first; a cycle is broken in launch order, read one tick
   late.

The plan is logged at the start of every scenario:

```text
slice: /map/lanelet2_map_loader -> .../path_generator -> .../behavior_velocity_planner
       -> .../path_to_trajectory_converter -> /planning/scenario_planning/velocity_smoother
  output: /planning/trajectory
  input /localization/kinematic_state <- ground truth (odometry)
  input /planning/route <- ground truth (route)
  input /system/operation_mode/state <- default OperationModeState
  input /perception/virtual_traffic_light_states <- nothing (no ground truth for it)
  ...
```

This package tests itself on two slices of Autoware Core's launch file
(`CMakeLists.txt`): `lane_driving` (everything but the mission
planner) and `behavior` (motion_velocity_planner cut out). A launch file in another
repository (autoware_launch) is sliced the same way.

### The scenario environment

The test itself makes it when it runs, with `pipx run` on the ROS Python (`scenario_env.py`).
It holds the scenario package, the `stop_sign` one of `autoware_eval_scenarios` at a pinned commit
unless the test names a `SCENARIO_PACKAGE`, and the framework release that package pins. pipx keeps
one environment per requirement in its cache and makes it again after 14 days. Two things pipx
leaves to its caller: a file lock keeps tests that colcon runs in parallel from making one
environment twice, and an environment that a failed installation left behind, which pipx would run
as it is, is made anew.

The environment is isolated: with `--system-site-packages`, pipx 1.4.3 fails on the
Autoware image, where one system package has broken metadata. `rclpy`, the message packages, this
package and the system packages they import are on `PYTHONPATH` instead, after the environment's
own; since pipx clears that variable, `pipx run` only gives the environment's Python, and the
scenario is started with it directly. `AUTOWARE_PLANNING_SCENARIO_PYTHON` points at another
environment's Python.

## Timing (stop-sign scenario, mini-carla, 20 Hz ticks)

| Planner group             | First tick | Mean after | Max after |
| ------------------------- | ---------- | ---------- | --------- |
| map_loader                | 0.63 s     | 0.2 ms     | 1.9 ms    |
| path_generator            | 0.36 s     | 3.8 ms     | 15 ms     |
| behavior_velocity_planner | 0.63 s     | 0.6 ms     | 2.2 ms    |
| velocity_smoother         | 4 ms       | 1.5 ms     | 9 ms      |

13 s of simulated time in 27 s of wall time (261 ticks), the scenario framework's own
start-up included.

The `lane_driving` slice of `autoware_core_planning.launch.xml` (its own parameters,
JerkFiltered smoother): 10.6 s of simulated time in 22.6 s of wall time (211 ticks).

| Node                         | First tick | Mean after | Max after |
| ---------------------------- | ---------- | ---------- | --------- |
| lanelet2_map_loader          | 0.41 s     | 0.2 ms     | 1.0 ms    |
| path_generator               | 0.29 s     | 3.7 ms     | 11 ms     |
| behavior_velocity_planner    | 0.55 s     | 0.4 ms     | 1.2 ms    |
| path_to_trajectory_converter | 3 ms       | 0.2 ms     | 0.9 ms    |
| motion_velocity_planner      | 0.59 s     | 1.1 ms     | 4.8 ms    |
| velocity_smoother            | 5 ms       | 1.7 ms     | 6.3 ms    |

## Assumptions / Known limits

- Time is stepped for the callbacks the executors run, not for a thread a node starts itself (a
  `tf2_ros::TransformListener`'s), a sleep, or code that reads `std::chrono` or a steady clock no
  timer uses.
- Two intra-process subscriptions of one executor that are ready together run in an order rclcpp does
  not define. A `<node>` of a launch file is loaded without intra-process comms.
- A step has no time limit: the stepped time stands still while callbacks run. A callback that keeps
  making work for itself never lets a tick end; the test's `TIMEOUT` ends that.
- A timer without a period (0) is always due. It runs once whenever time stops.
- Replacing `rcl_clock_t::get_now` is not a documented extension point of rcl:
  `test_wall_timers_run_on_the_sim_time` tells when a ROS release changes it.
- One `NodeTicker` per process at a time (the default rclcpp context, finding 2).
- Traffic lights are sent empty: mapping CARLA's traffic lights onto Lanelet2 traffic-light
  regulatory elements is not done yet.
- No TF is published; a planner that looks up `map`→`base_link` through TF needs it added.
- Vehicle info is `autoware_test_utils`'s test vehicle, not the scenario's vehicle.
- The route's segments carry the preferred lanelet only (no lane-change neighbours).
- A slice's inputs without a ground truth or default (steering report, external velocity
  limits, TF) are reported and left unfed; a planner that waits for one of them will not
  plan.
- roadgen 0.47.2 or later is needed; autoware-carla-scenario's `map` extra requires it.
  Older versions fail in two ways:
  - Before 0.47.1, an OpenDRIVE stop sign with no stop line object becomes a
    `traffic_sign` element without a `ref_line`, and Autoware's stop_line module does
    not stop for it. (CARLA writes such a sign as a type 206 signal at the start of the
    connecting road.)
  - Before 0.47.2, a straight lanelet's bounds are written as only their two ends. The
    path generator then finds no vertex of a long straight lanelet near the ego and
    starts the path at the next lanelet, past a stop line at its start.

  With 0.47.2 the stop-sign scenario passes on an OpenDRIVE-only map as on the original
  Lanelet2 map, on Nishi-Shinjuku and on Town10HD_Opt.

- A scenario placed by lanelet ids runs on one Lanelet2 map only: roadgen's ids are not
  the published map's.
- A provider topic created only once the provider runs is declared (`ComponentConfig.late_topics`:
  `/map/vector_map`), since discovery does not see it.

## Proposed framework extension

A planner already decides its speeds. Passing the trajectory's `longitudinal_velocity_mps`
through the in-process driver path into `TrajectoryFollower.step(plan_velocities_mps=...)`
(already there for the ROS 2 path and the MPC chain) would let the framework's default `pid`
follower track it, instead of re-deriving the speeds from timed poses (finding 8).
