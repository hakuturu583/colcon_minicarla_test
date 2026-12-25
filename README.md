# colcon_minicarla_test

Closed-loop scenario tests for the planners in a ROS 2 launch file, run by `colcon test`.

The package reads a launch file without starting it, cuts out the nodes you want to test, and
loads them, with the launch file's own parameters and remappings, into one process. There it
steps them in lockstep with [mini-carla](https://pypi.org/project/mini-carla/), a CARLA
without rendering: no GPU and no Unreal Engine. The planners' trajectory drives the ego through
one of Autoware's public evaluation scenarios
([autoware_eval_scenarios](https://github.com/autowarefoundation/autoware_eval_scenarios)), and
the scenario's verdict is the test result.

Nothing runs between ticks and time is simulated, so a run does not depend on the machine's speed.

## Add a test to a launch package

`package.xml`:

```xml
<test_depend>colcon_minicarla_test</test_depend>
```

`CMakeLists.txt`:

```cmake
if(BUILD_TESTING)
  find_package(colcon_minicarla_test REQUIRED)
  add_planning_scenario_test(rule_based_stop_sign
    POLICY planning_slices:rule_based
    SCENARIO stop_sign
    MAP town10hd_opt
    TIMEOUT 300
  )
endif()
```

`test/scenario/planning_slices.py`, which says what to cut out of the launch file:

```python
from colcon_minicarla_test.carla_scenario import slice_driver
from colcon_minicarla_test.launch_slice import LaunchSlice


def rule_based():
    return slice_driver(
        LaunchSlice(
            "autoware_planning_launch",
            "planning.launch.xml",
            launch_arguments={"is_simulation": "true"},
            global_parameter_files=[VEHICLE_INFO],
            exclude=["mission_planner", ...],  # the scenario gives the route
        )
    )
```

At the start of a run the log lists the slice: its nodes in the order they are stepped, its
output, and what feeds each input (the simulator's ground truth, a default message, or
nothing). When the ego does not move, look there first.

## Run

```bash
ros2 run colcon_minicarla_test install_scenario_env.sh   # once: the simulator and the scenarios
colcon test --packages-select <your package>
```

Without that environment the scenario tests are skipped;
`AUTOWARE_PLANNING_SCENARIO_REQUIRED=1` makes them fail instead (for CI). The first run
downloads the scenario's map. Each test leaves its output in
`build/<package>/planning_scenario/<test>/`: the scenario's result, a log, and one record per
tick of the planners.

## Limits

- Traffic lights are not mapped onto the Lanelet2 map: planners get an empty message.
- No TF is published.
- One slice per process, and planning only: perception and control nodes are not driven.

[docs/design.md](docs/design.md) explains how a tick works, the slicing options (`rewire`,
`parameters`, `providers`, ...), stepping planners from pytest without a scenario, and the
findings behind the design.

## License

Apache License 2.0
