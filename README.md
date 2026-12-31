# colcon_minicarla_test

Closed-loop scenario tests for the planners in a ROS 2 launch file, run by `colcon test`.

The package reads a launch file without starting it, cuts out the nodes you want to test, and
loads them, with the launch file's own parameters and remappings, into one process. There it
steps them in lockstep with [mini-carla](https://pypi.org/project/mini-carla/), a CARLA
without rendering: no GPU and no Unreal Engine. The planners' trajectory drives the ego through
one of Autoware's public evaluation scenarios
([autoware_eval_scenarios](https://github.com/autowarefoundation/autoware_eval_scenarios)), and
the scenario's verdict is the test result.

Time is simulated, for the planners' timers too (wall timers included), and nothing runs unless the
test steps it, so a run does not depend on the machine's speed.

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
    SCENARIO stop_sign
    GATE  # it is a logical scenario: run and judge all its cases
    MAP town10hd_opt
    LAUNCH_FILE planning.launch.xml
    LAUNCH_ARGS is_simulation:=true
    GLOBAL_PARAM_FILES
      "$(find-pkg-share sample_vehicle_description)/config/vehicle_info.param.yaml"
    EXCLUDE_NODES mission_planner  # the scenario gives the route
    TIMEOUT 300
  )
endif()
```

That is all: the test runs every node of the package's `launch/planning.launch.xml` but those in
`EXCLUDE_NODES`. `INCLUDE_NODES` picks nodes instead, and `REMAPS` and `PARAMS` override the
launch file per node. The options are described in
[add_planning_scenario_test.cmake](cmake/add_planning_scenario_test.cmake).

At the start of a run the log lists the slice: its nodes in the order they are stepped, its
output, and what feeds each input (the simulator's ground truth, a default message, or
nothing). When the ego does not move, look there first.

## Run

```bash
colcon test --packages-select <your package>
```

There is nothing to install first: the test gets the simulator and the scenarios with
[`pipx run`](https://pipx.pypa.io). The first run downloads them (750 MB in pipx's cache, which
renews them after 14 days) and the scenario's map, so it needs the network. Without pipx the
scenario tests are skipped; `AUTOWARE_PLANNING_SCENARIO_REQUIRED=1` makes them fail instead (for
CI).

The scenarios are `autoware_eval_scenarios` at a commit this package pins. To choose the version
in your own package, or to use another scenario package, name it in the test. Each scenario
of `autoware_eval_scenarios` is a package in a folder of its own:

```cmake
    SCENARIO_PACKAGE
      "stop-sign-scenario @ git+https://github.com/autowarefoundation/autoware_eval_scenarios@<commit>#subdirectory=stop_sign_scenario"
```

### Logical scenarios

A logical scenario describes a kind of road and a grid of parameters instead of one place, and
states a `gate`: how many of its cases must run, and how many of them must pass. With `GATE` the
test runs every case and passes when the gate does:

```cmake
  add_planning_scenario_test(rule_based_cut_in
    SCENARIO left_cut_in
    SCENARIO_PACKAGE
      "left-cut-in-scenario @ git+https://github.com/autowarefoundation/autoware_eval_scenarios@<commit>#subdirectory=left_cut_in_scenario"
    GATE
    TIMEOUT 600  # for all the cases
    ...
  )
```

Expanding the cases and judging the gate are both the framework's own (`scenario-gate`). A
scenario without a gate fails. The test result has one entry per criterion of the gate, and
`gate.md` in the output directory is its report.
The scenarios of `autoware_eval_scenarios` are all logical.

Each test leaves its output in
`build/<package>/planning_scenario/<test>/`: the scenario's result, a log, and one record per
tick of the planners.

### In parallel

`JOBS <n>` beside `GATE` runs that many cases of the scenario at a time. For every test, over what
its CMake says:

```bash
AUTOWARE_PLANNING_SCENARIO_JOBS=8 colcon test --packages-select <your package>
```

It is the framework's `launcher=local launcher.jobs=<n>` (autoware-carla-scenario 37.4.0 or
later, which the scenario package pins): the cases are spread evenly over n processes, each with a
simulator, planners, ports and a ROS domain of its own, and the gate judges them all together. More
jobs than the machine has cores for make each slower.

A package's tests also run side by side with `colcon test --ctest-args -j <n>`; a test counts there
as its `JOBS`.

This package's own CI uses the `JOBS` in `CMakeLists.txt`. The repository variable
`SCENARIO_TEST_JOBS`, or the `jobs` input when starting the workflow by hand, goes over it.

### Videos

With `VIDEO` in `add_planning_scenario_test()` the test also draws its run as an MP4: the map, the
ego with its route and plan, the other traffic and the traffic lights from above, and the verdict
at the end. To get the videos of every test without touching its CMake:

```bash
AUTOWARE_PLANNING_SCENARIO_VIDEO=1 colcon test --packages-select <your package>
```

Drawing takes time: about 35 s for a test of 8 cases on a CI runner. `VIDEO_ON_FAILURE` instead of
`VIDEO` draws them only when the test fails.

The scenario framework draws them, with its
[`scenario-video`](https://github.com/autowarefoundation/autoware_carla_scenario), so the scenario
package has to pin a release of the framework that has it. `<scenario>.mp4` is beside the
`<scenario>.trajectory.jsonl` it is drawn from (in a batch, one per case), and `summary.json` says
which case each one shows. A video that cannot be drawn does not fail the test; its output says why.

## Limits

- Traffic lights are not mapped onto the Lanelet2 map: planners get an empty message.
- No TF is published.
- One slice per process, and in a scenario planning only: perception and control nodes are not driven.
  Ticked from pytest, without a scenario, any composable node will do.

[docs/design.md](docs/design.md) explains how a tick works, how a launch file is
sliced, building the planners in Python instead (`POLICY`), ticking nodes from pytest without a scenario (`NodeTicker`), and the
findings behind the design.

## License

Apache License 2.0
