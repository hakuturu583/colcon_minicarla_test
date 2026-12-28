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

"""The bindings against a tiny component shaped like a planner (test/io_test_component.cpp).

Each test checks one property the planning scenario tests rely on: components load through
rclcpp_components into an executor only the test spins, ROS time follows the /clock the test
publishes, and inputs reach both a callback subscription and a polled one within the tick.
"""

import math
import subprocess
import sys
import textwrap

from colcon_minicarla_test import ComponentConfig
from colcon_minicarla_test import PlannerAdapter
from colcon_minicarla_test import PlannerConfig
from colcon_minicarla_test import TopicSpec
import pytest
from std_msgs.msg import Float64
from std_msgs.msg import Float64MultiArray

PACKAGE = "colcon_minicarla_test"
PLUGIN = "colcon_minicarla_test::test::Doubler"


def make_config(use_intra_process_comms: bool, rate_hz: float = 10.0) -> PlannerConfig:
    return PlannerConfig(
        components=[
            ComponentConfig(
                package=PACKAGE,
                plugin=PLUGIN,
                name="doubler",
                executor="doubler",
                parameters={"rate_hz": rate_hz},
                remappings={
                    "~/input/value": "/test/value",
                    "~/input/polled": "/test/polled",
                    "~/output/echo": "/test/echo",
                    "~/output/timer": "/test/timer",
                },
                use_intra_process_comms=use_intra_process_comms,
            )
        ],
        execution_order=["doubler"],
        extra_inputs={
            "value": TopicSpec("/test/value", Float64),
            "polled": TopicSpec("/test/polled", Float64),
        },
        extra_outputs={
            "echo": TopicSpec("/test/echo", Float64),
            "timer": TopicSpec("/test/timer", Float64MultiArray),
        },
    )


@pytest.mark.parametrize("use_intra_process_comms", [True, False])
def test_callback_subscription_answers_within_the_tick(use_intra_process_comms):
    with PlannerAdapter(make_config(use_intra_process_comms)) as planner:
        for i in range(5):
            output = planner.tick(planner.make_input(0.05 * i, value=Float64(data=float(i))))
            assert output.updated("echo"), f"no echo at tick {i}"
            assert output.extra["echo"].data == 2.0 * i


def test_timer_runs_on_the_published_sim_time():
    # 20 Hz simulation, 10 Hz planner: a fresh output every other tick, stamped with sim time.
    with PlannerAdapter(make_config(use_intra_process_comms=False)) as planner:
        updates = []
        for i in range(1, 21):
            t = 100.0 + 0.05 * i
            output = planner.tick(planner.make_input(t, polled=Float64(data=float(i))))
            if output.updated("timer"):
                stamp, doubled = output.extra["timer"].data
                assert stamp == pytest.approx(t)
                # The polled input of this very tick was taken by the timer of this tick.
                assert doubled == 2.0 * i
                updates.append(i)
        # The first tick jumps the clock from 0 to 100 s: the overdue timer fires at once.
        assert updates == [1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20], updates


@pytest.mark.parametrize("names", [("/**", "/ns/doubler"), ("/ns/doubler", "/**")])
def test_parameters_win_over_the_launch_files(tmp_path, names):
    # A launch file's <param> comes under the node's full name, a parameter file's mostly under
    # /**. Of the two, ROS lets the one first named later win.
    config = make_config(use_intra_process_comms=False, rate_hz=5.0)
    config.components[0].namespace = "/ns"
    config.components[0].launch_parameter_args = []
    for i, name in enumerate(names):
        path = tmp_path / f"{i}.yaml"
        path.write_text(f"{name}: {{ros__parameters: {{rate_hz: 10.0, use_sim_time: false}}}}")
        config.components[0].launch_parameter_args += ["--params-file", str(path)]
    with PlannerAdapter(config) as planner:
        ticks = [planner.tick(planner.make_input(100.0 + 0.05 * i)) for i in range(1, 21)]
    # 5 Hz in 20 Hz ticks of sim time, after the first tick's jump.
    assert [i for i, o in enumerate(ticks, 1) if o.updated("timer")] == [1, 4, 8, 12, 16, 20]


def chained_config(downstream_intra_process: bool) -> PlannerConfig:
    """Feed upstream's callback output into downstream's polled input, planner to planner."""
    remap = {"~/input/value": "/test/value", "~/output/echo": "/test/chain"}
    return PlannerConfig(
        components=[
            ComponentConfig(PACKAGE, PLUGIN, "upstream", "upstream", remappings=remap),
            ComponentConfig(
                PACKAGE,
                PLUGIN,
                "downstream",
                "downstream",
                remappings={"~/input/polled": "/test/chain", "~/output/timer": "/test/timer"},
                use_intra_process_comms=downstream_intra_process,
            ),
        ],
        execution_order=["upstream", "downstream"],
        extra_inputs={"value": TopicSpec("/test/value", Float64)},
        extra_outputs={"timer": TopicSpec("/test/timer", Float64MultiArray)},
    )


@pytest.mark.parametrize("downstream_intra_process", [True, False])
def test_planner_to_polled_planner(downstream_intra_process):
    # Between two planners, an intra-process publisher sends over the RMW only to readers that are
    # not intra-process. take() reads only the RMW, so a polled reader in a node with
    # intra-process comms never sees a planner of the same process. The test's own publishers
    # are generic (RMW) ones and reach it either way. Hence: a planner that reads its inputs with
    # InterProcessPollingSubscriber is loaded with use_intra_process_comms=False.
    with PlannerAdapter(chained_config(downstream_intra_process)) as planner:
        seen = []
        for i in range(1, 11):
            output = planner.tick(planner.make_input(0.05 * i, value=Float64(data=float(i))))
            if output.updated("timer"):
                seen.append(output.extra["timer"].data[1])
        assert seen
        if downstream_intra_process:
            assert all(math.isnan(v) for v in seen), seen
        else:
            # upstream doubles i, downstream doubles that, in the same tick.
            assert seen[-1] == 4.0 * 10, seen


def test_an_input_is_copied_to_its_other_topics():
    config = make_config(use_intra_process_comms=False)
    config.input_copies = {"value": "polled"}
    with PlannerAdapter(config) as planner:
        output = planner.tick(planner.make_input(1.0, polled=Float64(data=4.0)))
        assert output.extra["echo"].data == 8.0
        assert not planner.tick(planner.make_input(1.1)).updated("echo")


def test_startup_inputs_are_handled_before_the_first_tick():
    config = make_config(use_intra_process_comms=False)
    config.startup_inputs = {"value": Float64(data=3.0)}
    with PlannerAdapter(config) as planner:
        assert planner.tick(planner.make_input(1.0)).extra["echo"].data == 6.0


def test_no_tick_no_work():
    # Nothing spins between ticks: a sim-time timer does not fire without a tick.
    with PlannerAdapter(make_config(use_intra_process_comms=False)) as planner:
        planner.tick(planner.make_input(1.0))
        output = planner.tick(planner.make_input(1.0))
        assert not output.updated("timer")
        output = planner.tick(planner.make_input(1.1))
        assert output.updated("timer")


def test_a_node_that_unloads_its_plugins_is_closed():
    # Up to Autoware Core 1.9, mission_planner unloads its plugin library in its destructor, before
    # the base Node lets go of the subscription the plugin made on it. In a process of its own: a regression is a crash.
    # Twice, as in a batch: the libraries must be loadable again, and the first adapter, which
    # `planner` still names while the second starts, must have let go of its nodes.
    script = """
        from ament_index_python.packages import get_package_share_directory as share
        from colcon_minicarla_test import ComponentConfig, PlannerAdapter, PlannerConfig
        from colcon_minicarla_test.launch_slice import resolve_plugin

        mission_planner = ComponentConfig(
            package="autoware_mission_planner",
            plugin=resolve_plugin("autoware_mission_planner", "mission_planner"),
            name="mission_planner",
            executor="mission_planner",
            parameter_files=[
                share("autoware_mission_planner") + "/config/mission_planner.param.yaml",
                share("autoware_test_utils") + "/config/test_vehicle_info.param.yaml",
            ],
            use_intra_process_comms=False,
        )
        config = PlannerConfig(components=[mission_planner], execution_order=["mission_planner"])
        for _ in range(2):
            with PlannerAdapter(config) as planner:
                planner.tick(planner.make_input(1.0))
        print("closed")
    """
    run = subprocess.run(
        [sys.executable, "-c", textwrap.dedent(script)], capture_output=True, text=True, timeout=50
    )
    assert run.returncode == 0, f"exit {run.returncode}: {run.stderr[-2000:]}"
    assert "closed" in run.stdout
