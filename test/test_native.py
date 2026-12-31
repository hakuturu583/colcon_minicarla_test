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
import time
from typing import Any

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


def test_several_messages_on_one_topic_in_a_tick():
    config = make_config(use_intra_process_comms=False)
    # A 100 Hz timer publishes several times in a tick of 0.05 s.
    config.components[0].parameters = {"rate_hz": 100.0, "depth": 20}
    config.extra_inputs["value"].depth = 20
    config.extra_outputs["echo"].depth = 20
    config.extra_outputs["timer"].depth = 20
    with PlannerAdapter(config) as planner:
        planner.tick(planner.make_input(100.0))
        values = [float(i) for i in range(12)]
        output = planner.tick(
            planner.make_input(100.05, value=[Float64(data=value) for value in values])
        )
        assert [message.data for message in output.all("echo")] == [2.0 * v for v in values]
        assert output.extra["echo"].data == 2.0 * values[-1]
        stamps = [message.data[0] for message in output.all("timer")]
        assert stamps == pytest.approx([100.01, 100.02, 100.03, 100.04, 100.05])
        # The next tick starts anew; the newest message stays.
        output = planner.tick(planner.make_input(100.05))
        assert output.all("echo") == ()
        assert output.extra["echo"].data == 2.0 * values[-1]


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


#: The callbacks of test/timer_test_component.cpp.
INPUT, ROS_100_HZ, ROS_30_HZ, WALL_20_HZ, WALL_ONCE, MADE_LATER, SHARED_CLOCK, NO_PERIOD = range(8)


def run_timers(
    ticks: int, pause_s: float = 0.0, start: float = 100.0, **parameters: Any
) -> list[tuple]:
    """Tick the timer component at 20 Hz; return its callbacks after the first tick.

    Each is (which, sim time since the first tick, the last input's value: the tick's number).
    """
    config = PlannerConfig(
        components=[
            ComponentConfig(
                PACKAGE,
                "colcon_minicarla_test::test::Timers",
                "timers",
                "timers",
                parameters=parameters,
                remappings={"~/input/value": "/test/value", "~/output/log": "/test/log"},
            )
        ],
        execution_order=["timers"],
        extra_inputs={"value": TopicSpec("/test/value", Float64)},
        extra_outputs={"log": TopicSpec("/test/log", Float64MultiArray)},
    )
    with PlannerAdapter(config) as planner:
        for i in range(ticks + 1):
            time.sleep(pause_s)
            value = Float64(data=float(i))
            output = planner.tick(planner.make_input(start + 0.05 * i, value=value))
    data = output.extra["log"].data
    calls = [
        (int(kind), round(stamp - start, 6), value)
        for kind, stamp, value in zip(data[0::3], data[1::3], data[2::3])
    ]
    return [call for call in calls if call[1] > 0]


def times(calls: list[tuple], kind: int) -> list[float]:
    return [stamp for which, stamp, _ in calls if which == kind]


def test_timers_run_at_their_own_times_between_ticks():
    calls = run_timers(ticks=20)
    assert times(calls, ROS_100_HZ) == pytest.approx([0.01 * i for i in range(1, 101)])
    # Its grid starts at sim time 0, not at the first tick.
    ros_30_hz = times(calls, ROS_30_HZ)
    assert len(ros_30_hz) == 30
    assert [b - a for a, b in zip(ros_30_hz, ros_30_hz[1:])] == pytest.approx(
        [1 / 30] * 29, abs=2e-6
    )
    # In order, and on the inputs there were by then: at a tick's time, that tick's.
    assert [stamp for _, stamp, _ in calls] == sorted(stamp for _, stamp, _ in calls)
    assert all(value == math.floor(stamp / 0.05 + 1e-5) for _, stamp, value in calls)


def test_wall_timers_run_on_the_sim_time():
    calls = run_timers(ticks=20)
    assert times(calls, WALL_20_HZ) == pytest.approx([0.05 * i for i in range(1, 21)])
    assert times(calls, WALL_ONCE) == pytest.approx([0.12])
    assert times(calls, MADE_LATER) == pytest.approx([0.32, 0.52, 0.72, 0.92])
    assert times(calls, SHARED_CLOCK) == pytest.approx(
        [0.12 * i for i in range(1, 9) for _ in range(2)]
    )


def test_a_slow_callback_puts_nothing_off():
    # WALL_ONCE takes long; SHARED_CLOCK is due at the same time, after it.
    calls = run_timers(ticks=4, slow_s=1.2)
    assert times(calls, SHARED_CLOCK) == pytest.approx([0.12, 0.12])
    assert calls == run_timers(ticks=4)


def test_a_timer_without_a_period_runs_once_whenever_time_stops():
    calls = run_timers(ticks=4, no_period=True)
    stops = sorted({stamp for _, stamp, _ in calls})
    assert len(stops) > 20 and times(calls, NO_PERIOD) == stops
    # The others run as they do without it.
    assert [call for call in calls if call[0] != NO_PERIOD] == run_timers(ticks=4)


def test_the_machines_speed_does_not_matter():
    assert run_timers(ticks=10) == run_timers(ticks=10, pause_s=0.03)


def test_an_input_is_handled_at_the_ticks_time():
    calls = run_timers(ticks=20)
    assert times(calls, INPUT) == pytest.approx([0.05 * i for i in range(1, 21)])


def run_apart(script: str) -> None:
    """Run it in a process of its own: what it checks for is a crash."""
    run = subprocess.run(
        [sys.executable, "-c", textwrap.dedent(script)], capture_output=True, text=True, timeout=30
    )
    assert run.returncode == 0, f"exit {run.returncode}: {run.stderr[-2000:]}"
    assert run.stdout.endswith("closed\n")


def test_a_node_that_unloads_its_plugin_is_closed():
    # The node unloads its plugin's library in its destructor, before the base Node lets go of the
    # subscription the plugin made on it.
    run_apart(
        """
        from colcon_minicarla_test import ComponentConfig, PlannerAdapter, PlannerConfig

        node = ComponentConfig(
            "colcon_minicarla_test", "colcon_minicarla_test::test::PluginOwner", "owner", "owner"
        )
        adapter = PlannerAdapter(PlannerConfig(components=[node], execution_order=["owner"]))
        adapter.start()
        adapter.tick(adapter.make_input(1.0))
        adapter.close()
        print("closed")
        """
    )


def test_a_closed_adapter_may_outlive_the_next_ones_start():
    # `planner` still names the closed adapter while the next one starts, and lets go of it then.
    run_apart(
        """
        from colcon_minicarla_test import ComponentConfig, PlannerAdapter, PlannerConfig

        node = ComponentConfig(
            "colcon_minicarla_test", "colcon_minicarla_test::test::Doubler", "doubler", "doubler"
        )
        config = PlannerConfig(components=[node], execution_order=["doubler"])
        for _ in range(3):
            with PlannerAdapter(config) as planner:
                planner.tick(planner.make_input(1.0))
        print("closed")
        """
    )
