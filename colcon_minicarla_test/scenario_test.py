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
r"""Run one planning scenario test: the scenario framework's own runner, in its own environment.

The scenario framework (``autoware-carla-scenario``) and the scenario package
(``autoware_eval_scenarios``) live in an environment ``pipx run`` makes on the ROS Python
(:mod:`~colcon_minicarla_test.scenario_env`); ``rclpy``, the message packages and this package
are importable there through ``PYTHONPATH``. This module gets that environment, runs
``python -m autoware_carla_scenario.examples.run`` in it with the planner pipeline as the
ego's driver policy, and reads back the scenario's result JSON and the planner's per-tick
record. With ``--multirun`` among the overrides the run is a batch, one case per sweep point:
its ``batch_results.json`` is read instead, and the test passes when every case does. With
``--gate`` the scenario is a logical one: a batch of every concrete case the framework expands it
to, which the framework's own ``scenario-gate`` then judges by the gate its document states. With
``--video`` the framework's ``scenario-video`` draws every run as an MP4. It is
what ``add_planning_scenario_test()`` (CMake) and the ``planning_scenario`` pytest fixture call.

Command line (``ament_add_test`` runs it, see ``cmake/add_planning_scenario_test.cmake``)::

    python3 -m colcon_minicarla_test.scenario_test --name stop_sign \\
        --launch-package my_launch --launch-file planning.launch.xml \\
        --exclude-node mission_planner \\
        --output-dir <dir> --junit <file.xml> -- scenario=stop_sign map=...

``--policy module:factory --pythonpath <dir>`` runs planners built in Python instead.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from dataclasses import field
import json
import os
from pathlib import Path
import shutil
import signal
import site
import subprocess
import sys
import time
from typing import Any
from typing import IO
from typing import Optional
from typing import Sequence
import xml.etree.ElementTree as ET

import yaml

from .launch_slice import SLICE_ENV
from .run_slot import take_slot
from .scenario_env import ScenarioEnvironmentError
from .scenario_env import ScenarioEnvironmentMissing
from .scenario_env import scenario_python

#: The policy that runs the slice given on the command line.
SLICE_POLICY = "colcon_minicarla_test.carla_scenario:slice_from_env"
#: Overrides every scenario test passes; ``+planning_test=default`` ships in autoware_eval_scenarios.
DEFAULT_OVERRIDES = ("+planning_test=default",)
#: Where a batch (``--multirun``) writes under the output directory: it has to start empty.
BATCH_SUBDIR = "batch"


#: ``scenario-gate``'s exit status when every gate passed.
GATE_PASSED = 0
#: The runner's exit statuses after which the gate decides: every case passed, or some did not.
BATCH_FINISHED = (0, 1)
#: ``1`` draws the videos of every test, whatever its options say.
VIDEO_ENV = "AUTOWARE_PLANNING_SCENARIO_VIDEO"
#: How many cases of a batch run at a time, in every test: over ``--jobs``.
JOBS_ENV = "AUTOWARE_PLANNING_SCENARIO_JOBS"
#: Where the framework starts looking for the ports and the ROS domain of each job of a batch:
#: clear of every slot of :mod:`.run_slot`, whose locks it does not see.
JOBS_PORT_BASE = 22000
JOBS_DOMAIN_BASE = 201
#: For all the videos of a test: ``add_planning_scenario_test()`` allows for it on top of TIMEOUT.
VIDEO_TIMEOUT_S = 300.0
#: What a run that is stopped gets to end what it started: the framework gives a batch's jobs 30 s
#: of it. ``add_planning_scenario_test()`` allows for it on top of TIMEOUT.
STOP_TIMEOUT_S = 45.0


def is_multirun(overrides: Sequence[str]) -> bool:
    """Whether *overrides* ask for a batch, as Hydra reads them (``--multirun`` or ``-m``)."""
    return any(o in ("--multirun", "-m") for o in overrides)


def _jobs(text: str) -> int:
    jobs = int(text)
    if jobs < 1:
        raise ValueError(f"{jobs} jobs: at least 1")
    return jobs


def _site_packages(python: Path) -> str:
    return subprocess.run(
        [str(python), "-c", "import sysconfig; print(sysconfig.get_paths()['purelib'])"],
        check=True,
        capture_output=True,
        text=True,
        env={"PATH": os.environ.get("PATH", "")},
    ).stdout.strip()


@dataclass
class ScenarioRun:
    """What one scenario run left behind."""

    name: str
    returncode: int
    output_dir: Path
    wall_time_s: float
    command: list[str]
    #: The scenario's ``*_result.json`` (``passed``, ``message``, ``condition_statuses``, ...).
    result: Optional[dict[str, Any]] = None
    #: One record per planner tick (``PLANNING_SCENARIO_LOG``): what updated, spin times, ...
    planning_records: list[dict[str, Any]] = field(default_factory=list)
    log_path: Optional[Path] = None
    #: A batch's cases, its ``batch_results.json`` entries; ``None`` for a single run.
    cases: Optional[list[dict[str, Any]]] = None
    #: What ``scenario-gate`` found (its ``--json``), ``None`` for a run it does not judge.
    gate: Optional[dict[str, Any]] = None
    #: The MP4s of the run, or of a batch's cases, when they were asked for.
    videos: list[Path] = field(default_factory=list)

    @property
    def _batch_finished(self) -> bool:
        """Whether every case had its turn: a runner that crashes also exits with 1."""
        return self.returncode in BATCH_FINISHED and bool(self.cases)

    @property
    def passed(self) -> bool:
        if self.gate is not None:
            return self._batch_finished and self.gate["exit_code"] == GATE_PASSED
        return self.returncode == 0 and bool(self.result and self.result.get("passed"))

    @property
    def message(self) -> str:
        if self.gate is not None:
            if not self._batch_finished:
                return f"the batch did not finish: exit status {self.returncode} ({self.log_path})"
            return gate_message(self.gate)
        if self.result is not None:
            return str(self.result.get("message", ""))
        return f"the scenario run exited with {self.returncode} and left no result (see {self.log_path})"

    def summary(self) -> dict[str, Any]:
        """Pass/fail plus the timing a planner test is judged on."""
        spins: dict[str, list[float]] = {}
        for record in self.planning_records:
            for key, value in record.items():
                if key.startswith("spin_s."):
                    spins.setdefault(key[len("spin_s.") :], []).append(value)
        summary: dict[str, Any] = {
            "name": self.name,
            "passed": self.passed,
            "message": self.message,
            "sim_time_s": self.result.get("elapsed_seconds") if self.result else None,
            "wall_time_s": round(self.wall_time_s, 3),
            "ticks": len(self.planning_records),
            "spin_s": {
                group: {
                    "first": round(v[0], 4),
                    "max_after_first": round(max(v[1:], default=0.0), 4),
                    "mean_after_first": round(sum(v[1:]) / max(len(v) - 1, 1), 5),
                }
                for group, v in spins.items()
            },
        }
        if self.videos:
            summary["videos"] = [str(video) for video in self.videos]
        if self.cases is not None:
            videos = {video.stem: str(video) for video in self.videos}
            summary["cases"] = [
                {
                    "case": case_label(case),
                    "passed": bool(case.get("passed")),
                    "message": str(case.get("message", "")),
                    "sim_time_s": case.get("elapsed_seconds"),
                    # The case's files are named by its stem.
                    **({"video": videos[case["stem"]]} if case.get("stem") in videos else {}),
                }
                for case in self.cases
            ]
        if self.gate is not None:
            summary["gate"] = [
                {"scenario": scenario, "passed": criterion["passed"], "criterion": text}
                for scenario, criterion, text in gate_criteria(self.gate)
            ]
        return summary


def case_label(case: dict[str, Any]) -> str:
    """A batch case by its sweep point: ``ego.spawn_s=29,ego.initial_speed_kmh=0``."""
    return ",".join(map(str, case.get("overrides") or [])) or str(case.get("scenario", "?"))


def batch_result(cases: list[dict[str, Any]]) -> dict[str, Any]:
    """The result of a batch as one: passed when it has cases and every one passed."""
    failed = [case for case in cases if not case.get("passed")]
    message = f"{len(cases) - len(failed)}/{len(cases)} cases passed"
    if failed:
        message += "; failed: " + "; ".join(
            f"[{case_label(case)}] {case.get('message', '')}" for case in failed
        )
    return {"passed": bool(cases) and not failed, "message": message, "elapsed_seconds": None}


def gate_criteria(gate: dict[str, Any]) -> list[tuple[str, dict[str, Any], str]]:
    """Every criterion ``scenario-gate`` judged: its scenario, itself, and the two as a text."""
    return [
        (
            verdict["scenario"],
            criterion,
            f"{criterion['name']}: {criterion['value']} (required {criterion['comparison']} "
            f"{criterion['threshold']}; {criterion['detail']})",
        )
        for verdict in gate["verdicts"]
        for criterion in verdict["criteria"]
    ]


def gate_message(gate: dict[str, Any]) -> str:
    """The gate's verdict in a line: the runs, and the criteria that failed or why none count."""
    message = "gate " + ("passed" if gate["exit_code"] == GATE_PASSED else "failed")
    for verdict in gate["verdicts"]:
        message += (
            f"; {verdict['scenario']}: {verdict['passed_runs']}/{verdict['runs']} runs passed"
        )
    message += "".join(f"; {text}" for _, c, text in gate_criteria(gate) if not c["passed"])
    if gate["exit_code"] != GATE_PASSED and gate.get("refused"):
        message += f"; {gate['refused']}"
    return message


def judge_gate(python: Path, runs: Path, output_dir: Path, env: dict[str, str]) -> dict[str, Any]:
    """Judge the gate of the logical scenarios in *runs* with the framework's ``scenario-gate``.

    Its report is ``gate.md`` in *output_dir*. ``refused`` is what it says on stderr: why it
    judged nothing (a scenario without a gate, a case that left no record).
    """
    gate_json = output_dir / "gate.json"
    done = subprocess.run(
        [str(python), "-m", "autoware_carla_scenario.gate.evaluate", str(runs)]
        + ["--json", str(gate_json), "--markdown", str(output_dir / "gate.md")],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    gate: dict[str, Any] = {"verdicts": []}
    if gate_json.exists():
        gate = json.loads(gate_json.read_text(encoding="utf-8"))
    gate["exit_code"] = done.returncode
    gate["refused"] = done.stderr.strip()
    return gate


def batch_overrides(overrides: Sequence[str]) -> list[str]:
    """*overrides*, made to run every case of the scenario they name as one batch.

    The runner's batch is ``--multirun`` with a glob; ``stop_sig[n]`` is one that names
    ``stop_sign`` alone.
    """
    batch = [
        f"{o[:-1]}[{o[-1]}]" if o.startswith("scenario=") and not set(o) & set("*?[") else o
        for o in overrides
    ]
    return batch if is_multirun(batch) else ["--multirun", *batch]


def draw_videos(
    python: Path, output_dir: Path, env: dict[str, str], timeout_s: float = VIDEO_TIMEOUT_S
) -> list[Path]:
    """Have the framework's ``scenario-video`` draw every trajectory log under *output_dir*.

    Return the videos, each an MP4 beside its log.

    A video that cannot be drawn is only reported: the scenario's verdict stands without it.
    """
    command = [str(python), "-m", "autoware_carla_scenario.trajectory_video", str(output_dir)]
    # Its messages go to the test's own output. A process group of its own: the processes it draws
    # with, and ffmpeg, end with it.
    with subprocess.Popen(command, env=env, stdout=sys.stderr, start_new_session=True) as process:
        try:
            if process.wait(timeout_s):
                print("[scenario_test] not every video was drawn", file=sys.stderr)
        except BaseException as error:
            os.killpg(process.pid, signal.SIGKILL)
            for partial in output_dir.rglob("*.mp4.part"):
                partial.unlink()
            if not isinstance(error, subprocess.TimeoutExpired):
                raise
            print(f"[scenario_test] videos: stopped after {timeout_s} s", file=sys.stderr)
    return sorted(output_dir.rglob("*.mp4"))


def _run_scenario(command: list[str], env: dict[str, str], log: IO[str], timeout_s: float) -> int:
    """Run the framework's *command*, its output into *log*, and return its exit status.

    A run that is stopped (it takes longer than *timeout_s*, or this process is interrupted) is
    sent SIGTERM and waited for, so that its simulators and the jobs of its batch are gone when this
    raises; only one that does not end within ``STOP_TIMEOUT_S`` is killed.
    """
    # A process group of its own: a Ctrl-C is passed on from here, once.
    with subprocess.Popen(
        command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
    ) as process:
        try:
            return process.wait(timeout_s)
        except BaseException:
            process.terminate()
            try:
                process.wait(STOP_TIMEOUT_S)
            except BaseException:
                os.killpg(process.pid, signal.SIGKILL)
                raise
            raise


def run_planning_scenario(
    name: str,
    policy: str,
    overrides: Sequence[str],
    output_dir: Path,
    pythonpath: Sequence[str] = (),
    env: Optional[dict[str, str]] = None,
    timeout_s: float = 600.0,
    python: Optional[Path] = None,
    gate: bool = False,
    video: bool = False,
    video_on_failure: bool = False,
    jobs: int = 1,
) -> ScenarioRun:
    """Run one scenario with *policy* (``module:factory``) driving the ego.

    *overrides* are Hydra overrides (``scenario=...``, ``map=...``); ``ego.entity``,
    ``driver.policy`` and ``hydra.run.dir`` are set here, after :data:`DEFAULT_OVERRIDES`.
    The simulator's ports and the ROS domain are a slot of the run's own
    (:mod:`~colcon_minicarla_test.run_slot`), unless *overrides* or *env* name them.
    *pythonpath* is where *policy*'s module is. With *gate*, the scenario is a logical one: every
    case of it runs, and the gate in its document decides instead of the cases. With *video*, or
    ``AUTOWARE_PLANNING_SCENARIO_VIDEO=1``, every run is drawn as an MP4 beside its log;
    with *video_on_failure*, only when the test failed. A batch runs *jobs* of its cases at a
    time (``AUTOWARE_PLANNING_SCENARIO_JOBS`` over it), each on a simulator of its own.
    """
    if gate:
        overrides = batch_overrides(overrides)
    jobs = _jobs(os.environ.get(JOBS_ENV) or str(jobs))
    python = python or scenario_python()
    output_dir = Path(output_dir).resolve()
    if output_dir.exists():
        shutil.rmtree(output_dir)
    output_dir.mkdir(parents=True)
    run_env = dict(os.environ)
    # The environment's own packages (the scenario framework's pinned dependencies) come first,
    # then ROS's, which its setup scripts put on PYTHONPATH, then the system's, which ROS's import.
    run_env["PYTHONPATH"] = os.pathsep.join(
        [_site_packages(python), *map(str, pythonpath)]
        + [p for p in run_env.get("PYTHONPATH", "").split(os.pathsep) if p]
        + site.getsitepackages()
    )
    run_env["PLANNING_SCENARIO_LOG"] = str(output_dir / "planning.jsonl")
    run_env.setdefault("PYTHONUNBUFFERED", "1")
    # The flags (--multirun) first: Hydra's command line takes its overrides as one unbroken list.
    overrides = sorted([*DEFAULT_OVERRIDES, *overrides], key=lambda o: not o.startswith("-"))
    if not any(o.startswith("ego.entity=") for o in overrides):
        overrides.append("ego.entity=carla_driver")
    batch_dir = output_dir / BATCH_SUBDIR if is_multirun(overrides) else None
    command = [
        str(python),
        "-m",
        "autoware_carla_scenario.examples.run",
        *overrides,
        f"driver.policy={policy}",
        f"hydra.sweep.dir={batch_dir}" if batch_dir else f"hydra.run.dir={output_dir}",
    ]
    log_path = output_dir / "scenario.log"
    with take_slot() as slot, open(log_path, "w", encoding="utf-8") as log:
        if batch_dir is not None and jobs > 1:
            # The framework gives each job ports and a ROS domain of its own.
            defaults: dict[str, Any] = {
                "launcher": "local",
                "launcher.jobs": jobs,
                "launcher.port_base": JOBS_PORT_BASE,
            }
            run_env["ROS_DOMAIN_ID"] = str(JOBS_DOMAIN_BASE)
        else:
            defaults = {
                "server.port": slot.server_port,
                "traffic_manager.port": slot.traffic_manager_port,
            }
            run_env["ROS_DOMAIN_ID"] = str(slot.domain_id)
        run_env.update(env or {})
        for key, value in defaults.items():
            if not any(o.startswith(f"{key}=") for o in overrides):
                command.append(f"{key}={value}")
        start = time.monotonic()
        try:
            returncode = _run_scenario(command, run_env, log, timeout_s)
        except subprocess.TimeoutExpired:
            log.write(f"\n[scenario_test] stopped after {timeout_s} s\n")
            returncode = -1
        wall_time_s = time.monotonic() - start
    run = ScenarioRun(
        name=name,
        returncode=returncode,
        output_dir=output_dir,
        wall_time_s=wall_time_s,
        command=command,
        log_path=log_path,
    )
    if batch_dir is not None:
        batch_results = batch_dir / "batch_results.json"
        if batch_results.exists():
            run.cases = json.loads(batch_results.read_text(encoding="utf-8"))
            run.result = batch_result(run.cases)
        if gate:
            run.gate = judge_gate(python, batch_dir, output_dir, run_env)
    else:
        results = sorted(output_dir.glob("*_result.json"))
        if results:
            run.result = json.loads(results[0].read_text(encoding="utf-8"))
    records = output_dir / "planning.jsonl"
    if records.exists():
        run.planning_records = [
            json.loads(line) for line in records.read_text().splitlines() if line
        ]
    video = video or os.environ.get(VIDEO_ENV, "0") == "1"
    if video or (video_on_failure and not run.passed):
        run.videos = draw_videos(python, output_dir, run_env)
    return run


def write_junit(path: Path, run: Optional[ScenarioRun], name: str, skipped: str = "") -> None:
    """The format ``ament_add_test``'s RESULT_FILE expects.

    One ``<testcase>`` per scenario, per case of a batch (``name[case]``), or per criterion of a
    gate (``name[criterion]``): a case may fail and the gate pass. ``run`` is None for a skipped
    test.
    """
    # (name, failure message or None, seconds)
    cases: list[tuple[str, Optional[str], float]] = [
        (
            f"{name}[{case_label(case)}]",
            None if case.get("passed") else str(case.get("message", "")),
            case.get("elapsed_seconds") or 0.0,
        )
        for case in (run.cases if run else None) or []
    ]
    if run is not None and run.gate is not None:
        cases = [
            (f"{name}[{scenario}.{c['name']}]", None if c["passed"] else text, 0.0)
            for scenario, c, text in gate_criteria(run.gate)
        ]
    wall_time_s = run.wall_time_s if run else 0.0
    passed = run is None or run.passed
    # A single run, and a batch that failed outside its cases, is one case.
    if not cases or (not passed and all(failure is None for _, failure, _ in cases)):
        cases = [(name, None if passed else run.message, wall_time_s)]
    tail = ""
    if not passed and run.log_path and run.log_path.exists():
        tail = "\n".join(run.log_path.read_text(errors="replace").splitlines()[-60:])

    suite = ET.Element(
        "testsuite",
        name="planning_scenario",
        tests=str(len(cases)),
        failures=str(sum(failure is not None for _, failure, _ in cases)),
        errors="0",
        skipped=str(int(bool(skipped))),
        time=f"{wall_time_s:.3f}",
    )
    for case_name, failure, seconds in cases:
        case = ET.SubElement(
            suite, "testcase", classname="planning_scenario", name=case_name, time=f"{seconds:.3f}"
        )
        if failure is not None:
            ET.SubElement(case, "failure", message=failure).text = _xml_text(tail)
        elif skipped:
            ET.SubElement(case, "skipped", message=skipped)
    if run is not None:
        ET.SubElement(suite[0], "system-out").text = json.dumps(run.summary(), indent=2)
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(suite).write(path, encoding="utf-8", xml_declaration=True)


def _xml_text(text: str) -> str:
    """Drop the control characters XML cannot hold (a log's terminal colours)."""
    return "".join(c for c in text if c >= " " or c in "\n\t")


def _pair(text: str) -> tuple[str, str]:
    """``name:=value``."""
    name, separator, value = text.partition(":=")
    if not (name and separator):
        raise argparse.ArgumentTypeError(f"{text!r} is not <name>:=<value>")
    return name, value


def _node_pair(text: str) -> tuple[str, str, str]:
    """``node:name:=value``, as ROS's own node-specific rules."""
    left, value = _pair(text)
    node, separator, name = left.partition(":")
    if not (node and separator and name):
        raise argparse.ArgumentTypeError(f"{text!r} is not <node>:<name>:=<value>")
    return node, name, value


def _by_node(rules: Sequence[tuple[str, str, Any]]) -> dict[str, dict[str, Any]]:
    nodes: dict[str, dict[str, Any]] = {}
    for node, name, value in rules:
        nodes.setdefault(node, {})[name] = value
    return nodes


def slice_spec(args: argparse.Namespace) -> dict[str, Any]:
    """The command line's slice: the arguments of a LaunchSlice and of its driver."""
    return {
        "slice": {
            "package": args.launch_package,
            "launch_file": args.launch_file,
            "launch_arguments": dict(args.launch_arg),
            "global_parameter_files": args.global_param_file,
            "include": args.include_node or None,
            "exclude": args.exclude_node,
            "rewire": _by_node(args.remap),
            "parameters": _by_node([(n, k, yaml.safe_load(v)) for n, k, v in args.param]),
            "output_topic": args.output_topic,
        },
        "driver": {"map_source": args.map_source},
    }


def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--name", required=True)
    planners = parser.add_mutually_exclusive_group(required=True)
    planners.add_argument("--launch-file", help="launch file to cut the planners out of")
    planners.add_argument("--policy", help="module:factory building the driver in Python")
    parser.add_argument("--pythonpath", action="append", default=[], help="of --policy")
    cut = parser.add_argument_group("slice", "what --launch-file runs")
    cut.add_argument("--launch-package", help="the package that installs the launch file")

    def rule(flag: str, metavar: str, kind: Any = str) -> None:
        cut.add_argument(flag, action="append", default=[], metavar=metavar, type=kind)

    rule("--launch-arg", "NAME:=VALUE", _pair)
    rule("--global-param-file", "FILE")
    rule("--include-node", "NODE")
    rule("--exclude-node", "NODE")
    rule("--remap", "NODE:FROM:=TO", _node_pair)
    rule("--param", "NODE:NAME:=VALUE", _node_pair)
    cut.add_argument("--output-topic")
    cut.add_argument("--map-source", choices=("scenario", "map_set"), default="scenario")
    parser.add_argument("--scenario-package", help="pip requirement of the scenario package")
    parser.add_argument(
        "--gate",
        action="store_true",
        help="run every case of the logical scenario and judge it by its document's gate",
    )
    parser.add_argument(
        "--jobs", type=_jobs, default=1, help="cases of a batch (--gate) to run at a time"
    )
    parser.add_argument("--video", action="store_true", help="draw every run as an MP4")
    parser.add_argument(
        "--video-on-failure", action="store_true", help="the same, only when the test fails"
    )
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--junit", type=Path)
    parser.add_argument("--timeout", type=float, default=600.0)
    parser.add_argument("--env", action="append", default=[], metavar="KEY=VALUE")
    parser.add_argument("overrides", nargs="*", help="Hydra overrides for the scenario run")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = make_parser()
    args = parser.parse_args(argv)
    if args.launch_file and not args.launch_package:
        parser.error("--launch-file needs --launch-package")
    try:
        python = scenario_python(args.scenario_package)
    except ScenarioEnvironmentError as error:
        print(f"[scenario_test] {error}", file=sys.stderr)
        if args.junit:
            result = {"passed": False, "message": str(error)}
            failed = ScenarioRun(args.name, 1, args.output_dir, 0.0, [], result)
            write_junit(args.junit, failed, args.name)
        return 1
    except ScenarioEnvironmentMissing as missing:
        # Skipped, not failed, unless the environment is required: a machine without pipx
        # still runs the workspace's other tests.
        print(f"[scenario_test] {missing}", file=sys.stderr)
        if os.environ.get("AUTOWARE_PLANNING_SCENARIO_REQUIRED", "0") == "1":
            return 1
        if args.junit:
            write_junit(args.junit, None, args.name, skipped=str(missing))
        return 0
    env = dict(item.split("=", 1) for item in args.env)
    if args.launch_file:
        env[SLICE_ENV] = json.dumps(slice_spec(args))
    run = run_planning_scenario(
        args.name,
        args.policy or SLICE_POLICY,
        args.overrides,
        args.output_dir,
        pythonpath=args.pythonpath,
        env=env,
        timeout_s=args.timeout,
        python=python,
        gate=args.gate,
        video=args.video,
        video_on_failure=args.video_on_failure,
        jobs=args.jobs,
    )
    if args.junit:
        write_junit(args.junit, run, args.name)
    summary = run.summary()
    (args.output_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    print(f"[scenario_test] {'PASSED' if run.passed else 'FAILED'}: {run.message}")
    print(f"[scenario_test] output: {args.output_dir}")
    return 0 if run.passed else 1


if __name__ == "__main__":
    sys.exit(main())
