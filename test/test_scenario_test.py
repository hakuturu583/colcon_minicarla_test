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
"""The scenario test wrapper's reading of a run and of a batch, against a fake runner."""

import json
import os
from pathlib import Path
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from colcon_minicarla_test import LaunchSlice
from colcon_minicarla_test import scenario_test
import pytest

# Stands in for `python -m autoware_carla_scenario.examples.run`: writes what the real runner
# leaves in the directory the run (hydra.run.dir) or the batch (hydra.sweep.dir) is given.
FAKE_RUNNER = r"""
import json, sys
from pathlib import Path
args = sys.argv[1:]
cases = json.loads(Path(__file__).with_name("cases.json").read_text())
gate = Path(__file__).with_name("gate.json")
if "--markdown" in args:  # `-m autoware_carla_scenario.gate.evaluate`
    if not gate.exists():
        sys.exit("no gate record to judge")
    Path(args[args.index("--json") + 1]).write_text(gate.read_text())
    sys.exit(0 if all(v["passed"] for v in json.loads(gate.read_text())["verdicts"]) else 1)
if len(args) == 1:  # `-m autoware_carla_scenario.trajectory_video <output dir>`
    logs = list(Path(args[0]).rglob("*.trajectory.jsonl"))
    for log in logs:
        Path(str(log).replace(".trajectory.jsonl", ".mp4")).touch()
    sys.exit(0 if logs else "no trajectory log found")
dirs = dict(a.split("=", 1) for a in args if a.startswith("hydra."))
if "--multirun" in args:
    out = Path(dirs["hydra.sweep.dir"])
    assert not out.exists() or not any(out.iterdir()), "a batch's directory starts empty"
    out.mkdir(parents=True, exist_ok=True)
    (out / "batch_results.json").write_text(json.dumps(cases))
    sys.exit(0 if all(c["passed"] for c in cases) else 1)
out = Path(dirs["hydra.run.dir"])
(out / "Scenario_result.json").write_text(json.dumps(cases[0]))
(out / "Scenario.trajectory.jsonl").touch()
sys.exit(0 if cases[0]["passed"] else 1)
"""


def _case(passed, spawn_s):
    return {
        "scenario": "planning/stop_sign_sweep#1",
        "overrides": [f"ego.spawn_s={spawn_s}"],
        "passed": passed,
        "message": "stopped" if passed else "did not stop",
        "elapsed_seconds": 12.5,
    }


@pytest.fixture
def fake_python(tmp_path):
    """A 'python' that runs FAKE_RUNNER whatever module it is asked for."""
    runner = tmp_path / "bin" / "runner.py"
    runner.parent.mkdir()
    runner.write_text(FAKE_RUNNER)
    python = tmp_path / "bin" / "python"
    python.write_text(
        "#!/bin/sh\n"
        f'[ "$1" = -c ] && exec {sys.executable} "$@"\n'  # the wrapper asks for site-packages
        f'shift 2\nexec {sys.executable} {runner} "$@"\n'  # -m <module> <overrides>
    )
    python.chmod(0o755)

    def with_cases(*cases):
        (runner.parent / "cases.json").write_text(json.dumps(list(cases)))
        return python

    return with_cases


def _run(python, tmp_path, *overrides):
    return scenario_test.run_planning_scenario(
        "stop_sign", "pkg:factory", list(overrides), tmp_path / "out", python=python
    )


def _junit(run, tmp_path):
    path = tmp_path / "result.xml"
    scenario_test.write_junit(path, run, "stop_sign")
    suite = ET.parse(path).getroot()
    return suite, [
        (case.get("name"), case.find("failure") is not None) for case in suite.iter("testcase")
    ]


def test_is_multirun():
    assert scenario_test.is_multirun(["--multirun", "scenario=a*"])
    assert scenario_test.is_multirun(["-m"])
    assert not scenario_test.is_multirun(["scenario=a", "map=b"])


def test_a_single_run_reads_its_result(fake_python, tmp_path):
    run = _run(fake_python(_case(True, 29)), tmp_path, "scenario=planning/stop_sign")
    assert run.passed and run.cases is None and run.message == "stopped"
    assert _junit(run, tmp_path)[1] == [("stop_sign", False)]


def test_a_batch_passes_when_every_case_passes(fake_python, tmp_path):
    python = fake_python(_case(True, 29), _case(True, 39))
    run = _run(python, tmp_path, "scenario=planning/stop_sign_sweep*", "--multirun")
    assert run.passed, run.message
    assert run.message == "2/2 cases passed"
    # Hydra refuses overrides on both sides of a flag.
    assert run.command[3] == "--multirun"
    assert any(c.startswith("hydra.sweep.dir=") for c in run.command)
    assert not any(c.startswith("hydra.run.dir=") for c in run.command)
    assert [c["case"] for c in run.summary()["cases"]] == ["ego.spawn_s=29", "ego.spawn_s=39"]
    suite, cases = _junit(run, tmp_path)
    assert suite.get("tests") == "2" and suite.get("failures") == "0"
    assert cases == [("stop_sign[ego.spawn_s=29]", False), ("stop_sign[ego.spawn_s=39]", False)]


def test_a_batch_fails_with_the_cases_that_failed(fake_python, tmp_path):
    python = fake_python(_case(True, 29), _case(False, 39))
    run = _run(python, tmp_path, "--multirun", "scenario=planning/stop_sign_sweep*")
    assert not run.passed
    assert run.message == "1/2 cases passed; failed: [ego.spawn_s=39] did not stop"
    suite, cases = _junit(run, tmp_path)
    assert suite.get("failures") == "1"
    assert cases == [("stop_sign[ego.spawn_s=29]", False), ("stop_sign[ego.spawn_s=39]", True)]


def test_a_batch_without_cases_fails(fake_python, tmp_path):
    run = _run(fake_python(), tmp_path, "--multirun", "scenario=nothing*")
    assert not run.passed and run.message == "0/0 cases passed"
    assert _junit(run, tmp_path)[1] == [("stop_sign", True)]


def _gate(passed):
    rate = {"name": "min_success_rate", "passed": passed, "value": 0.5, "comparison": ">="}
    rate.update(threshold=0.5 if passed else 0.9, detail="1 of 2 passed")
    verdict = {"scenario": "stop_sign", "passed": passed, "runs": 2, "passed_runs": 1}
    return {"verdicts": [{**verdict, "criteria": [rate]}]}


def _run_gate(python, tmp_path, *overrides):
    return scenario_test.run_planning_scenario(
        "stop_sign", "pkg:factory", list(overrides), tmp_path / "out", python=python, gate=True
    )


@pytest.mark.parametrize("passed", [True, False])
def test_the_gate_decides_not_the_cases(fake_python, tmp_path, passed):
    python = fake_python(_case(True, 29), _case(False, 39))
    (python.parent / "gate.json").write_text(json.dumps(_gate(passed)))
    run = _run_gate(python, tmp_path, "scenario=planning/stop_sign", "map=town")
    # A batch of the one scenario.
    assert "--multirun" in run.command and "scenario=planning/stop_sig[n]" in run.command
    assert run.passed == passed
    assert ("required >= 0.9" in run.message) != passed
    assert [c["passed"] for c in run.summary()["cases"]] == [True, False]
    suite, cases = _junit(run, tmp_path)
    assert cases == [("stop_sign[stop_sign.min_success_rate]", not passed)]


def test_a_scenario_without_a_gate_fails(fake_python, tmp_path):
    run = _run_gate(fake_python(_case(True, 29)), tmp_path, "scenario=stop_sign*", "--multirun")
    assert "scenario=stop_sign*" in run.command and run.command.count("--multirun") == 1
    assert not run.passed and "no gate record to judge" in run.message
    assert _junit(run, tmp_path)[1] == [("stop_sign", True)]


# Killed after its results were written, and crashed (an uncaught exception exits with 1) before.
@pytest.mark.parametrize("returncode, cases", [(-9, [_case(True, 29)]), (1, None)])
def test_a_batch_that_did_not_finish_fails_whatever_the_gate_says(tmp_path, returncode, cases):
    run = scenario_test.ScenarioRun(
        name="stop_sign", returncode=returncode, output_dir=tmp_path, wall_time_s=1.0, command=[]
    )
    run.cases = cases
    run.gate = {**_gate(True), "exit_code": 0}
    assert not run.passed and "did not finish" in run.message
    assert _junit(run, tmp_path)[1] == [("stop_sign", True)]


@pytest.mark.parametrize("jobs, env, launched", [(1, None, None), (4, None, 4), (4, "2", 2)])
def test_a_batch_asks_the_framework_for_its_jobs(
    fake_python, tmp_path, monkeypatch, jobs, env, launched
):
    monkeypatch.setenv(scenario_test.JOBS_ENV, env or "")
    run = scenario_test.run_planning_scenario(
        "stop_sign",
        "pkg:factory",
        ["--multirun", "scenario=stop_sign"],
        tmp_path / "out",
        python=fake_python(_case(True, 29)),
        jobs=jobs,
    )
    given = dict(part.split("=", 1) for part in run.command if "=" in part)
    assert ("server.port" in given) == (launched is None)
    assert given.get("launcher") == (None if launched is None else "local")
    assert given.get("launcher.jobs") == (None if launched is None else str(launched))


def test_a_single_run_has_no_jobs(fake_python, tmp_path, monkeypatch):
    monkeypatch.setenv(scenario_test.JOBS_ENV, "4")
    run = _run(fake_python(_case(True, 29)), tmp_path)
    assert not any(part.startswith("launcher") for part in run.command)


@pytest.mark.parametrize("jobs", ["0", "-1", "many"])
def test_jobs_are_at_least_one(jobs, capsys):
    with pytest.raises(SystemExit):
        scenario_test.make_parser().parse_args(["--name=x", f"--jobs={jobs}"])
    assert "--jobs" in capsys.readouterr().err


@pytest.mark.parametrize("asked", ["argument", "environment", None])
def test_the_videos_are_drawn_when_asked_for(fake_python, tmp_path, monkeypatch, asked):
    video = tmp_path / "out" / "Scenario.mp4"
    monkeypatch.setenv(scenario_test.VIDEO_ENV, "1" if asked == "environment" else "0")
    run = scenario_test.run_planning_scenario(
        "stop_sign",
        "pkg:factory",
        ["scenario=stop_sign"],
        tmp_path / "out",
        python=fake_python(_case(True, 29)),
        video=asked == "argument",
    )
    assert run.passed
    assert run.summary().get("videos") == ([str(video)] if asked else None)


@pytest.mark.parametrize("passed", [True, False])
def test_on_failure_only_a_failed_test_has_its_videos_drawn(
    fake_python, tmp_path, monkeypatch, passed
):
    monkeypatch.delenv(scenario_test.VIDEO_ENV, raising=False)
    run = scenario_test.run_planning_scenario(
        "stop_sign",
        "pkg:factory",
        ["scenario=stop_sign"],
        tmp_path / "out",
        python=fake_python(_case(passed, 29)),
        video_on_failure=True,
    )
    assert run.passed == passed
    assert run.videos == ([] if passed else [tmp_path / "out" / "Scenario.mp4"])


def test_a_video_that_cannot_be_drawn_is_only_reported(fake_python, tmp_path, capfd):
    empty = tmp_path / "empty"
    empty.mkdir()
    assert scenario_test.draw_videos(fake_python(), empty, dict(os.environ)) == []
    err = capfd.readouterr().err
    assert "no trajectory log found" in err and "not every video was drawn" in err


def test_videos_that_take_too_long_are_given_up(fake_python, tmp_path, capfd):
    out = tmp_path / "out"
    out.mkdir()
    (out / "Scenario.mp4.part").write_text("half")
    assert scenario_test.draw_videos(fake_python(), out, dict(os.environ), timeout_s=0.0) == []
    assert "stopped after" in capfd.readouterr().err
    assert not list(out.iterdir())


@pytest.mark.parametrize("stops", [True, False], ids=["stops", "ignores the signal"])
def test_a_run_that_takes_too_long_ends_with_what_it_started(tmp_path, monkeypatch, stops):
    """The jobs of a batch are processes of the runner's: they are gone when the test returns."""
    job = tmp_path / "job"
    runner = tmp_path / "runner.py"
    runner.write_text(f"""
import signal, subprocess, sys, time
job = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
def stop(*_):
    if {stops}:
        time.sleep(0.3)  # a job takes a moment to stop its simulator
        job.kill()
        job.wait()
        sys.exit(143)
signal.signal(signal.SIGTERM, stop)
open({str(job)!r}, "w").write(str(job.pid))
while True:
    time.sleep(0.1)
""")
    monkeypatch.setattr(scenario_test, "STOP_TIMEOUT_S", 20.0 if stops else 0.5)
    with open(tmp_path / "log", "w") as log, pytest.raises(subprocess.TimeoutExpired):
        scenario_test._run_scenario([sys.executable, str(runner)], dict(os.environ), log, 2.0)
    pid = int(job.read_text())
    deadline = time.monotonic() + (0 if stops else 10)  # a killed orphan is reaped by init
    while _running(pid) and time.monotonic() < deadline:
        time.sleep(0.05)
    assert not _running(pid)


def _running(pid):
    try:
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"
    except (FileNotFoundError, ProcessLookupError):
        return False


def test_the_summary_says_which_case_a_video_shows(tmp_path):
    run = scenario_test.ScenarioRun(
        name="stop_sign", returncode=0, output_dir=tmp_path, wall_time_s=1.0, command=[]
    )
    run.cases = [{**_case(True, 29), "stem": "S"}, {**_case(True, 39), "stem": "S-1"}]
    run.videos = [tmp_path / "S-1.mp4"]
    assert [c.get("video") for c in run.summary()["cases"]] == [None, str(tmp_path / "S-1.mp4")]


def test_no_result_fails_as_one_case(tmp_path):
    run = scenario_test.ScenarioRun(
        name="stop_sign", returncode=1, output_dir=tmp_path, wall_time_s=1.0, command=[]
    )
    assert not run.passed and "left no result" in run.message
    assert _junit(run, tmp_path)[1] == [("stop_sign", True)]


def test_skipped(tmp_path):
    path = Path(tmp_path) / "r.xml"
    scenario_test.write_junit(path, None, "stop_sign", skipped="no environment")
    suite = ET.parse(path).getroot()
    assert suite.get("skipped") == "1" and suite.find("testcase/skipped") is not None


def test_the_command_line_describes_the_slice():
    args = scenario_test.make_parser().parse_args(
        [
            "--name=x",
            "--output-dir=out",
            "--launch-package=my_launch",
            "--launch-file=planning.launch.xml",
            "--launch-arg=is_simulation:=true",
            "--exclude-node=mission_planner",
            "--remap=smoother:~/input/trajectory:=/path",
            "--param=smoother:stop.enabled:=false",
            "--param=smoother:rate:=10.0",
            "--",
            "scenario=stop_sign",
        ]
    )
    spec = scenario_test.slice_spec(args)
    # What the policy builds from it.
    slice_ = LaunchSlice(**json.loads(json.dumps(spec["slice"])))
    assert (slice_.package, slice_.launch_file) == ("my_launch", "planning.launch.xml")
    assert slice_.launch_arguments == {"is_simulation": "true"}
    assert slice_.include is None and slice_.exclude == ["mission_planner"]
    assert slice_.rewire == {"smoother": {"~/input/trajectory": "/path"}}
    assert slice_.parameters == {"smoother": {"stop.enabled": False, "rate": 10.0}}
    assert args.overrides == ["scenario=stop_sign"]


@pytest.mark.parametrize("rule", ["--remap=~/input:=/path", "--param=rate:=1", "--launch-arg=x"])
def test_a_malformed_rule_is_refused(rule):
    with pytest.raises(SystemExit):
        scenario_test.make_parser().parse_args(
            ["--name=x", "--output-dir=out", "--launch-file=f", rule]
        )
