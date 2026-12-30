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
"""Making the scenario environment, against a fake pipx."""

from concurrent.futures import ThreadPoolExecutor
import fcntl
import sys
import time
import xml.etree.ElementTree as ET

from colcon_minicarla_test import scenario_env
from colcon_minicarla_test import scenario_test
import pytest

# As pipx: one cached environment per set of arguments, kept, empty, when its installation fails.
FAKE_PIPX = """#!{python}
import json, os, pathlib, sys, time
package = sys.argv[sys.argv.index("--pip-args") + 1]
root = pathlib.Path({root!r})
prefix = root / "cache" / str(abs(hash(package)))
(root / "calls").open("a").write(package + "\\n")
if not prefix.exists():
    time.sleep(0.2)
    prefix.mkdir(parents=True)
    if (root / "broken").exists():
        sys.exit("no such commit")
    (prefix / "python").touch()
ok = (prefix / "python").exists()
print("a line pipx prints")
print(json.dumps(dict(python=str(prefix / "python"), prefix=str(prefix), ok=ok)))
"""


@pytest.fixture
def pipx(tmp_path, monkeypatch):
    """A pipx that records its calls; its installations fail while ``tmp_path/broken`` exists."""
    (tmp_path / "bin").mkdir()
    fake = tmp_path / "bin" / "pipx"
    fake.write_text(FAKE_PIPX.format(python=sys.executable, root=str(tmp_path)))
    fake.chmod(0o755)
    calls = tmp_path / "calls"
    calls.touch()
    monkeypatch.setenv("PATH", f"{tmp_path / 'bin'}:/usr/bin:/bin")
    monkeypatch.setenv("PYTHONHASHSEED", "0")
    monkeypatch.delenv("AUTOWARE_PLANNING_SCENARIO_PYTHON", raising=False)
    monkeypatch.setattr(scenario_env, "lock_directory", lambda: tmp_path)
    return lambda: calls.read_text().splitlines()


def test_tests_in_parallel_share_the_environment(pipx):
    with ThreadPoolExecutor(4) as pool:
        pythons = set(pool.map(lambda _: scenario_env.scenario_python(), range(4)))
    assert len(pythons) == 1 and pythons.pop().exists()
    assert set(pipx()) == {f"'{scenario_env.DEFAULT_SCENARIO_PACKAGE.replace(' @ ', '@')}'"}


def test_a_direct_reference_has_no_spaces_for_pipx_to_split(pipx):
    scenario_env.scenario_python("some-scenario @ git+https://example.com/a@b#subdirectory=c")
    scenario_env.scenario_python("some-scenario==1.0")
    assert pipx() == [
        "'some-scenario@git+https://example.com/a@b#subdirectory=c'",
        "some-scenario==1.0",
    ]


def test_each_package_has_its_own(pipx):
    assert scenario_env.scenario_python("a==1") != scenario_env.scenario_python("a==2")


def test_an_edited_local_package_gets_a_new_environment(pipx, tmp_path):
    document = tmp_path / "scenario" / "document.yaml"
    document.parent.mkdir()
    document.write_text("gate: {min_success_rate: 0.5}")
    package = f"some-scenario @ file://{document.parent}"
    python = scenario_env.scenario_python(package)
    assert scenario_env.scenario_python(package) == python
    document.write_text("gate: {min_success_rate: 1.0}")
    assert scenario_env.scenario_python(package) != python


def test_a_package_without_a_name_is_refused(pipx):
    with pytest.raises(scenario_env.ScenarioEnvironmentError, match="with a name"):
        scenario_env.scenario_python("git+https://github.com/a/b")


def test_an_installation_that_takes_too_long_ends_with_what_it_started(pipx, tmp_path, monkeypatch):
    late = tmp_path / "late"
    (tmp_path / "bin" / "pipx").write_text(f"#!/bin/sh\n(sleep 1; touch {late}) &\nwait\n")
    monkeypatch.setattr(scenario_env, "INSTALL_TIMEOUT_S", 0.3)
    with pytest.raises(scenario_env.ScenarioEnvironmentError, match="too long"):
        scenario_env.scenario_python()
    time.sleep(1.2)
    assert not late.exists()


def test_the_wait_for_other_installations_is_limited(pipx, tmp_path, monkeypatch):
    monkeypatch.setattr(scenario_env, "INSTALL_TIMEOUT_S", 0.3)
    with open(tmp_path / "pipx.lock", "w", encoding="utf-8") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        with pytest.raises(scenario_env.ScenarioEnvironmentError, match="other tests"):
            scenario_env.scenario_python()
    assert not pipx()


def _main(tmp_path):
    """Run the test wrapper; returns its exit code and the reported test case."""
    junit = tmp_path / "result.xml"
    returncode = scenario_test.main(
        ["--name=x", "--policy=m:f", f"--output-dir={tmp_path / 'out'}", f"--junit={junit}"]
    )
    return returncode, ET.parse(junit).getroot().find("testcase")


def test_a_failed_installation_fails_the_test_and_is_tried_again(pipx, tmp_path):
    (tmp_path / "broken").touch()
    returncode, case = _main(tmp_path)
    assert returncode == 1
    assert "no such commit" in case.find("failure").get("message")
    (tmp_path / "broken").unlink()
    assert scenario_env.scenario_python().exists()


def test_without_pipx_the_test_is_skipped_unless_required(pipx, tmp_path, monkeypatch):
    monkeypatch.setattr(scenario_env.shutil, "which", lambda _: None)
    monkeypatch.delenv("AUTOWARE_PLANNING_SCENARIO_REQUIRED", raising=False)
    returncode, case = _main(tmp_path)
    assert returncode == 0 and "no pipx" in case.find("skipped").get("message")
    monkeypatch.setenv("AUTOWARE_PLANNING_SCENARIO_REQUIRED", "1")
    assert _main(tmp_path)[0] == 1


def test_an_environment_named_directly(pipx, tmp_path, monkeypatch):
    python = tmp_path / "python"
    monkeypatch.setenv("AUTOWARE_PLANNING_SCENARIO_PYTHON", str(python))
    with pytest.raises(scenario_env.ScenarioEnvironmentMissing):
        scenario_env.scenario_python()
    python.touch()
    assert scenario_env.scenario_python() == python
    assert not pipx()
