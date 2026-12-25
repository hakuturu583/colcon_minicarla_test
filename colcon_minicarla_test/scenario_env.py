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
"""The scenario environment: what ``pipx run`` makes, and caches, for a scenario package.

It holds a scenario package (by default Autoware's public one,
https://github.com/autowarefoundation/autoware_eval_scenarios) and the release of the scenario
framework (``autoware-carla-scenario``, with mini-carla) that package pins. pipx caches one
environment per requirement, and makes it again after 14 days.
"""

from __future__ import annotations

import fcntl
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
from typing import Any
from typing import Optional

from .run_slot import lock_directory

#: The scenario package (a pip requirement) of a test that names none.
DEFAULT_SCENARIO_PACKAGE = (
    "stop-sign-scenario @ git+https://github.com/autowarefoundation/autoware_eval_scenarios"
    "@fccf949031b13df219eb5d2e85d566dad8ee258f"
)
#: The framework with its map support; the scenario package pins the release.
FRAMEWORK = "autoware-carla-scenario[map]"
#: ``add_planning_scenario_test()`` allows for it on top of the test's own TIMEOUT.
INSTALL_TIMEOUT_S = 600.0

# Run in the environment, with the scenario package's name.
_PROBE = """
import importlib.metadata, json, sys
names = {d.metadata["Name"].lower().replace("_", "-") for d in importlib.metadata.distributions()}
print(json.dumps({"python": sys.executable, "prefix": sys.prefix, "ok": sys.argv[1] in names}))
"""


class ScenarioEnvironmentMissing(RuntimeError):
    """There is no scenario environment and no pipx to make one."""


class ScenarioEnvironmentError(RuntimeError):
    """Making the scenario environment failed."""


def scenario_python(package: Optional[str] = None) -> Path:
    """Return the Python of the environment ``pipx run`` has, or makes now, for *package*.

    *package* is a pip requirement with a name: ``name==1.0``, ``name @ git+https://...@commit``.
    ``AUTOWARE_PLANNING_SCENARIO_PYTHON`` names the Python of an existing environment instead.
    """
    explicit = os.environ.get("AUTOWARE_PLANNING_SCENARIO_PYTHON")
    if explicit:
        python = Path(explicit).expanduser()
        if not python.exists():
            raise ScenarioEnvironmentMissing(f"AUTOWARE_PLANNING_SCENARIO_PYTHON: no {python}")
        return python
    package = package or DEFAULT_SCENARIO_PACKAGE
    # colcon tests packages in parallel, and pipx does not lock its cache.
    with open(lock_directory() / "pipx.lock", "w", encoding="utf-8") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        environment = _pipx_run(package)
        if not environment["ok"]:
            # An installation that failed or was killed left it, and pipx takes it for complete.
            shutil.rmtree(environment["prefix"])
            environment = _pipx_run(package)
    if not environment["ok"]:
        raise ScenarioEnvironmentError(f"{environment['prefix']} does not have {package}")
    return Path(environment["python"])


def _pipx_run(package: str) -> dict[str, Any]:
    pipx = shutil.which("pipx")
    if pipx is None:
        raise ScenarioEnvironmentMissing("no pipx to make the scenario environment with")
    name = re.match(r"([\w.-]+)\s*(@|[=<>~!]=|[<>]|$)", package)
    if name is None:
        raise ScenarioEnvironmentError(f"{package!r} is not a pip requirement with a name")
    print(f"[scenario_env] pipx run: {package}", file=sys.stderr, flush=True)
    # Only the interpreter's path is asked for: pipx takes PYTHONPATH, which has ROS's packages,
    # away from what it runs. The planners load into this interpreter, so it has to be the one
    # ROS was built for: ours. The framework is the spec because pipx finds no single name for a
    # URL that is installed along with something else.
    command = [pipx, "run", "--python", sys.executable, "--spec", FRAMEWORK]
    command += ["--pip-args", shlex.quote(package), "python", "-c", _PROBE]
    command.append(name[1].lower().replace("_", "-"))
    try:
        done = subprocess.run(
            command, capture_output=True, text=True, timeout=INSTALL_TIMEOUT_S, check=True
        )
    except subprocess.TimeoutExpired as error:
        raise ScenarioEnvironmentError(f"pipx run took too long: {package}") from error
    except subprocess.CalledProcessError as error:
        tail = "\n".join((error.stdout + error.stderr).splitlines()[-20:])
        raise ScenarioEnvironmentError(f"pipx run failed for {package}\n{tail}") from error
    environment: dict[str, Any] = json.loads(done.stdout.splitlines()[-1])
    return environment
