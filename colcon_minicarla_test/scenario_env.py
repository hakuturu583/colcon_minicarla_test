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
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys
import time
from typing import Any
from typing import IO
from typing import Optional

from .run_slot import lock_directory

#: The scenario package (a pip requirement) of a test that names none.
DEFAULT_SCENARIO_PACKAGE = (
    "stop-sign-scenario @ git+https://github.com/autowarefoundation/autoware_eval_scenarios"
    "@4cacc5c0d6040225d91295cee8f2c3f3a115348e#subdirectory=stop_sign_scenario"
)
#: The framework with its map support; the scenario package pins the release.
FRAMEWORK = "autoware-carla-scenario[map]"
#: For all of it, the wait for other tests' installations included:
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
        deadline = time.monotonic() + INSTALL_TIMEOUT_S
        _lock(lock, deadline)
        environment = _pipx_run(package, deadline)
        if not environment["ok"]:
            # An installation that failed or was killed left it, and pipx takes it for complete.
            shutil.rmtree(environment["prefix"])
            environment = _pipx_run(package, deadline)
    if not environment["ok"]:
        raise ScenarioEnvironmentError(f"{environment['prefix']} does not have {package}")
    return Path(environment["python"])


def _pip_args(package: str) -> str:
    """*package* for pip, and for pipx to tell its environments apart by.

    pipx knows a package in a directory (``name @ file:///...``) by the directory's name only, and
    would run the scenario as it was first installed; a digest of its files goes along, as a
    build setting that means nothing.
    """
    # Without the spaces: with uv, newer pipx (1.22) splits a requirement at them.
    args = [re.sub(r"^([\w.-]+)\s*@\s*", r"\1@", package)]
    directory = Path(package.partition("file://")[2])
    if "file://" in package and directory.is_dir():
        digest = hashlib.sha256()
        for path in sorted(p for p in directory.rglob("*") if p.is_file()):
            digest.update(f"{path.relative_to(directory)}\n".encode() + path.read_bytes())
        args += ["--config-settings", f"scenario-digest={digest.hexdigest()[:16]}"]
    return shlex.join(args)


def _lock(lock: IO[str], deadline: float) -> None:
    while True:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return
        except BlockingIOError:
            if time.monotonic() > deadline:
                raise ScenarioEnvironmentError(
                    f"other tests' installations took over {INSTALL_TIMEOUT_S:.0f} s ({lock.name})"
                ) from None
            time.sleep(0.1)


def _pipx_run(package: str, deadline: float) -> dict[str, Any]:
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
    command += ["--pip-args", _pip_args(package), "python", "-c", _PROBE]
    command.append(name[1].lower().replace("_", "-"))
    # A process group of its own: pip and git, which pipx starts, end with it. Otherwise they
    # would go on writing the environment after the lock is released.
    with subprocess.Popen(
        command,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        start_new_session=True,
    ) as process:
        try:
            stdout, stderr = process.communicate(timeout=max(deadline - time.monotonic(), 0.0))
        except BaseException as error:
            os.killpg(process.pid, signal.SIGKILL)
            if isinstance(error, subprocess.TimeoutExpired):
                raise ScenarioEnvironmentError(f"pipx run took too long: {package}") from error
            raise
    if process.returncode != 0:
        tail = "\n".join((stdout + stderr).splitlines()[-20:])
        raise ScenarioEnvironmentError(f"pipx run failed for {package}\n{tail}")
    environment: dict[str, Any] = json.loads(stdout.splitlines()[-1])
    return environment
