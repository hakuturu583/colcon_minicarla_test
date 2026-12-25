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
"""What a scenario run must not share with another on the same machine, taken as one slot.

colcon tests packages in parallel, and each scenario test starts a mini-carla of its own. Two
on one port would fail, or worse, one test would drive the other's world: the scenario
framework uses a server that already answers. A slot is a range of ports and a ROS domain,
held by a file lock until the run ends, however it ends.
"""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass
import fcntl
import os
from pathlib import Path
import socket
import tempfile
from typing import Iterator

SLOTS = 100
#: Below Linux's ephemeral ports (32768 on), so no outgoing connection takes one.
PORT_BASE = 21000
#: RPC, streaming (RPC + 1), TrafficManager, and one spare.
PORTS_PER_SLOT = 4
#: Clear of the default domain and of the ones launch_testing picks (1..100).
DOMAIN_BASE = 101


@dataclass(frozen=True)
class RunSlot:
    index: int

    @property
    def server_port(self) -> int:
        return PORT_BASE + self.index * PORTS_PER_SLOT

    @property
    def traffic_manager_port(self) -> int:
        return self.server_port + 2

    @property
    def domain_id(self) -> int:
        return DOMAIN_BASE + self.index


def _ports_free(slot: RunSlot) -> bool:
    for port in range(slot.server_port, slot.server_port + PORTS_PER_SLOT):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            # As a server binds: a port in TIME_WAIT from an earlier run is free.
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.bind(("127.0.0.1", port))
            except OSError:
                return False
    return True


def lock_directory() -> Path:
    """Where this user's scenario tests keep their file locks."""
    directory = Path(tempfile.gettempdir()) / f"colcon_minicarla_test-{os.getuid()}"
    directory.mkdir(mode=0o700, exist_ok=True)
    return directory


@contextmanager
def take_slot() -> Iterator[RunSlot]:
    """Hold the first slot no other scenario test holds and nothing else listens on."""
    directory = lock_directory()
    for index in range(SLOTS):
        with open(directory / f"slot-{index}.lock", "w", encoding="utf-8") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                continue
            slot = RunSlot(index)
            if _ports_free(slot):
                yield slot
                return
    raise RuntimeError(f"all {SLOTS} scenario run slots are taken (locks in {directory})")
