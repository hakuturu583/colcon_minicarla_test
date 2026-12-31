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

"""The topics of a tick, and what the nodes published in it: the ROS 2 messages as they are."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from typing import Any
from typing import Optional

from builtin_interfaces.msg import Time

#: Autoware's planning inputs: names that need no more than a topic in NodeTickerConfig.inputs.
INPUT_TYPES: dict[str, str] = {
    "odometry": "nav_msgs/msg/Odometry",
    "acceleration": "geometry_msgs/msg/AccelWithCovarianceStamped",
    "predicted_objects": "autoware_perception_msgs/msg/PredictedObjects",
    "traffic_signals": "autoware_perception_msgs/msg/TrafficLightGroupArray",
    "vector_map": "autoware_map_msgs/msg/LaneletMapBin",
    "route": "autoware_planning_msgs/msg/LaneletRoute",
    "path": "autoware_planning_msgs/msg/Path",
    "path_with_lane_id": "autoware_internal_planning_msgs/msg/PathWithLaneId",
    "trajectory": "autoware_planning_msgs/msg/Trajectory",
    "candidate_trajectories": "autoware_internal_planning_msgs/msg/CandidateTrajectories",
    "velocity_limit": "autoware_internal_planning_msgs/msg/VelocityLimit",
}

#: Autoware's planning outputs, likewise for NodeTickerConfig.outputs.
OUTPUT_TYPES: dict[str, str] = {
    "path": "autoware_planning_msgs/msg/Path",
    "path_with_lane_id": "autoware_internal_planning_msgs/msg/PathWithLaneId",
    "trajectory": "autoware_planning_msgs/msg/Trajectory",
    "candidate_trajectories": "autoware_internal_planning_msgs/msg/CandidateTrajectories",
    "scored_candidate_trajectories": (
        "autoware_internal_planning_msgs/msg/ScoredCandidateTrajectories"
    ),
    "planning_factors": "autoware_internal_planning_msgs/msg/PlanningFactorArray",
    "diagnostics": "diagnostic_msgs/msg/DiagnosticArray",
}

#: Inputs a planner subscribes with transient-local durability (Autoware's map and route).
TRANSIENT_LOCAL_INPUTS = frozenset({"vector_map", "route", "velocity_limit"})


def ros_type_name(msg_class: type) -> str:
    """``nav_msgs.msg._odometry.Odometry`` -> ``nav_msgs/msg/Odometry``."""
    package = msg_class.__module__.split(".")[0]
    return f"{package}/msg/{msg_class.__name__}"


@dataclass
class TopicSpec:
    """A topic the test publishes or reads, with the QoS of the node's end of it."""

    topic: str
    msg_type: Any  # a ROS 2 message class
    depth: int = 1
    reliable: bool = True
    transient_local: bool = False

    @property
    def type_name(self) -> str:
        return ros_type_name(self.msg_type)


@dataclass(frozen=True)
class TickState:
    """What an input that is not the simulator's ground truth is made from."""

    stamp: Time
    #: The scenario's first tick: when an input that is sent once goes out.
    first: bool
    ego_pose: Any  # geometry_msgs/Pose of base_link in map


@dataclass
class TickOutput:
    """What the nodes published, by output name, as the messages they published.

    ``output[name]`` is the newest message received on a topic so far, from this tick or an
    earlier one: a node slower than the simulation does not publish every tick, and its last
    output is what its reader would work on. ``output.get(name)`` is ``None`` before the first.
    """

    stamp: Time
    #: The newest message of every output that was ever received.
    latest: dict[str, Any] = field(default_factory=dict)
    #: The messages received since the last tick, oldest first.
    received: dict[str, tuple[Any, ...]] = field(default_factory=dict)
    #: The outputs received during this tick.
    updated_names: frozenset[str] = frozenset()
    #: The sim time each output was last received at.
    received_at: dict[str, float] = field(default_factory=dict)

    def __getitem__(self, name: str) -> Any:
        return self.latest[name]

    def get(self, name: str) -> Optional[Any]:
        """Return the newest message received on ``name``, or None if there was none yet."""
        return self.latest.get(name)

    def all(self, name: str) -> tuple[Any, ...]:
        """Every message received on ``name`` since the last tick, oldest first.

        For a topic that carries several messages a tick, each of which counts. The topic's
        ``TopicSpec.depth`` has to hold them all: a reader keeps no more.
        """
        return self.received.get(name, ())

    def updated(self, name: str) -> bool:
        """Whether ``name`` was received during this tick."""
        return name in self.updated_names

    def age(self, name: str) -> Optional[float]:
        """Sim seconds since ``name`` was last received, or None if it never was."""
        if name not in self.received_at:
            return None
        return to_seconds(self.stamp) - self.received_at[name]


def to_seconds(stamp: Time) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def to_time(seconds: float) -> Time:
    sec = int(seconds // 1)
    nanosec = int(round((seconds - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec, nanosec = sec + 1, nanosec - 1_000_000_000
    return Time(sec=sec, nanosec=nanosec)
