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

"""PlannerAdapter behind autoware_carla_scenario's existing driver-policy hook.

autoware_carla_scenario already hands the ego to a policy in its own process, called from its
ScenarioRunner's tick loop (``ego.entity=carla_driver driver.policy=module:factory
driver.transport=direct``), and tracks the policy's plan with its TrajectoryFollower. This module
is that policy: every policy step it builds a PlanningInput from the step's ground truth, ticks
the planners, and returns their trajectory. The runner, the simulator (mini-carla or CARLA), the
follower, the conditions and the result files are the framework's own.

Imported only where autoware_carla_scenario is installed (carla_driver_interface comes with it).
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import logging
import math
import os
from pathlib import Path
from typing import Any
from typing import Callable
from typing import Optional

from carla_driver_interface.driver import BaseDriver
from carla_driver_interface.driver import DriveContext
from carla_driver_interface.driver import DriveResult
from carla_driver_interface.driver import SessionState
from carla_driver_interface.geometry import Pose as RigPose
from carla_driver_interface.geometry import Trajectory as RigTrajectory
import numpy as np

from .adapter import PlannerAdapter
from .adapter import PlannerConfig
from . import ground_truth as gt
from .interfaces import PlanningInput
from .interfaces import PlanningOutput
from .interfaces import TickState
from .interfaces import to_time
from .launch_slice import LaunchSlice
from .launch_slice import SLICE_ENV

_LOG = logging.getLogger(__name__)


@dataclass
class ScenarioDriverConfig:
    #: The planners: a config, or a factory given the scenario's Lanelet2 map path
    #: (``map_source``), so one pipeline runs on every scenario's map.
    planner: PlannerConfig | Callable[[str], PlannerConfig]
    #: Close the loop on the planners' trajectory; False: the ego follows the route
    #: (carla_driver_interface's route_follower) and the planners are only evaluated.
    closed_loop: bool = True
    #: Constant-velocity prediction of the ground-truth objects.
    prediction_horizon_s: float = 8.0
    prediction_step_s: float = 0.5
    #: Where each tick's evaluation record goes (JSON lines); None: $PLANNING_SCENARIO_LOG or none.
    log_path: Optional[str] = None
    lanelet_search_radius_m: float = 2.0
    #: Where the planners' Lanelet2 map comes from. ``"scenario"``: the file the scenario's
    #: MapManager loaded, in its MGRS frame.
    #: ``"map_set"``: the map set the runtime writes under ``driver.map_dir`` at scenario
    #: start (``ctx.map``) -- the world's OpenDRIVE converted by roadgen, or
    #: ``driver.lanelet2_path`` copied -- whose frame is ``local`` (offset 0). The only source
    #: for a scenario with an OpenDRIVE map and no Lanelet2 one. The planners then start on
    #: the first tick, when the map set is known.
    map_source: str = "scenario"


@dataclass
class _Session:
    #: Where the ticks' records go.
    log: Any
    #: map = local + offset.
    offset: tuple[float, float, float] = (0.0, 0.0, 0.0)
    #: The Lanelet2 map routes are matched on, and its routing graph.
    lanelet_map: Any = None
    routing_graph: Any = None
    planner: Optional[PlannerAdapter] = None
    ticks: int = 0
    route_sent: bool = False


class PlanningScenarioDriver(BaseDriver):
    """Autoware planners, in this process, as the ego's driver policy."""

    name = "autoware_planning"

    def __init__(self, config: ScenarioDriverConfig) -> None:
        if config.map_source not in ("scenario", "map_set"):
            raise ValueError(
                f"map_source must be 'scenario' or 'map_set', not {config.map_source!r}"
            )
        self.config = config
        self._session: Optional[_Session] = None
        self._fallback: Optional[BaseDriver] = None
        if not config.closed_loop:
            from carla_driver_interface.policies.route_follower import RouteFollowerPolicy

            self._fallback = RouteFollowerPolicy()

    # -- session ---------------------------------------------------------------------------

    def on_session_start(self, session: SessionState) -> None:
        log_path = self.config.log_path or os.environ.get("PLANNING_SCENARIO_LOG")
        log = None
        if log_path:
            Path(log_path).parent.mkdir(parents=True, exist_ok=True)
            log = open(log_path, "a", encoding="utf-8")
        s = self._session = _Session(log)
        if self.config.map_source == "map_set":
            # The map set is named by the first step's renderer data: start there.
            return
        from autoware_carla_scenario.coordinate.map_manager import MapManager

        manager = MapManager.get_instance()
        ox, oy = manager.mgrs_offset
        # local is CARLA's world with y mirrored (the OpenDRIVE frame); map is the Lanelet2
        # map's own frame (its local_x / local_y): xy differ by the MGRS offset, z by z_offset.
        s.offset = (float(ox), float(oy), float(manager.z_offset))
        s.lanelet_map, s.routing_graph = manager.lanelet_map, manager.routing_graph
        # The driver runs in the scenario's process, so this is the map of the running case.
        self._start_planners(s, str(manager.lanelet2_path))
        _LOG.info("planners started for session %s (map offset %s)", session.uuid, s.offset)

    def _start_planners(self, s: _Session, lanelet2_map_path: str) -> None:
        config = self.config.planner
        if not isinstance(config, PlannerConfig):
            config = config(lanelet2_map_path)
        s.planner = PlannerAdapter(config)
        s.planner.start()

    def _start_on_map_set(self, s: _Session, ctx: DriveContext) -> None:
        if ctx.map is None:
            raise RuntimeError(
                "map_source='map_set' needs the runtime's map set: run with driver.map_dir set "
                "(and driver.send_renderer_data); the policy got no ctx.map"
            )
        from autoware_carla_scenario.coordinate.map_manager import build_routing_graph
        from autoware_carla_scenario.coordinate.projection import load_lanelet2
        import lanelet2
        import lanelet2.traffic_rules

        path = str(ctx.map.path)
        # The set's Lanelet2 map is in the local (OpenDRIVE) frame through its local_x/local_y.
        s.lanelet_map, _, _ = load_lanelet2(Path(path), lanelet2.io.Origin(0.0, 0.0), "local_xy")
        s.routing_graph = build_routing_graph(
            s.lanelet_map, lanelet2.traffic_rules.Participants.Vehicle
        )
        self._start_planners(s, path)
        _LOG.info("planners started on map set %s (%s)", ctx.map.map_id, path)

    def on_session_close(self, session: SessionState) -> None:
        if self._session is None:
            return
        if self._session.planner is not None:
            self._session.planner.close()
        if self._session.log is not None:
            self._session.log.close()
        _LOG.info("planners closed after %d ticks", self._session.ticks)
        self._session = None

    # -- tick ------------------------------------------------------------------------------

    def drive(self, ctx: DriveContext) -> DriveResult:
        s = self._session
        assert s is not None, "drive() outside a session"
        seconds = ctx.time_now_us * 1e-6
        if s.planner is None:
            self._start_on_map_set(s, ctx)
        assert s.planner is not None
        inputs = self.build_input(ctx, s)
        output = s.planner.tick(inputs)
        s.ticks += 1
        record = self._record(seconds, ctx, output, s)
        if s.log is not None:
            s.log.write(json.dumps(record) + "\n")
            s.log.flush()

        if self._fallback is not None:
            result = self._fallback.drive(ctx)
        else:
            result = DriveResult(trajectory_in_rig=self._plan_in_rig(ctx, output, s))
        result.debug_scalars.update(
            {k: float(v) for k, v in record.items() if isinstance(v, (int, float))}
        )
        return result

    def build_input(self, ctx: DriveContext, s: _Session) -> PlanningInput:
        seconds = ctx.time_now_us * 1e-6
        stamp = to_time(seconds)
        session = ctx.session
        with session.lock:
            local_to_rig = session.latest_pose()
            dyn = session.latest_dynamic_state()
            route_rig = np.array(session.route_waypoints_in_rig, dtype=np.float64)
        assert local_to_rig is not None, "no ego pose"
        ego_map = self._to_map_pose(local_to_rig, s.offset)
        lin = _vec(dyn.linear_velocity) if dyn is not None else (0.0, 0.0, 0.0)
        ang = _vec(dyn.angular_velocity) if dyn is not None else (0.0, 0.0, 0.0)
        acc = _vec(dyn.linear_acceleration) if dyn is not None else (0.0, 0.0, 0.0)

        assert s.planner is not None
        config = s.planner.config
        # Only what the planners were configured to read is built.
        inputs = PlanningInput(stamp=stamp)
        if "odometry" in config.inputs:
            inputs.odometry = gt.ego_odometry(stamp, ego_map, lin, ang)
        if "acceleration" in config.inputs:
            inputs.acceleration = gt.ego_acceleration(stamp, acc)
        if "predicted_objects" in config.inputs:
            inputs.predicted_objects = gt.predicted_objects(
                stamp,
                _actors(ctx, s.offset),
                self.config.prediction_horizon_s,
                self.config.prediction_step_s,
            )
        if "route" in config.inputs and not s.route_sent and len(route_rig) >= 2:
            route_map = local_to_rig.transform_points(route_rig) + np.asarray(s.offset)
            inputs.route = self._route(s, stamp, ego_map, route_map)
            s.route_sent = inputs.route is not None
        tick = TickState(stamp, s.ticks == 0, ego_map)
        for name, make in config.input_sources.items():
            message = make(tick)
            if message is not None:
                inputs.extra[name] = message
        return inputs

    @staticmethod
    def _to_map_pose(local_to_rig: RigPose, offset) -> Any:
        p = local_to_rig.position
        return gt.make_pose(
            p[0] + offset[0], p[1] + offset[1], p[2] + offset[2], local_to_rig.quat_xyzw
        )

    def _route(self, s: _Session, stamp, ego_map, route_map: np.ndarray):
        """Match the route window onto the scenario's Lanelet2 map, as lanelets."""
        import lanelet2

        llmap, graph = s.lanelet_map, s.routing_graph
        sequence: list[int] = []
        # The route point the goal sits on: the last one the matched lanelets hold.
        end = len(route_map) - 1
        for i in range(len(route_map)):
            j = min(i + 1, len(route_map) - 1)
            k = max(j - 1, 0)
            heading = math.atan2(
                route_map[j][1] - route_map[k][1], route_map[j][0] - route_map[k][0]
            )
            point = lanelet2.core.BasicPoint2d(float(route_map[i][0]), float(route_map[i][1]))
            best = None
            for dist, ll in lanelet2.geometry.findWithin2d(
                llmap.laneletLayer, point, self.config.lanelet_search_radius_m
            ):
                yaw = _lanelet_heading(ll, point)
                dyaw = abs(math.remainder(yaw - heading, 2 * math.pi))
                if dyaw > math.radians(45):
                    continue
                connects = (
                    not sequence
                    or ll.id == sequence[-1]
                    or any(n.id == ll.id for n in graph.following(llmap.laneletLayer[sequence[-1]]))
                )
                score = (not connects, dist, dyaw)
                if best is None or score < best[0]:
                    best = (score, ll.id)
            if best is None or (sequence and sequence[-1] == best[1]):
                continue
            if best[1] in sequence[:-1]:
                # A long window comes round a loop onto lanelets it has taken (a ring
                # road): a Lanelet2 route takes each lanelet once, so it ends there.
                end = max(i - 1, 1)
                break
            if (
                len(sequence) >= 2
                and best[0][0]
                and any(n.id == best[1] for n in graph.following(llmap.laneletLayer[sequence[-2]]))
            ):
                # Lanelets of one junction start where its approach ends, and alike: the
                # first point of a junction can match a sibling of the lanelet the route
                # takes (a left turn for the straight ahead).  Once the route parts from
                # it, take the lanelet it does follow in its place, rather than after it.
                sequence[-1] = best[1]
            else:
                sequence.append(best[1])
        if not sequence:
            _LOG.error("the route matched no lanelet of the map")
            return None
        last = route_map[end]
        prev = route_map[end - 1]
        goal = gt.make_pose(
            last[0],
            last[1],
            last[2],
            gt.quat_xyzw(math.atan2(last[1] - prev[1], last[0] - prev[0])),
        )
        _LOG.info("route over lanelets %s", sequence)
        return gt.lanelet_route(stamp, ego_map, goal, sequence)

    def _plan_in_rig(self, ctx: DriveContext, output: PlanningOutput, s: _Session) -> RigTrajectory:
        session = ctx.session
        with session.lock:
            local_to_rig = session.latest_pose()
        plan = RigTrajectory.empty()
        timed = []
        if output.trajectory is not None:
            ego = local_to_rig.position
            timed = gt.trajectory_to_timed_poses(
                output.trajectory,
                ctx.time_now_us * 1e-6,
                ego_xy=(ego[0] + s.offset[0], ego[1] + s.offset[1]),
            )
        if len(timed) < 2:
            # No plan (yet): hold the ego where it is.
            for i in range(10):
                plan.append(ctx.time_now_us + (i + 1) * 100_000, local_to_rig)
            return plan.transform(local_to_rig.inverse())
        now_us = ctx.time_now_us
        for p in timed:
            t_us = int(round(p.t * 1e6))
            if t_us <= now_us or (len(plan) and t_us <= plan.timestamps_us[-1]):
                continue
            plan.append(
                t_us,
                RigPose(
                    (p.x - s.offset[0], p.y - s.offset[1], p.z - s.offset[2]), gt.quat_xyzw(p.yaw)
                ),
            )
        return plan.transform(local_to_rig.inverse())

    def _record(self, seconds: float, ctx: DriveContext, output: PlanningOutput, s: _Session):
        record: dict[str, Any] = {"t": seconds, "tick": s.ticks}
        for name in [*s.planner.config.outputs, *s.planner.config.extra_outputs]:
            record[f"updated.{name}"] = int(output.updated(name))
            age = output.age(name)
            if age is not None:
                record[f"age.{name}"] = age
        for name, wall in s.planner.last_spin_s.items():
            record[f"spin_s.{name}"] = wall
        traj = output.trajectory
        if traj is not None:
            v = [p.longitudinal_velocity_mps for p in traj.points]
            record["trajectory.points"] = len(v)
            record["trajectory.finite"] = int(
                all(
                    math.isfinite(x)
                    for p in traj.points
                    for x in (p.pose.position.x, p.pose.position.y, p.longitudinal_velocity_mps)
                )
            )
            if v:
                record["trajectory.v0"] = v[0]
                record["trajectory.v_max"] = max(v)
                stop = next((i for i, x in enumerate(v) if abs(x) < 1e-3), None)
                if stop is not None:
                    pts = traj.points
                    record["trajectory.stop_distance_m"] = sum(
                        math.dist(
                            (a.pose.position.x, a.pose.position.y),
                            (b.pose.position.x, b.pose.position.y),
                        )
                        for a, b in zip(pts[:stop], pts[1 : stop + 1])
                    )
        with ctx.session.lock:
            dyn = ctx.session.latest_dynamic_state()
            local_to_rig = ctx.session.latest_pose()
        if traj is not None and traj.points and local_to_rig is not None:
            ex = local_to_rig.position[0] + s.offset[0]
            ey = local_to_rig.position[1] + s.offset[1]
            d = [math.dist((p.pose.position.x, p.pose.position.y), (ex, ey)) for p in traj.points]
            i = d.index(min(d))
            record["trajectory.nearest_m"] = d[i]
            record["trajectory.v_at_ego"] = traj.points[i].longitudinal_velocity_mps
        if dyn is not None:
            record["ego.speed_mps"] = math.hypot(dyn.linear_velocity.x, dyn.linear_velocity.y)
        return record


def _vec(v) -> tuple[float, float, float]:
    return (float(v.x), float(v.y), float(v.z))


def _actors(ctx: DriveContext, offset: tuple[float, float, float]) -> list[gt.ActorState]:
    """Return the road users other than the ego, in ``map``."""
    if ctx.renderer_data is None:
        return []
    actors = []
    for a in ctx.renderer_data.actors:
        p = RigPose.from_proto(a.pose_local_to_aabb)
        vx, vy, vz = _vec(a.dynamic_state.linear_velocity)
        actors.append(
            gt.ActorState(
                actor_id=a.track_id,
                type_id=a.type_id,
                x=float(p.position[0]) + offset[0],
                y=float(p.position[1]) + offset[1],
                z=float(p.position[2]) + offset[2],
                yaw=p.yaw,
                length=a.aabb.size_x,
                width=a.aabb.size_y,
                height=a.aabb.size_z,
                vx=vx,
                vy=vy,
                vz=vz,
            )
        )
    return actors


def _lanelet_heading(ll, point) -> float:
    import lanelet2

    center = ll.centerline
    best = None
    for a, b in zip(center, list(center)[1:]):
        d = lanelet2.geometry.distance(
            lanelet2.core.BasicPoint2d(point.x, point.y),
            lanelet2.core.BasicPoint2d((a.x + b.x) / 2, (a.y + b.y) / 2),
        )
        if best is None or d < best[0]:
            best = (d, math.atan2(b.y - a.y, b.x - a.x))
    return best[1] if best else 0.0


def slice_driver(launch_slice: LaunchSlice, **config: Any) -> PlanningScenarioDriver:
    """Drive the ego with planners cut out of a launch file (:class:`LaunchSlice`).

    The slice is built per scenario from the map it loaded; ``config`` is the rest of the
    :class:`ScenarioDriverConfig`.
    """
    config.setdefault("closed_loop", os.environ.get("PLANNING_SCENARIO_OPEN_LOOP", "0") != "1")
    return PlanningScenarioDriver(
        ScenarioDriverConfig(planner=launch_slice.planner_config, **config)
    )


def slice_from_env() -> PlanningScenarioDriver:
    """Drive with the slice given on scenario_test's command line (``--launch-file`` ...).

    The scenario framework calls a policy factory without arguments, so the slice comes as
    JSON in :data:`~colcon_minicarla_test.launch_slice.SLICE_ENV`.
    """
    spec = json.loads(os.environ[SLICE_ENV])
    return slice_driver(LaunchSlice(**spec["slice"]), **spec["driver"])
