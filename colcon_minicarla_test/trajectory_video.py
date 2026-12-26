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
"""A bird's-eye video (MP4) of a scenario run, drawn from its trajectory log.

The scenario framework leaves a ``<name>.trajectory.jsonl`` beside each run's result: every
vehicle, pedestrian and traffic light, once per tick, with the ego's route and plan. This draws
it over the run's Lanelet2 map, north up and centred on the ego, in the scenario's own time::

    python3 -m colcon_minicarla_test.trajectory_video <log or directory> ...

``X.trajectory.jsonl`` becomes ``X.mp4`` beside it; of a directory, every log under it.
:mod:`~colcon_minicarla_test.scenario_test` does this at the end of a test with ``--video``.

It needs Pillow and the ``ffmpeg`` command, and neither ROS nor the simulator.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from dataclasses import field
import functools
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from typing import Any
from typing import Iterator
from typing import Optional
from typing import Sequence
import xml.etree.ElementTree as ET

from PIL import Image
from PIL import ImageDraw
from PIL import ImageFont

LOG_SUFFIX = ".trajectory.jsonl"
#: The last picture, with the verdict, stays this long.
HOLD_S = 2.0
#: Shapes are drawn this many times larger, then reduced: Pillow does not antialias.
SUPERSAMPLE = 2

Point = tuple[float, float]
Color = tuple[int, int, int]

BACKGROUND: Color = (24, 26, 30)
ROAD: Color = (58, 62, 70)
CROSSWALK: Color = (84, 88, 98)
BOUNDARY: Color = (128, 134, 144)
STOP_LINE: Color = (240, 240, 240)
TEXT: Color = (235, 235, 235)
EGO: Color = (64, 196, 255)
VEHICLE: Color = (255, 167, 64)
WALKER: Color = (255, 120, 200)
PROP: Color = (170, 140, 110)
ROUTE: Color = (52, 84, 104)
PLAN: Color = (96, 230, 130)
COLLISION: Color = (255, 64, 64)
LIGHTS: dict[str, Color] = {
    "Red": (255, 64, 64),
    "Yellow": (255, 210, 64),
    "Green": (64, 220, 96),
}
LEGEND = (("ego", EGO), ("vehicle", VEHICLE), ("pedestrian", WALKER), ("plan", PLAN))


def video_path(log: Path) -> Path:
    """Where the video of *log* goes: ``X.mp4`` for ``X.trajectory.jsonl``."""
    name = log.name
    return log.with_name((name[: -len(LOG_SUFFIX)] if name.endswith(LOG_SUFFIX) else name) + ".mp4")


def read_records(log: Path) -> Iterator[dict[str, Any]]:
    """The log's records. A run that was killed may have cut its last line off: it is left out."""
    with open(log, encoding="utf-8") as lines:
        for number, line in enumerate(lines, 1):
            try:
                record = json.loads(line)
            except json.JSONDecodeError as error:
                if next(lines, None) is None:
                    return
                raise ValueError(f"{log}:{number}: not JSON: {error}") from error
            yield record


# -- the map -------------------------------------------------------------------------------


@dataclass
class Shape:
    """A polygon (``fill``) or a line of the map, in the CARLA world's x and y."""

    points: list[Point]
    color: Color
    fill: bool = False
    width_m: float = 0.15
    #: min x, min y, max x, max y
    box: tuple[float, float, float, float] = field(init=False)

    def __post_init__(self) -> None:
        xs, ys = zip(*self.points)
        self.box = (min(xs), min(ys), max(xs), max(ys))


@functools.lru_cache(maxsize=2)  # the cases of a batch share their map
def read_lanelet2(path: str, offset: Point) -> list[Shape]:
    """The lanelets, their boundaries and the stop lines of a Lanelet2 map.

    *offset* is the log's ``mgrs_offset``. The world is the map's ``local_x`` / ``local_y`` less
    the offset, with y mirrored; a node without them is left out.
    """
    nodes: dict[str, Point] = {}
    ways: dict[str, list[Point]] = {}
    stop_lines: list[Shape] = []
    lanelets: list[tuple[list[Point], list[Point], str]] = []
    root = None
    for event, element in ET.iterparse(path, events=("start", "end")):
        if root is None:
            root = element
        if event == "start" or element.tag not in ("node", "way", "relation"):
            continue
        tags = {tag.get("k"): tag.get("v") for tag in element.iter("tag")}
        if element.tag == "node":
            if "local_x" in tags and "local_y" in tags:
                x, y = float(tags["local_x"] or "nan"), float(tags["local_y"] or "nan")
                nodes[element.get("id", "")] = (x - offset[0], offset[1] - y)
        elif element.tag == "way":
            refs = (nd.get("ref", "") for nd in element.iter("nd"))
            points = [nodes[ref] for ref in refs if ref in nodes]
            ways[element.get("id", "")] = points
            if tags.get("type") == "stop_line" and len(points) > 1:
                stop_lines.append(Shape(points, STOP_LINE, width_m=0.4))
        elif tags.get("type") == "lanelet":
            bounds: dict[str, list[Point]] = {"left": [], "right": []}
            for member in element.iter("member"):
                role = member.get("role", "")
                if role in bounds:
                    bounds[role] = _join(bounds[role], ways.get(member.get("ref", ""), []))
            if len(bounds["left"]) > 1 and len(bounds["right"]) > 1:
                lanelets.append((bounds["left"], bounds["right"], tags.get("subtype") or ""))
        root.clear()  # an Autoware map can be 100 MB
    areas, lines = [], []
    # Crosswalks over the roads they cross.
    for left, right, subtype in sorted(lanelets, key=lambda lanelet: lanelet[2] == "crosswalk"):
        color = CROSSWALK if subtype == "crosswalk" else ROAD
        areas.append(Shape(_join(left, right), color, fill=True))
        lines += [Shape(left, BOUNDARY), Shape(right, BOUNDARY)]
    return areas + lines + stop_lines


def _join(line: list[Point], more: list[Point]) -> list[Point]:
    """*line* and then *more*, each the way round that leaves the shortest gap between them."""
    if not line or not more:
        return line or more
    options = [(a, b) for a in (line, line[::-1]) for b in (more, more[::-1])]
    a, b = min(options, key=lambda option: math.dist(option[0][-1], option[1][0]))
    return a + b


# -- the picture ---------------------------------------------------------------------------


@dataclass
class Scene:
    """What the log has said up to a tick."""

    title: str
    shapes: list[Shape] = field(default_factory=list)
    t: float = 0.0
    #: ``actor`` and ``prop`` records, by id.
    bodies: dict[int, dict[str, Any]] = field(default_factory=dict)
    props: dict[int, dict[str, Any]] = field(default_factory=dict)
    #: The tick's actor rows: id, x, y, z, roll, pitch, yaw, vx, vy, vz.
    actors: list[list[Any]] = field(default_factory=list)
    light_stops: dict[str, list[list[Any]]] = field(default_factory=dict)
    light_states: dict[str, str] = field(default_factory=dict)
    route: list[Point] = field(default_factory=list)
    plan: list[Point] = field(default_factory=list)
    collided: set[int] = field(default_factory=set)
    result: Optional[dict[str, Any]] = None
    ended: bool = False
    #: The view's centre: the ego, where it was last seen.
    center: Point = (0.0, 0.0)

    def update(self, record: dict[str, Any]) -> None:
        kind = record["type"]
        if kind == "tick":
            self.t = record["t"]
            self.actors = [row for row in record["actors"] if None not in (row[1], row[2], row[6])]
            self.light_states.update(record.get("lights") or {})
            followed = self.ego() or (self.actors[0] if self.actors else None)
            if followed is not None:
                self.center = (followed[1], followed[2])
        elif kind == "actor":
            self.bodies[record["id"]] = record
        elif kind == "prop":
            self.props[record["id"]] = record
        elif kind == "prop_gone":
            self.props.pop(record["id"], None)
        elif kind == "traffic_light":
            self.light_stops[str(record["id"])] = record["stops"]
        elif kind == "route":
            self.route = _finite(record["points"])
        elif kind == "plan":
            self.plan = _finite([point[1:3] for point in record["points"]])
        elif kind == "collision":
            self.collided.update(i for i in record["ids"] if i is not None)
        elif kind == "result":
            self.result = record
        elif kind == "map" and record.get("lanelet2"):
            path = record["lanelet2"]["path"]
            offset = record.get("mgrs_offset") or (0.0, 0.0)
            try:
                self.shapes = read_lanelet2(path, (offset[0], offset[1]))
            except (OSError, ET.ParseError) as error:
                print(f"[trajectory_video] drawn without the map: {error}", file=sys.stderr)

    def is_ego(self, actor: int) -> bool:
        return self.bodies.get(actor, {}).get("role", "").lower() in ("ego", "hero")

    def ego(self) -> Optional[list[Any]]:
        return next((row for row in self.actors if self.is_ego(row[0])), None)


def _finite(points: Sequence[Sequence[Any]]) -> list[Point]:
    return [(p[0], p[1]) for p in points if p[0] is not None and p[1] is not None]


def _box(x: float, y: float, yaw_deg: float, body: dict[str, Any]) -> list[Point]:
    """The body's bounding box from above, front left corner first, and the middle of its front."""
    ex, ey = ((v or 0.5) for v in (body.get("extent") or (0.5, 0.5))[:2])
    cx, cy = ((v or 0.0) for v in (body.get("center") or (0.0, 0.0))[:2])
    cos, sin = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    corners = [(ex, -ey), (ex, ey), (-ex, ey), (-ex, -ey), (ex, 0.0)]
    return [
        (x + (cx + dx) * cos - (cy + dy) * sin, y + (cx + dx) * sin + (cy + dy) * cos)
        for dx, dy in corners
    ]


def _font(size: int) -> Any:
    for name in ("DejaVuSans.ttf", "LiberationSans-Regular.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    try:
        return ImageFont.load_default(size)
    except TypeError:  # before Pillow 10.1: one small bitmap font
        return ImageFont.load_default()


class Renderer:
    """Draws a :class:`Scene`: CARLA's x to the right and y down, which is north up."""

    def __init__(self, size: tuple[int, int], width_m: float) -> None:
        self.size = size
        self.scale = size[0] * SUPERSAMPLE / width_m
        self.half_m = (width_m / 2, width_m / 2 * size[1] / size[0])
        self.font = _font(size[1] // 36)
        self.large = _font(size[1] // 24)

    def draw(self, scene: Scene) -> Image.Image:
        width, height = self.size
        image = Image.new("RGB", (width * SUPERSAMPLE, height * SUPERSAMPLE), BACKGROUND)
        draw = ImageDraw.Draw(image)
        left, top = scene.center[0] - self.half_m[0], scene.center[1] - self.half_m[1]
        right, bottom = scene.center[0] + self.half_m[0], scene.center[1] + self.half_m[1]
        scale = self.scale

        def pixels(points: Sequence[Point]) -> list[Point]:
            return [((x - left) * scale, (y - top) * scale) for x, y in points]

        def line(points: Sequence[Point], color: Color, width_m: float) -> None:
            if len(points) > 1:
                # Only a wide line shows gaps at its corners, and rounding them is slow.
                joint = "curve" if width_m > 0.2 else None
                draw.line(pixels(points), color, max(round(width_m * scale), 1), joint=joint)

        def body(corners: list[Point], color: Color, outline: Optional[Color] = None) -> None:
            draw.polygon(pixels(corners[:4]), fill=color)
            line([corners[3], corners[4], corners[2]], BACKGROUND, 0.2)  # points forwards
            if outline:
                line([*corners[:4], corners[0]], outline, 0.4)

        seen = [
            shape
            for shape in scene.shapes
            if shape.box[0] < right
            and shape.box[2] > left
            and shape.box[1] < bottom
            and shape.box[3] > top
        ]
        for shape in seen:
            if shape.fill:
                draw.polygon(pixels(shape.points), fill=shape.color)
        line(scene.route, ROUTE, 1.6)
        for shape in seen:
            if not shape.fill:
                line(shape.points, shape.color, shape.width_m)
        for light, stops in scene.light_stops.items():
            color = LIGHTS.get(scene.light_states.get(light, ""))
            for x, y in _finite(stops) if color else ():
                (px, py), radius = pixels([(x, y)])[0], 0.7 * scale
                draw.ellipse((px - radius, py - radius, px + radius, py + radius), fill=color)
        for prop in scene.props.values():
            x, y, *_, yaw = prop["pose"]
            if None not in (x, y, yaw):
                draw.polygon(pixels(_box(x, y, yaw, prop)[:4]), fill=PROP)
        # The ego last, over the others.
        for row in sorted(scene.actors, key=lambda row: scene.is_ego(row[0])):
            about = scene.bodies.get(row[0], {})
            walker = about.get("type_id", "").startswith("walker.")
            color = EGO if scene.is_ego(row[0]) else WALKER if walker else VEHICLE
            hit = COLLISION if row[0] in scene.collided else None
            body(_box(row[1], row[2], row[6], about), color, hit)
        line(scene.plan, PLAN, 0.35)
        image = image.reduce(SUPERSAMPLE)
        self._write(image, scene)
        return image

    def _write(self, image: Image.Image, scene: Scene) -> None:
        """The text, on the picture at its final size."""
        draw = ImageDraw.Draw(image)
        width, height = self.size
        margin = height // 45
        row = height // 26

        def text(x: float, y: float, value: str, color: Color = TEXT, font: Any = None) -> float:
            # Pillow's built-in font, the last resort, has Latin-1 only.
            value = value.encode("latin-1", "replace").decode("latin-1")
            font = font or self.font
            draw.text((x, y), value, color, font=font, stroke_width=2, stroke_fill=BACKGROUND)
            return x + draw.textlength(value, font=font)

        text(margin, margin, scene.title)
        status = f"t = {scene.t:.2f} s"
        ego = scene.ego()
        if ego is not None and None not in ego[7:9]:
            status += f"    ego {math.hypot(ego[7], ego[8]) * 3.6:.1f} km/h"
        text(margin, margin + row, status)
        if scene.collided:
            text(margin, margin + 2 * row, "COLLISION", COLLISION)
        x: float = margin
        for name, color in LEGEND:
            x = text(x, height - margin - row, name, color) + 2 * margin

        # A 10 m scale bar.
        end, bar_y = width - margin, height - margin
        start = end - 10 * self.scale / SUPERSAMPLE
        draw.line((start, bar_y, end, bar_y), TEXT, 3)
        text(start, bar_y - row, "10 m")

        if scene.ended:
            verdict, color, message = "NO RESULT", LIGHTS["Yellow"], "the log ends here"
            if scene.result is not None:
                passed = scene.result["passed"]
                verdict = "PASSED" if passed else "FAILED"
                color = LIGHTS["Green" if passed else "Red"]
                message = str(scene.result.get("message", ""))
            draw.rectangle((0, height * 0.78, width, height * 0.9), fill=BACKGROUND)
            text(margin, height * 0.79, verdict, color, self.large)
            text(margin, height * 0.85, " ".join(message.split()))


# -- the video -----------------------------------------------------------------------------


def scenes(log: Path, fps: float) -> Iterator[tuple[Scene, int]]:
    """The scene at each picture of the video, and how many frames it stays."""
    # Its directory tells the runs of one scenario apart: the test, or the case of a batch.
    scene = Scene(f"{log.resolve().parent.name}/{video_path(log).stem}")
    frames = 0
    ticked = False

    def due() -> int:
        """The frames up to the scene's time that are not drawn yet."""
        return int(scene.t * fps + 1e-6) + 1 - frames

    for record in read_records(log):
        # What a tick brought follows it, so it is complete when the next one starts.
        if record["type"] == "tick":
            if ticked and due() > 0:
                count = due()
                yield scene, count
                frames += count
            ticked = True
        scene.update(record)
    if not ticked:
        raise ValueError(f"{log}: no tick to draw")
    scene.ended = True
    yield scene, max(due(), 0) + round(HOLD_S * fps)


def write_video(
    log: Path,
    output: Optional[Path] = None,
    size: tuple[int, int] = (1280, 720),
    width_m: float = 100.0,
    fps: float = 20.0,
) -> Path:
    """Draw the trajectory log *log* as an MP4 (H.264), and return its path.

    The view is *width_m* wide. The file appears when it is complete.
    """
    output = output or video_path(log)
    partial = output.with_name(output.name + ".part")
    renderer = Renderer(size, width_m)
    command = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y"]
    command += ["-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}"]
    command += ["-r", str(fps), "-i", "pipe:0"]
    # yuv420p and faststart: browsers and chat tools play nothing else, or only when loaded.
    command += ["-c:v", "libx264", "-preset", "veryfast", "-pix_fmt", "yuv420p"]
    command += ["-movflags", "+faststart", "-f", "mp4", str(partial)]
    try:
        with tempfile.TemporaryFile() as errors:
            with subprocess.Popen(command, stdin=subprocess.PIPE, stderr=errors) as ffmpeg:
                assert ffmpeg.stdin is not None
                try:
                    for scene, count in scenes(log, fps):
                        picture = renderer.draw(scene).tobytes()
                        for _ in range(count):
                            ffmpeg.stdin.write(picture)
                    ffmpeg.stdin.close()
                except BrokenPipeError:
                    pass  # ffmpeg gave up; it says why
            if ffmpeg.returncode != 0:
                errors.seek(0)
                raise RuntimeError(f"ffmpeg failed: {errors.read().decode(errors='replace')}")
        partial.replace(output)
    finally:
        partial.unlink(missing_ok=True)
    return output


def find_logs(paths: Sequence[Path]) -> list[Path]:
    """The trajectory logs *paths* name, and those under the directories among them."""
    logs: list[Path] = []
    for path in paths:
        logs += sorted(path.rglob(f"*{LOG_SUFFIX}")) if path.is_dir() else [path]
    return logs


def _try_video(log: Path, size: tuple[int, int], width_m: float, fps: float) -> tuple[str, str]:
    """The video of *log*, or why there is none: one of the two is empty."""
    try:
        return str(write_video(log, size=size, width_m=width_m, fps=fps)), ""
    except FileNotFoundError as error:
        hint = " (install it: apt install ffmpeg)" if error.filename == "ffmpeg" else ""
        return "", f"{log}: {error}{hint}"
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        return "", f"{log}: {error!r}"


def _size(text: str) -> tuple[int, int]:
    try:
        width, height = (int(v) for v in text.split("x"))
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not <width>x<height>") from None
    if width < 2 or height < 2 or width % 2 or height % 2:
        raise argparse.ArgumentTypeError(f"{text}: H.264 needs an even width and height")
    return width, height


def _positive(text: str) -> float:
    value = float(text)
    if not (math.isfinite(value) and value > 0):
        raise argparse.ArgumentTypeError(f"{text} is not a positive number")
    return value


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument("logs", nargs="+", type=Path, help=f"*{LOG_SUFFIX}, or directories")
    parser.add_argument("--size", type=_size, default=(1280, 720), metavar="WxH")
    parser.add_argument(
        "--width-m", type=_positive, default=100.0, help="width of the view (default: 100 m)"
    )
    parser.add_argument("--fps", type=_positive, default=20.0)
    args = parser.parse_args(argv)
    logs = find_logs(args.logs)
    if not logs:
        print("[trajectory_video] no trajectory log found", file=sys.stderr)
        return 1
    failed = False
    draw = functools.partial(_try_video, size=args.size, width_m=args.width_m, fps=args.fps)
    # A batch's cases side by side; half the processors, as ffmpeg takes its share.
    workers = min(len(logs), max((os.cpu_count() or 1) // 2, 1))
    with ProcessPoolExecutor(workers) as pool:
        for video, problem in pool.map(draw, logs):
            if problem:
                print(f"[trajectory_video] {problem}", file=sys.stderr, flush=True)
                failed = True
            else:
                print(video, flush=True)
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
