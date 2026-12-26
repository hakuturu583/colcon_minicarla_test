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
"""The video of a trajectory log: what is read from the log and the map, and the MP4."""

import json
import shutil
import subprocess

from colcon_minicarla_test import trajectory_video as tv
import pytest

OFFSET = (1000.0, 2000.0)


def _node(i, x, y):
    return f'<node id="{i}" lat="0" lon="0"><tag k="local_x" v="{x}"/><tag k="local_y" v="{y}"/></node>'


# A lane 40 m long and 4 m wide around the world's x axis; its right bound is drawn backwards.
MAP = f"""<?xml version="1.0"?>
<osm>
{_node(1, 990, 2002)}{_node(2, 1030, 2002)}{_node(3, 1030, 1998)}{_node(4, 990, 1998)}
<way id="10"><nd ref="1"/><nd ref="2"/><tag k="type" v="line_thin"/></way>
<way id="11"><nd ref="3"/><nd ref="4"/><tag k="type" v="line_thin"/></way>
<way id="12"><nd ref="2"/><nd ref="3"/><tag k="type" v="stop_line"/></way>
<relation id="20"><member type="way" ref="10" role="left"/>
<member type="way" ref="11" role="right"/>
<tag k="type" v="lanelet"/><tag k="subtype" v="road"/></relation>
</osm>
"""


def _tick(i, dt=0.05):
    row = [1, i * 0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0]
    unknown = [2, None, None, 0.0, 0.0, 0.0, None, 0.0, 0.0, 0.0]
    return {
        "type": "tick",
        "frame": i,
        "t": i * dt,
        "actors": [row, unknown],
        "lights": {"9": "Red"},
    }


def _records(lanelet2, ticks):
    return [
        {"type": "world", "schema_version": 2},
        {"type": "map", "lanelet2": {"path": str(lanelet2)}, "mgrs_offset": OFFSET},
        {"type": "traffic_light", "id": 9, "stops": [[20.0, 0.0, 0.0, 0.0]]},
        {
            "type": "actor",
            "id": 1,
            "type_id": "vehicle.a",
            "role": "Ego",
            "extent": [2.4, 0.9, 0.7],
        },
        *ticks[:1],
        {"type": "plan", "points": [[0.0, 0.0, 0.0, 0.0, 0.0], [1.0, 10.0, 0.0, 0.0, 0.0]]},
        {"type": "a_record_of_a_later_version"},
        *ticks[1:],
    ]


RESULT = {"type": "result", "passed": True, "message": "stopped"}


@pytest.fixture
def write_log(tmp_path):
    lanelet2 = tmp_path / "map.osm"
    lanelet2.write_text(MAP)

    def write(ticks, *end, tail=""):
        log = tmp_path / "Stop.trajectory.jsonl"
        records = [*_records(lanelet2, ticks), *end]
        log.write_text("".join(json.dumps(r) + "\n" for r in records) + tail)
        return log

    return write


def test_the_map_is_in_the_world_frame(tmp_path):
    path = tmp_path / "map.osm"
    path.write_text(MAP)
    area, left, right, stop_line = tv.read_lanelet2(str(path), OFFSET)
    # y is mirrored; the outline goes round the lane, not across it.
    assert area.fill and area.points == [(-10, -2), (30, -2), (30, 2), (-10, 2)]
    assert left.points == [(-10, -2), (30, -2)] and right.points == [(30, 2), (-10, 2)]
    assert stop_line.color == tv.STOP_LINE and stop_line.box == (30, -2, 30, 2)


@pytest.mark.parametrize("dt, counts", [(0.05, [1, 1, 1, 41]), (0.1, [1, 2, 2, 42])])
def test_the_video_keeps_the_scenarios_time(write_log, dt, counts):
    log = write_log([_tick(i, dt) for i in range(4)], RESULT)
    assert [count for _, count in tv.scenes(log, 20.0)] == counts


def test_fewer_frames_than_ticks(write_log):
    log = write_log([_tick(i) for i in range(5)], RESULT)
    assert [count for _, count in tv.scenes(log, 10.0)] == [1, 1, 21]


def test_a_killed_run_is_drawn_up_to_there(write_log):
    log = write_log([_tick(0), _tick(1)], tail='{"type": "tick", "fra')
    *_, (scene, _) = tv.scenes(log, 20.0)
    assert scene.ended and scene.result is None and scene.t == 0.05


def test_a_corrupt_log_and_one_without_ticks_are_refused(write_log):
    with pytest.raises(ValueError, match="not JSON"):
        list(tv.scenes(write_log([_tick(0)], tail="{\n{}\n"), 20.0))
    with pytest.raises(ValueError, match="no tick"):
        list(tv.scenes(write_log([], RESULT), 20.0))


def test_the_picture(write_log):
    (scene, _), *_ = tv.scenes(write_log([_tick(0), _tick(1)], RESULT), 20.0)
    picture = tv.Renderer((400, 200), 100.0).draw(scene)  # 4 pixels per metre, the ego centred
    assert picture.size == (400, 200)
    assert picture.getpixel((230, 100)) == tv.PLAN
    assert picture.getpixel((280, 100)) == tv.LIGHTS["Red"]
    assert picture.getpixel((300, 104)) == tv.ROAD
    assert picture.getpixel((300, 130)) == tv.BACKGROUND


def test_a_missing_map_leaves_the_traffic(tmp_path, write_log, capsys):
    log = write_log([_tick(0)], RESULT)
    (tmp_path / "map.osm").rename(tmp_path / "gone.osm")
    tv.read_lanelet2.cache_clear()
    *_, (scene, _) = tv.scenes(log, 20.0)
    assert scene.shapes == [] and scene.actors
    assert "without the map" in capsys.readouterr().err


@pytest.mark.skipif(shutil.which("ffmpeg") is None, reason="no ffmpeg")
def test_the_video(tmp_path, write_log, capsys):
    write_log([_tick(i) for i in range(20)], RESULT)
    broken = tmp_path / "Broken.trajectory.jsonl"
    broken.write_text("{}\n{\n{}\n")
    # The log that cannot be drawn is reported, and the other one is drawn.
    assert tv.main([str(tmp_path), "--size=320x180"]) == 1
    out, err = capsys.readouterr()
    video = tmp_path / "Stop.mp4"
    assert out.split() == [str(video)] and "Broken" in err
    assert sorted(p.name for p in tmp_path.glob("*.mp4*")) == ["Stop.mp4"]
    assert video.read_bytes()[4:8] == b"ftyp"
    subprocess.run(["ffmpeg", "-v", "error", "-xerror", "-i", video, "-f", "null", "-"], check=True)


def test_ffmpeg_missing(write_log, monkeypatch, capsys):
    log = write_log([_tick(0)], RESULT)
    monkeypatch.setenv("PATH", "")
    assert tv.main([str(log)]) == 1
    assert "install ffmpeg" in capsys.readouterr().err


@pytest.mark.parametrize("size", ["321x180", "0x0", "wide"])
def test_a_size_h264_cannot_have_is_refused(size):
    with pytest.raises(SystemExit):
        tv.main(["x", f"--size={size}"])
