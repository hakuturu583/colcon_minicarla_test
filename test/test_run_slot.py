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
"""Scenario runs side by side get ports and ROS domains of their own."""

import socket

from colcon_minicarla_test.run_slot import take_slot


def test_two_runs_share_nothing():
    with take_slot() as a, take_slot() as b:
        assert a.domain_id != b.domain_id
        ports = {
            a.server_port,
            a.server_port + 1,
            a.traffic_manager_port,
            b.server_port,
            b.server_port + 1,
            b.traffic_manager_port,
        }
        assert len(ports) == 6


def test_a_slot_is_free_again_after_the_run():
    with take_slot() as a:
        pass
    with take_slot() as b:
        assert b == a


def test_a_slot_with_a_port_in_use_is_passed_over():
    with take_slot() as a:
        pass
    with socket.socket() as s:
        s.bind(("127.0.0.1", a.traffic_manager_port))
        s.listen()
        with take_slot() as b:
            assert b != a
