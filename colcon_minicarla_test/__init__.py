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

"""Planning scenario tests: Autoware planners ticked in-process from a scenario test.

The one operation is ``output = ticker.tick(seconds, name=message)``; see docs/design.md.
"""

from .interfaces import INPUT_TYPES
from .interfaces import OUTPUT_TYPES
from .interfaces import TickOutput
from .interfaces import TopicSpec
from .launch_slice import LaunchSlice
from .launch_slice import SliceReport
from .node_ticker import ComponentConfig
from .node_ticker import NodeTicker
from .node_ticker import NodeTickerConfig
from .node_ticker import NotConnectedError

__all__ = [
    "ComponentConfig",
    "INPUT_TYPES",
    "LaunchSlice",
    "NodeTicker",
    "NodeTickerConfig",
    "NotConnectedError",
    "OUTPUT_TYPES",
    "SliceReport",
    "TickOutput",
    "TopicSpec",
]
