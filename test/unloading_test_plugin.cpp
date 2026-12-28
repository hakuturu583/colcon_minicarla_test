// Copyright 2026 The Autoware Foundation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// The plugin of unloading_test_component.cpp: the subscription's code is in this library, and the
// node's callback group keeps a weak_ptr to it.

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/float64.hpp>

#include <memory>

extern "C" void subscribe(rclcpp::Node & node, std::shared_ptr<void> & subscription)
{
  subscription = node.create_subscription<std_msgs::msg::Float64>(
    "~/input", 1, [](std_msgs::msg::Float64::ConstSharedPtr) {});
}
