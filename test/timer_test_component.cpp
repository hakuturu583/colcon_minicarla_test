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

// A node with timers of every kind, for the tests of stepped time. After each callback it publishes
// all of them so far, three numbers each: which one, the node's time, the last input's value.

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <array>
#include <chrono>
#include <memory>
#include <thread>

namespace colcon_minicarla_test::test
{
class Timers : public rclcpp::Node
{
public:
  // Which callback ran (test_native.py has the same numbers).
  enum Kind {
    INPUT = 0,
    ROS_100_HZ,
    ROS_30_HZ,
    WALL_20_HZ,
    WALL_ONCE,
    MADE_LATER,
    SHARED_CLOCK,
    NO_PERIOD,
  };

  explicit Timers(const rclcpp::NodeOptions & options) : Node("timers", options)
  {
    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""ns;
    log_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/output/log", 1);
    ros_100_hz_ =
      rclcpp::create_timer(this, get_clock(), 10ms, [this]() { log(Kind::ROS_100_HZ); });
    ros_30_hz_ =
      rclcpp::create_timer(this, get_clock(), 33333333ns, [this]() { log(Kind::ROS_30_HZ); });
    wall_20_hz_ = create_wall_timer(50ms, [this]() { log(Kind::WALL_20_HZ); });
    // By default longer than the period of the timer made there: on the machine's time that one
    // would be due when the callback returns.
    const std::chrono::duration<double> slow{declare_parameter<double>("slow_s", 0.25)};
    wall_once_ = create_wall_timer(120ms, [this, slow]() {
      wall_once_->cancel();
      log(Kind::WALL_ONCE);
      made_later_ = create_wall_timer(200ms, [this]() { log(Kind::MADE_LATER); });
      std::this_thread::sleep_for(slow);
    });
    // Two timers on one steady clock.
    const auto steady_clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
    for (auto & timer : shared_clock_) {
      timer =
        rclcpp::create_timer(this, steady_clock, 120ms, [this]() { log(Kind::SHARED_CLOCK); });
    }
    if (declare_parameter<bool>("no_period", false)) {
      no_period_ = create_wall_timer(0ms, [this]() { log(Kind::NO_PERIOD); });
    }
    // In a callback group of its own, which an executor may run ahead of the /clock subscription.
    group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions in_group;
    in_group.callback_group = group_;
    input_sub_ = create_subscription<std_msgs::msg::Float64>(
      "~/input/value", 1,
      [this](std_msgs::msg::Float64::ConstSharedPtr msg) {
        value_ = msg->data;
        log(Kind::INPUT);
      },
      in_group);
  }

private:
  void log(const Kind kind)
  {
    log_.data.insert(log_.data.end(), {static_cast<double>(kind), now().seconds(), value_});
    log_pub_->publish(log_);
  }

  double value_{-1.0};
  std_msgs::msg::Float64MultiArray log_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr log_pub_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr input_sub_;
  rclcpp::TimerBase::SharedPtr ros_100_hz_;
  rclcpp::TimerBase::SharedPtr ros_30_hz_;
  rclcpp::TimerBase::SharedPtr wall_20_hz_;
  rclcpp::TimerBase::SharedPtr wall_once_;
  rclcpp::TimerBase::SharedPtr made_later_;
  rclcpp::TimerBase::SharedPtr no_period_;
  std::array<rclcpp::TimerBase::SharedPtr, 2> shared_clock_;
};
}  // namespace colcon_minicarla_test::test

RCLCPP_COMPONENTS_REGISTER_NODE(colcon_minicarla_test::test::Timers)
