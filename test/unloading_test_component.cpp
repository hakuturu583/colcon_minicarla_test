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

// A node that unloads its plugin's library in its destructor, before the base rclcpp::Node goes,
// as a node with a pluginlib::ClassLoader member does.

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <dlfcn.h>

#include <memory>
#include <stdexcept>

namespace colcon_minicarla_test::test
{
class PluginOwner : public rclcpp::Node
{
public:
  explicit PluginOwner(const rclcpp::NodeOptions & options)
  : Node("plugin_owner", options), library_(dlopen("libunloading_test_plugin.so", RTLD_LAZY))
  {
    if (!library_) {
      throw std::runtime_error(dlerror());
    }
    using Subscribe = void (*)(rclcpp::Node &, std::shared_ptr<void> &);
    const auto subscribe = reinterpret_cast<Subscribe>(dlsym(library_, "subscribe"));
    if (!subscribe) {
      throw std::runtime_error("no subscribe() in the plugin");
    }
    subscribe(*this, subscription_);
  }

  ~PluginOwner() override
  {
    subscription_.reset();
    dlclose(library_);
  }

  PluginOwner(const PluginOwner &) = delete;
  PluginOwner & operator=(const PluginOwner &) = delete;
  PluginOwner(PluginOwner &&) = delete;
  PluginOwner & operator=(PluginOwner &&) = delete;

private:
  void * library_;
  std::shared_ptr<void> subscription_;
};
}  // namespace colcon_minicarla_test::test

RCLCPP_COMPONENTS_REGISTER_NODE(colcon_minicarla_test::test::PluginOwner)
