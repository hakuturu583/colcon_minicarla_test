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

// Minimal Python bindings for planning scenario tests.
//
// Exposes only what a scenario test needs to drive Autoware composable nodes
// from Python, in the test's own process, on the test's own thread:
//
// - Context:        rclcpp's default context (not rclpy's)
// - Executor:       rclcpp::executors::SingleThreadedExecutor, spun only on call, plus what
//                    stepping time needs: /clock first, then messages, then timers, in a
//                    defined order, and when the next timer is due (wall timers included,
//                    which are moved onto the stepped time)
// - ComponentLoader: rclcpp_components::ComponentManager's public loading API
//                    (get_component_resources + create_component_factory)
// - IoNode:         an rclcpp::Node whose publishers / subscriptions carry
//                    CDR-serialized messages (rclcpp::GenericPublisher /
//                    GenericSubscription), so no per-type binding is needed:
//                    Python serializes with rclpy.serialization.
//
// Nothing here spins in the background, and nothing replaces an rclcpp class.

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/wait_set.hpp>
#include <rclcpp_components/component_manager.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <rclcpp_components/node_instance_wrapper.hpp>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <rcl/time.h>
#include <rcl/timer.h>
#include <dlfcn.h>
#include <link.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace py = pybind11;

namespace colcon_minicarla_test
{

namespace
{
std::chrono::nanoseconds to_ns(const double seconds)
{
  return std::chrono::nanoseconds(static_cast<int64_t>(seconds * 1e9));
}

rclcpp::QoS make_qos(const size_t depth, const bool reliable, const bool transient_local)
{
  rclcpp::QoS qos{rclcpp::KeepLast(depth)};
  reliable ? qos.reliable() : qos.best_effort();
  transient_local ? qos.transient_local() : qos.durability_volatile();
  return qos;
}

/// The time of the wall timers that were moved onto the stepped time: only the test moves it.
std::atomic<rcl_time_point_value_t> stepped_steady_time{0};

rcl_ret_t get_stepped_steady_time(void * /*data*/, rcl_time_point_value_t * now)
{
  *now = stepped_steady_time.load();
  return RCL_RET_OK;
}

/// The clock of a wall timer that still runs on the machine's time; null for any other timer.
rcl_clock_t * real_steady_clock(rclcpp::TimerBase & timer)
{
  rcl_clock_t * clock = nullptr;
  if (rcl_timer_clock(timer.get_timer_handle().get(), &clock) != RCL_RET_OK) {
    rcl_reset_error();
    throw std::runtime_error("a timer has no clock");
  }
  const bool real = clock->type == RCL_STEADY_TIME && clock->get_now != &get_stepped_steady_time;
  return real ? clock : nullptr;
}

/// Gives access to rclcpp::Executor's own way to run one subscription's message or one timer.
class SteppedExecutor : public rclcpp::executors::SingleThreadedExecutor
{
public:
  using rclcpp::executors::SingleThreadedExecutor::SingleThreadedExecutor;
  using rclcpp::Executor::execute_subscription;
  using rclcpp::Executor::execute_timer;
};

/// Keeps every shared library that is loaded now loaded for as long as it lives.
///
/// A node that owns a pluginlib::ClassLoader (mission_planner) unloads its plugins' library in its
/// own destructor, before rclcpp::Node's. If a plugin created a subscription or a timer on the
/// node, the node's callback group still holds a weak_ptr to it, whose control block is code of
/// that library: ~CallbackGroup then calls into unmapped memory.
class LoadedLibraries
{
public:
  LoadedLibraries()
  {
    std::vector<std::string> names;
    dl_iterate_phdr(
      [](dl_phdr_info * info, size_t, void * data) {
        if (info->dlpi_name && *info->dlpi_name) {
          static_cast<std::vector<std::string> *>(data)->emplace_back(info->dlpi_name);
        }
        return 0;
      },
      &names);
    for (const auto & name : names) {
      // RTLD_NOLOAD: only another reference to what is there (none for the vDSO).
      if (void * handle = dlopen(name.c_str(), RTLD_LAZY | RTLD_NOLOAD)) {
        handles_.push_back(handle);
      }
    }
  }

  ~LoadedLibraries()
  {
    for (void * handle : handles_) {
      dlclose(handle);
    }
  }

  LoadedLibraries(const LoadedLibraries &) = delete;
  LoadedLibraries & operator=(const LoadedLibraries &) = delete;
  LoadedLibraries(LoadedLibraries &&) = delete;
  LoadedLibraries & operator=(LoadedLibraries &&) = delete;

private:
  std::vector<void *> handles_;
};
}  // namespace

class Context
{
public:
  // The process's default context, not one of its own: components reach for it on their own
  // (tf2_ros::TransformListener's spin thread builds an executor on it, for one), so it must be
  // the one they are loaded into. One test session at a time per process; it may be
  // initialized again once shut down.
  explicit Context(const std::vector<std::string> & args)
  : context_(rclcpp::contexts::get_global_default_context())
  {
    if (context_->is_valid()) {
      throw std::runtime_error("the default rclcpp context is already initialized");
    }
    std::vector<const char *> argv;
    argv.reserve(args.size());
    for (const auto & arg : args) {
      argv.push_back(arg.c_str());
    }
    rclcpp::InitOptions options;
    options.auto_initialize_logging(true);
    context_->init(static_cast<int>(argv.size()), argv.data(), options);
  }

  ~Context() { shutdown(); }

  void shutdown()
  {
    if (context_ && context_->is_valid()) {
      context_->shutdown("colcon_minicarla_test: planning scenario test finished");
    }
    // Shut down once: the default context may be the next session's by the time this is destroyed.
    context_.reset();
  }

  std::shared_ptr<rclcpp::Context> get() const { return context_; }

private:
  std::shared_ptr<rclcpp::Context> context_;
};

class Executor
{
public:
  explicit Executor(const Context & context)
  {
    rclcpp::ExecutorOptions options;
    options.context = context.get();
    context_ = context.get();
    executor_ = std::make_shared<SteppedExecutor>(options);
  }

  void add_node(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
  {
    executor_->add_node(node, true);
    nodes_.push_back(node);
  }

  void remove_node(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
  {
    executor_->remove_node(node, true);
    nodes_.erase(std::remove(nodes_.begin(), nodes_.end(), node), nodes_.end());
  }

  /// rclcpp::Executor::spin_some: the work ready now, once.
  void spin_some(const double max_duration_s)
  {
    py::gil_scoped_release release;
    executor_->spin_some(to_ns(max_duration_s));
  }

  /// rclcpp::Executor::spin_all: the work ready now and whatever it makes ready, until none is
  /// left or max_duration_s has passed (a running callback is never interrupted; 0: no limit).
  void spin_all(const double max_duration_s)
  {
    py::gil_scoped_release release;
    executor_->spin_all(to_ns(max_duration_s));
  }

  /// Every node's /clock subscription has a publisher.
  bool clock_connected() const
  {
    const auto subscriptions = clock_subscriptions();
    return std::all_of(subscriptions.begin(), subscriptions.end(), [](const auto & subscription) {
      return subscription->get_publisher_count() > 0;
    });
  }

  /// Handle the /clock just published on every node, and nothing else. False: one did not get it
  /// in time.
  bool take_clock(const double timeout_s)
  {
    py::gil_scoped_release release;
    for (const auto & subscription : clock_subscriptions()) {
      if (!has_message(subscription, to_ns(timeout_s))) {
        return false;
      }
      SteppedExecutor::execute_subscription(subscription);
    }
    return true;
  }

  /// Run what is ready now and whatever it makes ready, in a defined order: the messages waiting,
  /// then the timers due, until neither is left. Node by node, each node's in the order it made
  /// them.
  ///
  /// However long that takes: the stepped time stands still meanwhile, and to stop early would
  /// make the run depend on the machine's speed. Each timer runs once, so that one without a
  /// period, which is always due, does not go on forever.
  ///
  /// rclcpp::Executor keeps them in maps keyed by address: of two that are ready together, it runs
  /// either first, and timers before the messages they work on. It gets what is left (services,
  /// intra-process messages, events).
  void run_ready()
  {
    py::gil_scoped_release release;
    std::vector<rclcpp::TimerBase::SharedPtr> done;
    bool ran = true;
    while (ran) {
      ran = false;
      for (const auto & subscription : subscriptions()) {
        while (has_message(subscription, std::chrono::nanoseconds(0))) {
          SteppedExecutor::execute_subscription(subscription);
          ran = true;
        }
      }
      // Those the callbacks made, before the machine's time can make one of them due.
      step_wall_timers();
      for (const auto & timer : timers()) {
        // Each at the moment it comes up: the one before may have canceled it.
        if (
          timer->is_canceled() || !timer->is_ready() ||
          std::find(done.begin(), done.end(), timer) != done.end()) {
          continue;
        }
        if (const auto data = timer->call()) {
          SteppedExecutor::execute_timer(timer, data);
          done.push_back(timer);
          ran = true;
        }
      }
    }
    // Those without a period are due still, and spin_all would never return.
    std::vector<rclcpp::TimerBase::SharedPtr> held;
    for (const auto & timer : done) {
      if (!timer->is_canceled() && timer->is_ready()) {
        timer->cancel();
        held.push_back(timer);
      }
    }
    executor_->spin_all(std::chrono::nanoseconds(0));  // no time limit
    for (const auto & timer : held) {
      timer->reset();
    }
    step_wall_timers();
  }

  /// Move the wall timers made since the last call onto the stepped steady time, where each has
  /// its whole period ahead of it.
  void step_wall_timers()
  {
    // All the timers first: several may share one clock.
    std::vector<std::pair<rclcpp::TimerBase::SharedPtr, rcl_clock_t *>> real;
    for (const auto & timer : timers()) {
      if (rcl_clock_t * clock = real_steady_clock(*timer)) {
        real.emplace_back(timer, clock);
      }
    }
    for (const auto & [timer, clock] : real) {
      const bool canceled = timer->is_canceled();
      clock->get_now = &get_stepped_steady_time;
      timer->reset();
      if (canceled) {
        timer->cancel();
      }
    }
  }

  /// Nanoseconds until the next timer is due; a huge number without any. Not one that is due now:
  /// after run_ready, that is one without a period, which runs whenever time stops.
  int64_t time_until_next_timer() const
  {
    int64_t next = std::numeric_limits<int64_t>::max();
    for (const auto & timer : timers()) {
      if (!timer->is_canceled() && !timer->is_ready()) {
        next = std::min<int64_t>(next, timer->time_until_trigger().count());
      }
    }
    return next;
  }

  std::shared_ptr<rclcpp::Executor> get() const { return executor_; }

private:
  /// The callback groups this executor spins: not those a node keeps to itself, such as the ones
  /// of polled subscriptions.
  template <class Function>
  void for_each_group(const Function & function) const
  {
    for (const auto & node : nodes_) {
      node->for_each_callback_group([&function](const rclcpp::CallbackGroup::SharedPtr & group) {
        if (group->automatically_add_to_executor_with_node()) {
          function(*group);
        }
      });
    }
  }

  std::vector<rclcpp::TimerBase::SharedPtr> timers() const
  {
    std::vector<rclcpp::TimerBase::SharedPtr> found;
    for_each_group([&found](const rclcpp::CallbackGroup & group) {
      group.find_timer_ptrs_if([&found](const rclcpp::TimerBase::SharedPtr & timer) {
        found.push_back(timer);
        return false;
      });
    });
    return found;
  }

  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions() const
  {
    std::vector<rclcpp::SubscriptionBase::SharedPtr> found;
    for_each_group([&found](const rclcpp::CallbackGroup & group) {
      group.find_subscription_ptrs_if(
        [&found](const rclcpp::SubscriptionBase::SharedPtr & subscription) {
          found.push_back(subscription);
          return false;
        });
    });
    return found;
  }

  std::vector<rclcpp::SubscriptionBase::SharedPtr> clock_subscriptions() const
  {
    auto found = subscriptions();
    found.erase(
      std::remove_if(
        found.begin(), found.end(),
        [](const auto & subscription) {
          return std::string(subscription->get_topic_name()) != "/clock";
        }),
      found.end());
    return found;
  }

  bool has_message(
    const rclcpp::SubscriptionBase::SharedPtr & subscription,
    const std::chrono::nanoseconds timeout) const
  {
    rclcpp::WaitSet wait_set({{subscription}}, {}, {}, {}, {}, {}, context_);
    return wait_set.wait(timeout).kind() == rclcpp::WaitResultKind::Ready;
  }

  std::shared_ptr<rclcpp::Context> context_;
  std::shared_ptr<SteppedExecutor> executor_;
  std::vector<rclcpp::node_interfaces::NodeBaseInterface::SharedPtr> nodes_;
};

/// A composable node loaded through rclcpp_components.
struct LoadedComponent
{
  rclcpp_components::NodeInstanceWrapper wrapper;
  std::shared_ptr<Executor> executor;
};

class ComponentLoader
{
public:
  explicit ComponentLoader(const Context & context, const std::string & name)
  {
    // The manager's own services are created but never spun: components are loaded through its
    // public API, which keeps the class loaders alive for as long as the manager lives.
    manager_ = std::make_shared<rclcpp_components::ComponentManager>(
      std::weak_ptr<rclcpp::Executor>(), name,
      rclcpp::NodeOptions()
        .context(context.get())
        .start_parameter_services(false)
        .start_parameter_event_publisher(false)
        .use_global_arguments(false));
  }

  ~ComponentLoader() { unload_all(); }

  /// Load `plugin` from `package` and add it to `executor`.
  ///
  /// `arguments` are ROS command line arguments as a launch file would pass them
  /// (`-r from:=to`, `--params-file f`, `-p name:=value`); `--ros-args` is prepended.
  std::string load(
    const std::shared_ptr<Executor> & executor, const std::string & package,
    const std::string & plugin, const std::string & node_name, const std::string & node_namespace,
    const std::vector<std::string> & arguments, const bool use_intra_process_comms)
  {
    const auto resources = manager_->get_component_resources(package);
    for (const auto & resource : resources) {
      if (resource.first != plugin) {
        continue;
      }
      const auto factory = manager_->create_component_factory(resource);
      if (!factory) {
        throw std::runtime_error("cannot create a factory for " + plugin);
      }
      std::vector<std::string> args{"--ros-args", "-r", "__node:=" + node_name};
      if (!node_namespace.empty()) {
        args.insert(args.end(), {"-r", "__ns:=" + node_namespace});
      }
      args.insert(args.end(), arguments.begin(), arguments.end());

      const auto options = rclcpp::NodeOptions()
                             .context(manager_->get_node_base_interface()->get_context())
                             .use_global_arguments(false)
                             .use_intra_process_comms(use_intra_process_comms)
                             // The /clock subscription runs in the node's default callback group,
                             // on the executor the test spins, instead of a thread of its own.
                             .use_clock_thread(false)
                             .arguments(args);

      LoadedComponent component{factory->create_node_instance(options), executor};
      const auto node = component.wrapper.get_node_base_interface();
      executor->add_node(node);
      components_.push_back(std::move(component));
      return node->get_fully_qualified_name();
    }
    std::string known;
    for (const auto & resource : resources) {
      known += " " + resource.first;
    }
    throw std::runtime_error(
      "no component " + plugin + " in package " + package + " (it registers:" + known + ")");
  }

  void unload_all()
  {
    if (components_.empty()) {
      return;
    }
    // Until every node is gone, whatever its destructor unloads.
    const LoadedLibraries libraries;
    // Last loaded first, as a container tears down.
    while (!components_.empty()) {
      auto & component = components_.back();
      component.executor->remove_node(component.wrapper.get_node_base_interface());
      components_.pop_back();
    }
  }

private:
  std::shared_ptr<rclcpp_components::ComponentManager> manager_;
  std::vector<LoadedComponent> components_;
};

/// The test's side of the planner's topics: CDR in, CDR out.
class IoNode
{
public:
  IoNode(const Context & context, const std::string & name)
  {
    node_ = std::make_shared<rclcpp::Node>(
      name, rclcpp::NodeOptions()
              .context(context.get())
              .use_global_arguments(false)
              .start_parameter_services(false)
              .start_parameter_event_publisher(false)
              .use_intra_process_comms(false)
              .use_clock_thread(false));
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base() const
  {
    return node_->get_node_base_interface();
  }

  void add_publisher(
    const std::string & topic, const std::string & type, const size_t depth, const bool reliable,
    const bool transient_local)
  {
    publishers_[topic] =
      node_->create_generic_publisher(topic, type, make_qos(depth, reliable, transient_local));
  }

  void publish(const std::string & topic, const py::bytes & data)
  {
    const auto view = std::string_view(data);
    rclcpp::SerializedMessage message(view.size());
    auto & raw = message.get_rcl_serialized_message();
    std::memcpy(raw.buffer, view.data(), view.size());
    raw.buffer_length = view.size();
    publisher(topic)->publish(message);
  }

  /// PublisherBase::wait_for_all_acked: every matched reliable reader has the samples.
  bool wait_for_all_acked(const std::string & topic, const double timeout_s)
  {
    py::gil_scoped_release release;
    return publisher(topic)->wait_for_all_acked(to_ns(timeout_s));
  }

  size_t subscription_count(const std::string & topic)
  {
    return publisher(topic)->get_subscription_count();
  }

  void add_subscription(
    const std::string & topic, const std::string & type, const size_t depth, const bool reliable,
    const bool transient_local)
  {
    auto & slot = received_[topic];
    subscriptions_[topic] = node_->create_generic_subscription(
      topic, type, make_qos(depth, reliable, transient_local),
      [&slot](std::shared_ptr<const rclcpp::SerializedMessage> message) {
        const auto & raw = message->get_rcl_serialized_message();
        slot.emplace_back(reinterpret_cast<const char *>(raw.buffer), raw.buffer_length);
      });
  }

  size_t publisher_count(const std::string & topic)
  {
    const auto it = subscriptions_.find(topic);
    if (it == subscriptions_.end()) {
      throw std::runtime_error("no subscription on " + topic);
    }
    return it->second->get_publisher_count();
  }

  /// The messages received on `topic` since the last take, oldest first.
  std::vector<py::bytes> take(const std::string & topic)
  {
    auto & slot = received_.at(topic);
    std::vector<py::bytes> out;
    out.reserve(slot.size());
    for (const auto & message : slot) {
      out.emplace_back(message);
    }
    slot.clear();
    return out;
  }

  /// Every topic of the graph with its types, as `ros2 topic list -t` lists it.
  std::map<std::string, std::vector<std::string>> topic_names_and_types() const
  {
    return node_->get_topic_names_and_types();
  }

  /// What one node publishes and subscribes to, from the ROS graph: {topic: [types]} each.
  std::pair<
    std::map<std::string, std::vector<std::string>>,
    std::map<std::string, std::vector<std::string>>>
  node_endpoints(const std::string & node_name, const std::string & node_namespace) const
  {
    const std::string ns = node_namespace.empty() ? "/" : node_namespace;
    return {
      node_->get_node_graph_interface()->get_publisher_names_and_types_by_node(node_name, ns),
      node_->get_node_graph_interface()->get_subscriber_names_and_types_by_node(node_name, ns)};
  }

private:
  std::shared_ptr<rclcpp::GenericPublisher> publisher(const std::string & topic)
  {
    const auto it = publishers_.find(topic);
    if (it == publishers_.end()) {
      throw std::runtime_error("no publisher on " + topic);
    }
    return it->second;
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::map<std::string, std::shared_ptr<rclcpp::GenericPublisher>> publishers_;
  std::map<std::string, std::shared_ptr<rclcpp::GenericSubscription>> subscriptions_;
  std::map<std::string, std::vector<std::string>> received_;
};

}  // namespace colcon_minicarla_test

PYBIND11_MODULE(_native, m)
{
  using colcon_minicarla_test::ComponentLoader;
  using colcon_minicarla_test::Context;
  using colcon_minicarla_test::Executor;
  using colcon_minicarla_test::IoNode;

  m.doc() = "rclcpp executors and composable nodes, driven from a planning scenario test";

  m.def(
    "set_stepped_steady_time",
    [](const int64_t nanoseconds) { colcon_minicarla_test::stepped_steady_time = nanoseconds; },
    py::arg("nanoseconds"));

  // NodeBaseInterface is passed between the classes below, never used from Python.
  const py::class_<
    rclcpp::node_interfaces::NodeBaseInterface,
    std::shared_ptr<rclcpp::node_interfaces::NodeBaseInterface>>
    node_base(m, "NodeBase");

  py::class_<Context, std::shared_ptr<Context>>(m, "Context")
    .def(py::init<const std::vector<std::string> &>(), py::arg("args"))
    .def("shutdown", &Context::shutdown);

  py::class_<Executor, std::shared_ptr<Executor>>(m, "SingleThreadedExecutor")
    .def(py::init<const Context &>(), py::arg("context"))
    .def("add_node", &Executor::add_node)
    .def("spin_some", &Executor::spin_some, py::arg("max_duration_s"))
    .def("spin_all", &Executor::spin_all, py::arg("max_duration_s"))
    .def("clock_connected", &Executor::clock_connected)
    .def("take_clock", &Executor::take_clock, py::arg("timeout_s"))
    .def("run_ready", &Executor::run_ready)
    .def("step_wall_timers", &Executor::step_wall_timers)
    .def("time_until_next_timer", &Executor::time_until_next_timer);

  py::class_<ComponentLoader, std::shared_ptr<ComponentLoader>>(m, "ComponentLoader")
    .def(py::init<const Context &, const std::string &>(), py::arg("context"), py::arg("name"))
    .def(
      "load", &ComponentLoader::load, py::arg("executor"), py::arg("package"), py::arg("plugin"),
      py::arg("node_name"), py::arg("node_namespace"), py::arg("arguments"),
      py::arg("use_intra_process_comms"))
    .def("unload_all", &ComponentLoader::unload_all);

  py::class_<IoNode, std::shared_ptr<IoNode>>(m, "IoNode")
    .def(py::init<const Context &, const std::string &>(), py::arg("context"), py::arg("name"))
    .def("node_base", &IoNode::node_base)
    .def(
      "add_publisher", &IoNode::add_publisher, py::arg("topic"), py::arg("type"), py::arg("depth"),
      py::arg("reliable"), py::arg("transient_local"))
    .def("publish", &IoNode::publish, py::arg("topic"), py::arg("data"))
    .def("wait_for_all_acked", &IoNode::wait_for_all_acked, py::arg("topic"), py::arg("timeout_s"))
    .def("subscription_count", &IoNode::subscription_count, py::arg("topic"))
    .def(
      "add_subscription", &IoNode::add_subscription, py::arg("topic"), py::arg("type"),
      py::arg("depth"), py::arg("reliable"), py::arg("transient_local"))
    .def("publisher_count", &IoNode::publisher_count, py::arg("topic"))
    .def("take", &IoNode::take, py::arg("topic"))
    .def("topic_names_and_types", &IoNode::topic_names_and_types)
    .def(
      "node_endpoints", &IoNode::node_endpoints, py::arg("node_name"), py::arg("node_namespace"));
}
