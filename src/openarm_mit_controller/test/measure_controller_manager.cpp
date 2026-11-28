// SPDX-License-Identifier: Apache-2.0
// Run with the v2 bimanual controllers YAML. TEST_URDF is generated with GenericSystem.
#include <pthread.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <future>
#include <thread>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "measure_allocations.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Microseconds = std::chrono::duration<double, std::micro>;

void print_times(const char* name, std::vector<double>& us) {
  std::sort(us.begin(), us.end());
  std::printf("%s us: median=%.2f p99=%.2f max=%.2f over_1ms=%zu\n", name,
              us[us.size()/2], us[99*us.size()/100], us.back(),
              static_cast<size_t>(us.end() - std::upper_bound(us.begin(), us.end(), 1000.0)));
}

int main(int argc, char** argv) {
  if (argc != 2) { std::fprintf(stderr, "Usage: %s controllers.yaml\n", argv[0]); return 2; }
  rclcpp::init(0, nullptr);
  RCPPUTILS_SCOPE_EXIT(rclcpp::shutdown());
  std::ifstream file(TEST_URDF);
  const std::string urdf{std::istreambuf_iterator<char>(file), {}};
  if (urdf.find("mock_components/GenericSystem") == urdf.npos || urdf.find("openarm_hardware/OpenArmHW") != urdf.npos) return 2;
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto options = controller_manager::get_cm_node_options();
  options.arguments({"--ros-args", "--params-file", argv[1]});
  controller_manager::ControllerManager manager(executor, urdf, false, "controller_manager", "", options);
  const std::vector<std::string> names{"joint_state_broadcaster", "left_mit_controller", "right_mit_controller",
      "left_gripper_controller", "right_gripper_controller", "left_joint_trajectory_controller", "right_joint_trajectory_controller"};
  using controller_interface::return_type;
  for (const auto& name : names) {
    if (!manager.load_controller(name) || manager.configure_controller(name) != return_type::OK) return 1;
  }
  executor->add_node(manager.get_node_base_interface());
  std::thread spin([&] { executor->spin(); });
  RCPPUTILS_SCOPE_EXIT(executor->cancel(); spin.join());
  const auto clock = manager.get_trigger_clock();
  auto cycle = [&](rclcpp::Duration dt) {
    auto stamp = clock->now();
    manager.read(stamp, dt);
    manager.update(stamp, dt);
    manager.write(stamp, dt);
  };
  auto activation = std::async(std::launch::async, [&] {
    return manager.switch_controller(names, {}, controller_manager_msgs::srv::SwitchController::Request::STRICT,
                                     false, rclcpp::Duration::from_seconds(3));
  });
  const auto nominal = rclcpp::Duration::from_nanoseconds(1'000'000);
  while (activation.wait_for(1ms) != std::future_status::ready) cycle(nominal);
  if (activation.get() != return_type::OK) return 1;
  sched_param priority{};
  priority.sched_priority = 50;  // Jazzy ros2_control_node's default for the control thread.
  const int scheduler_error = pthread_setschedparam(pthread_self(), SCHED_FIFO, &priority);
  int policy;
  pthread_getschedparam(pthread_self(), &policy, &priority);
  std::printf("scheduler=%d priority=%d scheduler_errno=%d\n", policy, priority.sched_priority, scheduler_error);
  constexpr size_t warmup = 500, samples = 5000;
  std::vector<double> runtime(samples), period(samples);
  size_t allocated = 0;
  auto previous = Clock::now();
  auto wake = previous;
  for (size_t i = 0; i < samples + warmup; ++i) {
    wake += 1ms;
    std::this_thread::sleep_until(wake);
    const auto start = Clock::now();
    const auto dt = start - previous;
    const auto count = AllocationsDuring([&] { cycle(rclcpp::Duration(dt)); });
    const auto end = Clock::now();
    if (i >= warmup) {
      allocated += count;
      runtime[i-warmup] = Microseconds(end - start).count();
      period[i-warmup] = Microseconds(dt).count();
    }
    previous = start;
    if (end >= wake + 1ms) wake = end;
  }
  std::printf("enforce_command_limits=%d cycles=%zu allocations=%zu\n",
              manager.get_parameter("enforce_command_limits").as_bool(), samples, allocated);
  print_times("read+update+write", runtime);
  print_times("start-to-start", period);
}
