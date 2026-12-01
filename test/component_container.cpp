#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/component_manager.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  {
    // Executor dies before the manager releases component libraries.
    auto manager = std::make_shared<rclcpp_components::ComponentManager>();
    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
      rclcpp::ExecutorOptions(), 4);
    manager->set_executor(executor);
    executor->add_node(manager);
    executor->spin();
  }
  // Finish default-context/signal-handler cleanup before sanitizer exit checks.
  rclcpp::shutdown();
  return 0;
}
