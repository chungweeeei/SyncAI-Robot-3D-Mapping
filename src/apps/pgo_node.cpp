#include "syncai_mapping/pgo_node.hpp"

#include <memory>

#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // Named, not add_node(std::make_shared<PGONode>()): the executor keeps only a weak_ptr, so a
  // temporary would die at once and leave the process spinning over no nodes.
  auto node = std::make_shared<syncai_mapping::PGONode>();
  // One thread per callback group: the default one (timer, subscriptions, save_maps), the
  // start / resume / reset handlers, the ResetLIO client they block on, and the AHRS subscription.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
