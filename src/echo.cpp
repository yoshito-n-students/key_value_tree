#include <memory>

#include <key_value_tree/tree.hpp>
#include <rclcpp/rclcpp.hpp>

namespace kvt = key_value_tree;

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("echo");
  const auto sub = node->create_subscription<kvt::FlattenTree>(
      "flatten_tree", 1, [&node](const kvt::FlattenTree &msg) {
        RCLCPP_INFO_STREAM(node->get_logger(), "\n" << kvt::Tree::fromFlattenTree(msg));
      });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
