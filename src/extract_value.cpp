#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <key_value_tree/msg/flatten_tree.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <boost/range/algorithm/find.hpp>

using FlattenTree = key_value_tree::msg::FlattenTree;

rclcpp::Node::SharedPtr node;
std::string path;
rclcpp::PublisherBase::SharedPtr value_pub;
std::string advertised_type;

template <typename Value> struct MessageOf;
template <> struct MessageOf<std::int32_t> {
  using Type = std_msgs::msg::Int32;
};
template <> struct MessageOf<double> {
  using Type = std_msgs::msg::Float64;
};
template <> struct MessageOf<std::string> {
  using Type = std_msgs::msg::String;
};

template <typename Value>
void publishValue(const std::vector<std::string> &paths, const std::vector<Value> &values) {
  using Message = typename MessageOf<Value>::Type;
  static const std::string value_type = rosidl_generator_traits::name<Message>();

  // search keys with the query key
  const std::size_t id = boost::find(paths, path) - paths.begin();
  if (id >= paths.size()) {
    return;
  }

  // setup the publisher if never
  if (!value_pub) {
    value_pub = node->create_publisher<Message>("value", 1);
    advertised_type = value_type;
  }
  if (advertised_type != value_type) {
    RCLCPP_ERROR_STREAM_ONCE(node->get_logger(),
                             "Found a value of '"
                                 << value_type << "' with the path '" << path << "'. "
                                 << "But the publisher has already advertised with '"
                                 << advertised_type << "'. " << "Skip publishing.");
    return;
  }

  // publish the value corresponding to the found key
  Message msg;
  msg.data = values[id];
  std::static_pointer_cast<rclcpp::Publisher<Message>>(value_pub)->publish(msg);
}

void onFlattenTreeReceived(const FlattenTree &flatten_tree) {
  publishValue(flatten_tree.int32_paths, flatten_tree.int32_values);
  publishValue(flatten_tree.float64_paths, flatten_tree.float64_values);
  publishValue(flatten_tree.string_paths, flatten_tree.string_values);
}

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  node = std::make_shared<rclcpp::Node>("extract_value");

  path = node->declare_parameter<std::string>("path", "");

  const auto flatten_tree_sub =
      node->create_subscription<FlattenTree>("flatten_tree", 1, onFlattenTreeReceived);

  rclcpp::spin(node);

  // destroy the global objects before the middleware is finalized
  value_pub.reset();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
