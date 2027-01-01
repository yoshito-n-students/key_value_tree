#include <chrono>
#include <string>

#include <key_value_tree/tree.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>

#include <gtest/gtest.h>

using namespace key_value_tree;

/////////////////
// Test protocol
/////////////////

template <typename Message>
void runTest(const std::string &ns, const decltype(Message::data) &expected_value) {
  const Tree tree = Tree::fromYaml(YAML::Load(R"(
    number:
      int32: {positive: 42, negative: -42}
      float64: {positive: 42., negative: -42.}
    string: {positive: "42", negative: "42"}
  )"));

  const auto node = std::make_shared<rclcpp::Node>("extract_value_test", ns);

  // periodic tree publisher
  const auto pub = node->create_publisher<FlattenTree>("flatten_tree", 1);
  const auto pub_timer = node->create_wall_timer(
      std::chrono::milliseconds(500), [&]() { pub->publish(tree.flatten(node->now())); });

  // subscriber just storing received values
  typename Message::ConstSharedPtr msg;
  const auto sub = node->create_subscription<Message>(
      "value", 1, [&msg](const typename Message::ConstSharedPtr &new_msg) { msg = new_msg; });

  // receive the first value
  while (rclcpp::ok() && !msg) {
    rclcpp::spin_some(node);
    rclcpp::sleep_for(std::chrono::milliseconds(10));
  }

  // received == expected ??
  ASSERT_TRUE(msg);
  ASSERT_EQ(expected_value, msg->data);
}

/////////
// Tests
/////////

TEST(ExtractValue, int32) { runTest<std_msgs::msg::Int32>("int32_test", 42); }

TEST(ExtractValue, float64) { runTest<std_msgs::msg::Float64>("float64_test", -42.); }

TEST(ExtractValue, string) { runTest<std_msgs::msg::String>("string_test", "42"); }

////////
// Main
////////

int main(int argc, char *argv[]) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
