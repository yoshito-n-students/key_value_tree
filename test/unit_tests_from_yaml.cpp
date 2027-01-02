#include <key_value_tree/tree.hpp>
#include <yaml-cpp/yaml.h>

#include <gtest/gtest.h>

using namespace key_value_tree;

TEST(FromYaml, valid) {
  const YAML::Node params = YAML::Load(R"(
    number:
      int32: {positive: 42, negative: -42}
      float64: {positive: 42., negative: -42.}
    string: {positive: "42", negative: "-42"}
  )");

  // tree from params
  Tree tree;
  ASSERT_NO_THROW(tree = Tree::fromYaml(params));

  // check tree contents
  using P = Tree::Parent;
  const Tree expected_tree = P{{"number",                  //
                                P{{"float64",              //
                                   P{{"negative", -42.},   //
                                     {"positive", 42.}}},  //
                                  {"int32",                //
                                   P{{"negative", -42},    //
                                     {"positive", 42}}}}}, //
                               {"string",                  //
                                P{{"negative", "-42"},     //
                                  {"positive", "42"}}}};
  ASSERT_EQ(expected_tree, tree);
}

TEST(FromYaml, invalid) {
  const YAML::Node params = YAML::Load(R"(
    boolean: {"true": true, "false": false}
    int32: {positive: 42, negative: -42}
    string: {positive: "42", negative: "-42"}
  )");

  // tree from params
  Tree tree;
  ASSERT_THROW(tree = Tree::fromYaml(params), std::runtime_error);
}
