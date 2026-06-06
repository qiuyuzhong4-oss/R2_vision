#pragma once

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace rc_decision
{

using CommandValue = std::variant<std::string, double, bool, std::vector<std::string>>;
using CommandMap = std::unordered_map<std::string, CommandValue>;

std::string default_config_path();
YAML::Node load_yaml_file(const std::string & path);
YAML::Node mission_node_from_root(const YAML::Node & root);

CommandMap parse_command(const std::string & raw);
std::string command_string(
  const CommandMap & cmd, const std::string & key, const std::string & fallback = "");
double command_double(const CommandMap & cmd, const std::string & key, double fallback = 0.0);
int command_int(const CommandMap & cmd, const std::string & key, int fallback = 0);
bool command_bool(const CommandMap & cmd, const std::string & key, bool fallback = false);
std::vector<std::string> command_string_list(const CommandMap & cmd, const std::string & key);

std::string json_escape(const std::string & value);
std::string json_field(const std::string & key, const std::string & value, bool quote = true);
std::string json_field(const std::string & key, const char * value);
std::string json_field(const std::string & key, double value);
std::string json_field(const std::string & key, int value);
std::string json_field(const std::string & key, bool value);
std::string json_string_array(const std::string & key, const std::vector<std::string> & values);

template<typename T>
T yaml_get(const YAML::Node & node, const std::string & key, const T & fallback)
{
  if (!node || !node[key]) {
    return fallback;
  }
  try {
    return node[key].as<T>();
  } catch (const YAML::Exception &) {
    return fallback;
  }
}

template<typename T>
std::vector<T> yaml_vector(
  const YAML::Node & node, const std::string & key, const std::vector<T> & fallback = {})
{
  if (!node || !node[key] || !node[key].IsSequence()) {
    return fallback;
  }
  std::vector<T> values;
  for (const auto & item : node[key]) {
    try {
      values.push_back(item.as<T>());
    } catch (const YAML::Exception &) {
      return fallback;
    }
  }
  return values;
}

uint8_t clamp_uint8(int value);
double angle_error(double a, double b);
std::vector<double> parse_pole_lift(
  const YAML::Node & node, const std::vector<double> & fallback);

}  // namespace rc_decision
