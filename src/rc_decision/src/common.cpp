#include "rc_decision/common.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <sstream>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace rc_decision
{
namespace
{

std::string trim(const std::string & input)
{
  auto begin = input.begin();
  while (begin != input.end() && std::isspace(static_cast<unsigned char>(*begin))) {
    ++begin;
  }
  auto end = input.end();
  while (end != begin && std::isspace(static_cast<unsigned char>(*(end - 1)))) {
    --end;
  }
  return std::string(begin, end);
}

std::string unquote(const std::string & raw)
{
  const auto text = trim(raw);
  if (text.size() < 2 || text.front() != '"' || text.back() != '"') {
    return text;
  }
  std::string out;
  bool escaped = false;
  for (size_t i = 1; i + 1 < text.size(); ++i) {
    const char c = text[i];
    if (escaped) {
      switch (c) {
        case 'n':
          out.push_back('\n');
          break;
        case 't':
          out.push_back('\t');
          break;
        case 'r':
          out.push_back('\r');
          break;
        default:
          out.push_back(c);
          break;
      }
      escaped = false;
    } else if (c == '\\') {
      escaped = true;
    } else {
      out.push_back(c);
    }
  }
  return out;
}

std::vector<std::string> split_json_fields(const std::string & object_text)
{
  std::vector<std::string> fields;
  std::string current;
  bool in_string = false;
  bool escaped = false;
  int bracket_depth = 0;

  for (const char c : object_text) {
    if (escaped) {
      current.push_back(c);
      escaped = false;
      continue;
    }
    if (c == '\\' && in_string) {
      current.push_back(c);
      escaped = true;
      continue;
    }
    if (c == '"') {
      in_string = !in_string;
      current.push_back(c);
      continue;
    }
    if (!in_string) {
      if (c == '[') {
        ++bracket_depth;
      } else if (c == ']') {
        --bracket_depth;
      } else if (c == ',' && bracket_depth == 0) {
        fields.push_back(trim(current));
        current.clear();
        continue;
      }
    }
    current.push_back(c);
  }
  if (!trim(current).empty()) {
    fields.push_back(trim(current));
  }
  return fields;
}

size_t find_top_level_colon(const std::string & field)
{
  bool in_string = false;
  bool escaped = false;
  for (size_t i = 0; i < field.size(); ++i) {
    const char c = field[i];
    if (escaped) {
      escaped = false;
      continue;
    }
    if (c == '\\' && in_string) {
      escaped = true;
      continue;
    }
    if (c == '"') {
      in_string = !in_string;
      continue;
    }
    if (!in_string && c == ':') {
      return i;
    }
  }
  return std::string::npos;
}

std::vector<std::string> parse_string_array(const std::string & raw)
{
  const auto text = trim(raw);
  if (text.size() < 2 || text.front() != '[' || text.back() != ']') {
    return {};
  }
  std::vector<std::string> values;
  for (const auto & field : split_json_fields(text.substr(1, text.size() - 2))) {
    const auto value = trim(field);
    if (value.empty()) {
      continue;
    }
    values.push_back(unquote(value));
  }
  return values;
}

CommandValue parse_value(const std::string & raw)
{
  const auto text = trim(raw);
  if (text.empty()) {
    return std::string();
  }
  if (text.front() == '[' && text.back() == ']') {
    return parse_string_array(text);
  }
  if (text == "true") {
    return true;
  }
  if (text == "false") {
    return false;
  }
  if (text.front() == '"' && text.back() == '"') {
    return unquote(text);
  }
  char * end_ptr = nullptr;
  const double value = std::strtod(text.c_str(), &end_ptr);
  if (end_ptr != text.c_str() && *end_ptr == '\0') {
    return value;
  }
  return text;
}

}  // namespace

std::string default_config_path()
{
  try {
    return ament_index_cpp::get_package_share_directory("rc_decision") + "/config/mission.yaml";
  } catch (const std::exception &) {
    return (std::filesystem::path(__FILE__).parent_path().parent_path() / "config" /
            "mission.yaml")
      .string();
  }
}

YAML::Node load_yaml_file(const std::string & path)
{
  return YAML::LoadFile(std::filesystem::path(path).string());
}

YAML::Node mission_node_from_root(const YAML::Node & root)
{
  if (root && root["mission"]) {
    return root["mission"];
  }
  return root;
}

CommandMap parse_command(const std::string & raw)
{
  CommandMap out;
  const auto text = trim(raw);
  if (text.empty()) {
    return out;
  }
  if (text.front() != '{' || text.back() != '}') {
    out["command"] = text;
    return out;
  }

  const auto body = text.substr(1, text.size() - 2);
  for (const auto & field : split_json_fields(body)) {
    const auto colon = find_top_level_colon(field);
    if (colon == std::string::npos) {
      continue;
    }
    const auto key = unquote(field.substr(0, colon));
    out[key] = parse_value(field.substr(colon + 1));
  }
  return out;
}

std::string command_string(
  const CommandMap & cmd, const std::string & key, const std::string & fallback)
{
  const auto iter = cmd.find(key);
  if (iter == cmd.end()) {
    return fallback;
  }
  if (const auto * value = std::get_if<std::string>(&iter->second)) {
    return *value;
  }
  if (const auto * value = std::get_if<double>(&iter->second)) {
    std::ostringstream out;
    out << *value;
    return out.str();
  }
  if (const auto * value = std::get_if<bool>(&iter->second)) {
    return *value ? "true" : "false";
  }
  return fallback;
}

double command_double(const CommandMap & cmd, const std::string & key, double fallback)
{
  const auto iter = cmd.find(key);
  if (iter == cmd.end()) {
    return fallback;
  }
  if (const auto * value = std::get_if<double>(&iter->second)) {
    return *value;
  }
  if (const auto * value = std::get_if<std::string>(&iter->second)) {
    try {
      return std::stod(*value);
    } catch (const std::exception &) {
      return fallback;
    }
  }
  if (const auto * value = std::get_if<bool>(&iter->second)) {
    return *value ? 1.0 : 0.0;
  }
  return fallback;
}

int command_int(const CommandMap & cmd, const std::string & key, int fallback)
{
  return static_cast<int>(std::lround(command_double(cmd, key, static_cast<double>(fallback))));
}

bool command_bool(const CommandMap & cmd, const std::string & key, bool fallback)
{
  const auto iter = cmd.find(key);
  if (iter == cmd.end()) {
    return fallback;
  }
  if (const auto * value = std::get_if<bool>(&iter->second)) {
    return *value;
  }
  if (const auto * value = std::get_if<double>(&iter->second)) {
    return std::fabs(*value) > 1e-9;
  }
  if (const auto * value = std::get_if<std::string>(&iter->second)) {
    const auto text = trim(*value);
    return text == "1" || text == "true" || text == "yes" || text == "on";
  }
  return fallback;
}

std::vector<std::string> command_string_list(const CommandMap & cmd, const std::string & key)
{
  const auto iter = cmd.find(key);
  if (iter == cmd.end()) {
    return {};
  }
  if (const auto * value = std::get_if<std::vector<std::string>>(&iter->second)) {
    return *value;
  }
  if (const auto * value = std::get_if<std::string>(&iter->second)) {
    if (!value->empty()) {
      return {*value};
    }
  }
  return {};
}

std::string json_escape(const std::string & value)
{
  std::string out;
  for (const char c : value) {
    switch (c) {
      case '\\':
        out += "\\\\";
        break;
      case '"':
        out += "\\\"";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        out.push_back(c);
        break;
    }
  }
  return out;
}

std::string json_field(const std::string & key, const std::string & value, bool quote)
{
  if (quote) {
    return "\"" + json_escape(key) + "\":\"" + json_escape(value) + "\"";
  }
  return "\"" + json_escape(key) + "\":" + value;
}

std::string json_field(const std::string & key, const char * value)
{
  return json_field(key, std::string(value == nullptr ? "" : value));
}

std::string json_field(const std::string & key, double value)
{
  std::ostringstream out;
  out << "\"" << json_escape(key) << "\":" << value;
  return out.str();
}

std::string json_field(const std::string & key, int value)
{
  return "\"" + json_escape(key) + "\":" + std::to_string(value);
}

std::string json_field(const std::string & key, bool value)
{
  return "\"" + json_escape(key) + "\":" + (value ? "true" : "false");
}

std::string json_string_array(const std::string & key, const std::vector<std::string> & values)
{
  std::string out = "\"" + json_escape(key) + "\":[";
  for (size_t i = 0; i < values.size(); ++i) {
    if (i > 0) {
      out += ",";
    }
    out += "\"" + json_escape(values[i]) + "\"";
  }
  out += "]";
  return out;
}

uint8_t clamp_uint8(int value)
{
  return static_cast<uint8_t>(std::max(0, std::min(255, value)));
}

double angle_error(double a, double b)
{
  return std::atan2(std::sin(a - b), std::cos(a - b));
}

std::vector<double> parse_pole_lift(
  const YAML::Node & node, const std::vector<double> & fallback)
{
  if (!node) {
    return fallback;
  }
  try {
    if (node.IsSequence() && node.size() >= 2) {
      return {node[0].as<double>(), node[1].as<double>()};
    }
    if (node.IsMap()) {
      const double front = node["front"] ? node["front"].as<double>() :
        (node["f"] ? node["f"].as<double>() : fallback.at(0));
      const double back = node["back"] ? node["back"].as<double>() :
        (node["b"] ? node["b"].as<double>() : fallback.at(1));
      return {front, back};
    }
  } catch (const YAML::Exception &) {
    return fallback;
  }
  return fallback;
}

}  // namespace rc_decision
