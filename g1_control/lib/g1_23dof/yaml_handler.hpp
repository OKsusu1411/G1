#ifndef _YAML_HANDLER_H
#define _YAML_HANDLER_H

#include <yaml-cpp/yaml.h>
#include <cstdio>
#include <stdexcept>
#include <string>

// Read setting parameters from YAML file
// Load into buffer
template<typename T>
void inline load_setting(T& buffer, const YAML::Node& config, const char* key) {
  const YAML::Node node = config[key];
  const bool missing = !node.IsDefined() || node.IsNull();
  const bool blank = !missing && node.IsScalar() &&
                     node.Scalar().find_first_not_of(" \t\r\n") == std::string::npos;
  if (missing || blank) {
    throw std::runtime_error(std::string("Expected a non-empty value for ") + key);
  }
  try {
    buffer = node.as<T>();
  } catch (const YAML::BadConversion& error) {
    throw std::runtime_error(std::string("Invalid value for ") + key + ": " + error.what());
  }
};

// Return into value
template<typename T>
T inline load_setting(const YAML::Node& config, const char* key) {
  T value{};
  load_setting(value, config, key);
  return value;
}

// Write setting into YAML file (on progress)
template<typename T>
void inline write_setting(T& buffer, const YAML::Node& config, const char* key) {
    // Maybe later haha
};

#endif // _YAML_HANDLER_H