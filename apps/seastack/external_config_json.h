#pragma once

#include <string>
#include <yaml-cpp/yaml.h>

namespace seastack::app {
/// Encode the opaque configuration passed to external PTOs and controllers.
std::string YamlToJson(const YAML::Node& node);
}
