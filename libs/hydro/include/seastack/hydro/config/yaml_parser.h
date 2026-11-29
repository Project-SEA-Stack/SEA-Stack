/*********************************************************************
 * @file  yaml_parser.h
 *
 * @brief YAML parser for hydro.yaml files.
 *
 * This is an internal header. Library consumers should use the public
 * LoadHydroConfigFromYaml() function from config_loader.h instead.
 *********************************************************************/

#ifndef SEASTACK_HYDRO_CONFIG_YAML_PARSER_H
#define SEASTACK_HYDRO_CONFIG_YAML_PARSER_H

#include <seastack/hydro/config/hydro_config.h>
#include <string>

namespace seastack::hydro {

/**
 * @brief Read and parse a hydro.yaml file into YAMLHydroData structure.
 *
 * @param hydro_file_path Path to the hydro.yaml file to parse.
 * @return YAMLHydroData containing the parsed configuration.
 * @throws std::runtime_error if the file cannot be read or parsed.
 */
YAMLHydroData ReadHydroYAML(const std::string& hydro_file_path);

/**
 * @brief Check settings that must hold however the configuration was produced.
 *
 * Called at the end of ReadHydroYAML and again by the Chrono adapter before a
 * hydrodynamic system is built, so settings changed after parsing (for example
 * by a campaign cell) are covered. Holds: finite wave height, period and
 * direction; moordyn.enabled requires an input_file that names a file; the
 * excitation method, radiation method and smoothing type are recognised names.
 *
 * @throws std::invalid_argument naming the setting.
 */
void ValidateHydroConfig(const YAMLHydroData& data);

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_CONFIG_YAML_PARSER_H

