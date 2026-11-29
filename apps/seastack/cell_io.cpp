/*********************************************************************
 * @file  cell_io.cpp
 * @brief YAML serialization for subprocess cell execution IPC.
 *********************************************************************/

#include "cell_io.h"
#include <seastack/hydro/config/yaml_parser.h>
#include <seastack/hydro/config/hydro_config.h>

#include <yaml-cpp/yaml.h>

#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>

namespace seastack::app {

void WriteCellConfigYAML(const std::string& path,
                         const SingleRunConfig& config,
                         double hs, double tp, double heading_deg, int seed) {
    YAML::Emitter out;
    out.SetDoublePrecision(std::numeric_limits<double>::max_digits10);
    out << YAML::BeginMap;
    out << YAML::Key << "model_file"      << YAML::Value << config.model_file;
    out << YAML::Key << "simulation_file" << YAML::Value << config.simulation_file;
    out << YAML::Key << "setup_file"      << YAML::Value << config.setup_file;
    out << YAML::Key << "cell_index"      << YAML::Value << YAML::Flow << config.cell_index;

    // Write hydro file path (for subprocess to load and patch)
    if (auto* hp = std::get_if<std::string>(&config.hydro_source)) {
        out << YAML::Key << "hydro_file" << YAML::Value << *hp;
    }

    out << YAML::Key << "hs"          << YAML::Value << hs;
    out << YAML::Key << "tp"          << YAML::Value << tp;
    out << YAML::Key << "heading_deg" << YAML::Value << heading_deg;
    out << YAML::Key << "seed"        << YAML::Value << seed;

    out << YAML::Key << "output_directory" << YAML::Value << config.output_directory;
    if (!config.diagnostics_output_directory.empty()) {
        out << YAML::Key << "diagnostics_output_directory" << YAML::Value
            << config.diagnostics_output_directory;
    }
    out << YAML::Key << "cell_label"       << YAML::Value << config.cell_label;
    out << YAML::Key << "concise_cli"      << YAML::Value << config.concise_cli;
    out << YAML::Key << "nogui"            << YAML::Value << config.nogui;
    out << YAML::Key << "debug_mode"       << YAML::Value << config.debug_mode;
    out << YAML::Key << "profile_mode"     << YAML::Value << config.profile_mode;
    out << YAML::Key << "capture_pto_total_timeseries" << YAML::Value << config.capture_pto_total_timeseries;
    out << YAML::Key << "controller_file" << YAML::Value << config.controller_file;
    out << YAML::Key << "ropes_file" << YAML::Value << config.ropes_file;
    if (config.has_external_pto) {
        const auto emit_pto = [&](const auto& pto) {
            YAML::Node n;
            n["link"] = pto.link_name;
            n["command"] = pto.command;
            n["config_json"] = pto.config_json;
            n["working_directory"] = pto.working_directory;
            n["timeout_ms"] = pto.timeout_ms;
            n["rich_state"] = pto.rich_state;
            n["combine_native"] = pto.combine_native;
            out << n;
        };
        out << YAML::Key << "external_ptos" << YAML::Value << YAML::BeginSeq;
        if (config.external_ptos.empty()) emit_pto(config.external_pto);
        for (const auto& pto : config.external_ptos) emit_pto(pto);
        out << YAML::EndSeq;
    }
    out << YAML::Key << "cli_output_level" << YAML::Value << config.cli_output_level;

    // Export config
    {
        std::string level_str = "standard";
        if (config.export_config.level == seastack::chrono::ExportLevel::kCompact)
            level_str = "compact";
        else if (config.export_config.level == seastack::chrono::ExportLevel::kDetailed)
            level_str = "detailed";
        out << YAML::Key << "export_level"       << YAML::Value << level_str;
        out << YAML::Key << "export_decimation"  << YAML::Value << config.export_config.decimation;
        out << YAML::Key << "export_compression" << YAML::Value << config.export_config.compression;
        out << YAML::Key << "export_float32"     << YAML::Value << config.export_config.use_float32;
    }

    out << YAML::EndMap;

    std::ofstream f(path);
    if (!f.is_open()) throw std::runtime_error("Cannot write cell config: " + path);
    f << out.c_str();
    f.close();
    if (!f) throw std::runtime_error("Incomplete cell config: " + path);
}

SingleRunConfig ReadCellConfigYAML(const std::string& path) {
    auto node = YAML::LoadFile(path);
    SingleRunConfig cfg;
    cfg.model_file      = node["model_file"].as<std::string>();
    cfg.simulation_file = node["simulation_file"].as<std::string>();
    cfg.setup_file      = node["setup_file"].as<std::string>("");
    if (node["cell_index"]) cfg.cell_index = node["cell_index"].as<std::vector<int>>();

    // Load hydro file, then patch wave overrides
    std::string hydro_file;
    if (node["hydro_file"]) {
        hydro_file = node["hydro_file"].as<std::string>();
    }

    if (!hydro_file.empty()) {
        cfg.hydro_yaml_path = hydro_file;
        auto hydro_data = seastack::hydro::ReadHydroYAML(hydro_file);
        hydro_data.waves.height    = node["hs"].as<double>();
        hydro_data.waves.period    = node["tp"].as<double>();
        hydro_data.waves.direction = node["heading_deg"].as<double>();
        hydro_data.waves.seed      = node["seed"].as<int>();
        cfg.hydro_source = hydro_data;
    } else {
        cfg.hydro_source = std::string{};
    }

    if (node["output_directory"]) cfg.output_directory = node["output_directory"].as<std::string>();
    if (node["diagnostics_output_directory"]) {
        cfg.diagnostics_output_directory =
            node["diagnostics_output_directory"].as<std::string>();
    }
    if (node["cell_label"])       cfg.cell_label       = node["cell_label"].as<std::string>();
    cfg.capture_pto_total_timeseries = node["capture_pto_total_timeseries"].as<bool>(false);
    cfg.controller_file = node["controller_file"].as<std::string>("");
    cfg.ropes_file = node["ropes_file"].as<std::string>("");
    for (const auto& n : node["external_ptos"]) {
        seastack::infra::SetupConfig::ExternalPtoConfig pto;
        pto.link_name = n["link"].as<std::string>();
        pto.command = n["command"].as<std::vector<std::string>>();
        pto.config_json = n["config_json"].as<std::string>();
        pto.working_directory = n["working_directory"].as<std::string>();
        pto.timeout_ms = n["timeout_ms"].as<int>();
        pto.rich_state = n["rich_state"].as<bool>();
        pto.combine_native = n["combine_native"].as<bool>();
        cfg.external_ptos.push_back(std::move(pto));
    }
    cfg.has_external_pto = !cfg.external_ptos.empty();
    if (cfg.has_external_pto) cfg.external_pto = cfg.external_ptos.front();
    if (node["concise_cli"])      cfg.concise_cli      = node["concise_cli"].as<bool>();
    if (node["nogui"])            cfg.nogui            = node["nogui"].as<bool>();
    if (node["debug_mode"])       cfg.debug_mode       = node["debug_mode"].as<bool>();
    if (node["profile_mode"])     cfg.profile_mode     = node["profile_mode"].as<bool>();
    if (node["cli_output_level"]) cfg.cli_output_level = node["cli_output_level"].as<std::string>();

    // Export config
    if (node["export_level"]) {
        std::string lv = node["export_level"].as<std::string>();
        if (lv == "compact")       cfg.export_config.level = seastack::chrono::ExportLevel::kCompact;
        else if (lv == "detailed") cfg.export_config.level = seastack::chrono::ExportLevel::kDetailed;
        else                       cfg.export_config.level = seastack::chrono::ExportLevel::kStandard;
    }
    if (node["export_decimation"])  cfg.export_config.decimation   = node["export_decimation"].as<int>();
    if (node["export_compression"]) cfg.export_config.compression  = node["export_compression"].as<bool>();
    if (node["export_float32"])     cfg.export_config.use_float32  = node["export_float32"].as<bool>();

    return cfg;
}

void WriteCellResultYAML(const std::string& path,
                         const SingleRunResult& result, const std::string& cell_label) {
    YAML::Emitter out;
    out.SetDoublePrecision(std::numeric_limits<double>::max_digits10);
    out << YAML::BeginMap;
    out << YAML::Key << "exit_code"           << YAML::Value << result.exit_code;
    out << YAML::Key << "cell_label"          << YAML::Value << cell_label;
    out << YAML::Key << "cell_index"          << YAML::Value << YAML::Flow << result.cell_index;
    out << YAML::Key << "diverged"            << YAML::Value << result.diverged;
    out << YAML::Key << "sim_time_final"      << YAML::Value << result.sim_time_final;
    out << YAML::Key << "wall_time_s"         << YAML::Value << result.wall_time_s;
    out << YAML::Key << "error_message"       << YAML::Value << result.error_message;
    out << YAML::Key << "total_mean_power_W"  << YAML::Value << result.total_mean_power_W;
    out << YAML::Key << "total_energy_J"      << YAML::Value << result.total_energy_J;
    if (!result.pto_total_time_s.empty()) {
        out << YAML::Key << "time_s" << YAML::Value << YAML::Flow << result.pto_total_time_s;
        out << YAML::Key << "power_W" << YAML::Value << YAML::Flow << result.pto_total_power_W;
    }
    out << YAML::EndMap;

    std::ofstream f(path);
    if (!f.is_open()) throw std::runtime_error("Cannot write cell result: " + path);
    f << out.c_str();
    f.close();
    if (!f) throw std::runtime_error("Incomplete cell result: " + path);
}

SingleRunResult ReadCellResultYAML(const std::string& path, const std::string& expected_label) {
    auto node = YAML::LoadFile(path);
    if (!expected_label.empty() && node["cell_label"].as<std::string>() != expected_label)
        throw std::runtime_error("Cell result identity mismatch: " + path);
    SingleRunResult result;
    if (node["cell_index"]) result.cell_index = node["cell_index"].as<std::vector<int>>();
    result.exit_code = node["exit_code"].as<int>();
    result.diverged = node["diverged"].as<bool>();
    result.sim_time_final = node["sim_time_final"].as<double>();
    result.wall_time_s = node["wall_time_s"].as<double>();
    if (node["error_message"])      result.error_message     = node["error_message"].as<std::string>();
    result.total_mean_power_W = node["total_mean_power_W"].as<double>();
    result.total_energy_J = node["total_energy_J"].as<double>();
    if (node["time_s"]) {
        result.pto_total_time_s = node["time_s"].as<std::vector<double>>();
        result.pto_total_power_W = node["power_W"].as<std::vector<double>>();
    }
    return result;
}

}  // namespace seastack::app
