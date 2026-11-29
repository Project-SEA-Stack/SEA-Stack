/*********************************************************************
 * @file  campaign_runner.cpp
 * @brief Implementation of the power-matrix campaign runner.
 *
 * Parses a campaign YAML, enumerates cells, applies a steepness filter,
 * runs each cell serially via RunSingleCase(), and writes a sparse
 * summary HDF5 (+ optional CSV, + optional AEP).
 *********************************************************************/

#include "campaign_runner.h"
#include "single_run.h"
#include "cell_io.h"

#include <seastack/config.h>
#include <seastack/version.h>
#include <seastack/infra/config/yaml_discovery.h>
#include <seastack/infra/logging.h>
#include <seastack/hydro/config/yaml_parser.h>
#include <seastack/hydro/config/hydro_config.h>
#include <seastack/adapters/chrono/setup_from_yaml.h>

#ifdef SEASTACK_HAVE_EXTERNAL
#include "external_pto_yaml.h"
#endif

#ifdef SEASTACK_HAVE_HYDRO_IO
#include <H5Cpp.h>
#include <seastack/hydro_io/h5_writer.h>
#endif

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
#include <set>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <seastack/core/internal/windows_argv.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <spawn.h>
#include <sys/file.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

namespace seastack::app {

using seastack::hydro::YAMLHydroData;
using seastack::hydro::ReadHydroYAML;

// ============================================================================
// Campaign config types (internal)
// ============================================================================
namespace {

/// Why the campaign's hs and tp axes cannot change the template's sea, or an
/// empty string when they can. A cell sets waves.height and waves.period; they
/// define a regular sea or a single irregular spectrum, but have no effect on
/// still water, spectral partitions or an imported elevation record (which takes
/// precedence for any wave type).
std::string FixedSeaReason(const std::string& hydro_file, const seastack::hydro::WaveSettings& ws) {
    if (hydro_file.empty()) return "the case has no hydrodynamics file, so it has no sea";
    std::string type = ws.type;
    std::transform(type.begin(), type.end(), type.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    // Same order as CreateWaveFromSettings: a still-water type ignores eta_file.
    if (type == "still" || type == "no_wave" || type == "still_ci") {
        return "the template is still water (waves.type: " + ws.type + ")";
    }
    if (!ws.eta_file.empty()) return "the template's sea is the imported elevation record " + ws.eta_file;
    if (type == "irregular" && !ws.partitions.empty()) {
        return "the template defines its sea by " + std::to_string(ws.partitions.size()) + " spectral partitions";
    }
    return {};
}

// Cell directories and summaries have stable user-facing paths. Only one
// campaign may write them at a time; process exit releases the OS lock.
class CampaignOutputLock {
  public:
    explicit CampaignOutputLock(const std::filesystem::path& directory) {
        const auto path = directory / ".campaign.lock";
#ifdef _WIN32
        handle_ = CreateFileW(path.c_str(), GENERIC_WRITE, 0, nullptr, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
#else
        fd_ = open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0666);
        if (fd_ >= 0 && flock(fd_, LOCK_EX | LOCK_NB) != 0) {
            close(fd_);
            fd_ = -1;
        }
#endif
    }
    CampaignOutputLock(const CampaignOutputLock&) = delete;
    CampaignOutputLock& operator=(const CampaignOutputLock&) = delete;
    bool acquired() const {
#ifdef _WIN32
        return handle_ != INVALID_HANDLE_VALUE;
#else
        return fd_ >= 0;
#endif
    }
    ~CampaignOutputLock() {
        if (!acquired()) return;
#ifdef _WIN32
        CloseHandle(handle_);
#else
        close(fd_);
#endif
    }
  private:
#ifdef _WIN32
    HANDLE handle_ = INVALID_HANDLE_VALUE;
#else
    int fd_ = -1;
#endif
};

int RunCellProcess(const std::filesystem::path& exe, const std::filesystem::path& config,
                   bool quiet, bool debug) {
#ifdef _WIN32
    std::vector<std::wstring> args{exe.wstring()};
    if (quiet) args.emplace_back(L"--quiet");
    if (debug) args.emplace_back(L"--debug");
    args.emplace_back(L"--run-cell");
    args.push_back(config.wstring());
    auto line = seastack::internal::WindowsCommandLine(args);
    STARTUPINFOW startup{};
    startup.cb = sizeof(startup);
    PROCESS_INFORMATION process{};
    if (!CreateProcessW(exe.c_str(), line.data(), nullptr, nullptr, FALSE, 0, nullptr, nullptr,
                        &startup, &process)) throw std::runtime_error("Could not launch campaign cell");
    CloseHandle(process.hThread);
    DWORD code = 1;
    const bool exited = WaitForSingleObject(process.hProcess, INFINITE) == WAIT_OBJECT_0 &&
                        GetExitCodeProcess(process.hProcess, &code);
    CloseHandle(process.hProcess);
    if (!exited) throw std::runtime_error("Could not obtain campaign cell exit status");
    return static_cast<int>(code);
#else
    std::vector<std::string> args{exe.string()};
    if (quiet) args.emplace_back("--quiet");
    if (debug) args.emplace_back("--debug");
    args.emplace_back("--run-cell");
    args.push_back(config.string());
    std::vector<char*> argv;
    for (auto& arg : args) argv.push_back(arg.data());
    argv.push_back(nullptr);
    pid_t pid;
    if (posix_spawn(&pid, exe.c_str(), nullptr, nullptr, argv.data(), environ) != 0)
        throw std::runtime_error("Could not launch campaign cell");
    int status = 0;
    while (waitpid(pid, &status, 0) < 0) {
        if (errno != EINTR) throw std::runtime_error("Could not obtain campaign cell exit status");
    }
    return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
#endif
}

struct AxisSpec {
    std::vector<double> values;
};

struct ScatterEntry {
    double hs;
    double tp;
    double weight;
};

struct CampaignConfig {
    // Case paths (resolved)
    std::string case_directory;
    std::string setup_file;   // case.setup as given (relative to the case directory); empty = discover
    std::string setup_path;   // resolved setup file, carried to every cell; empty = none
    std::string setup_source; // how setup_path was chosen (recorded in the summary)
    std::string seed_source;  // where the seed axis values come from (recorded in the summary)
    std::string model_file;
    std::string simulation_file;
    std::string hydro_file;

    bool has_external_pto = false;
    seastack::infra::SetupConfig::ExternalPtoConfig external_pto;
    std::vector<seastack::infra::SetupConfig::ExternalPtoConfig> external_ptos;
    std::string controller_file;  ///< Resolved controller YAML (empty = none)
    std::string ropes_file;       ///< Resolved ropes YAML (empty = none)

    // Axes
    AxisSpec hs;
    AxisSpec tp;
    AxisSpec heading;   // empty = single value from hydro template
    AxisSpec seed;      // empty = single value from hydro template

    // Filters
    double steepness_max = 0.07;
    bool   filters_enabled = true;

    // Scatter (optional)
    std::string scatter_file;
    std::string scatter_hs_column = "Hs";
    std::string scatter_tp_column = "Tp";
    std::string scatter_weight_column = "probability";

    // Output
    std::string output_directory;
    bool per_cell_h5 = false;
    bool csv_output  = false;
    /// Embed per-cell total PTO power time series under /timeseries.
    /// Default true; set output.summary_timeseries: false to reduce summary HDF5 size.
    bool summary_timeseries = true;

    // Execution
    int max_workers = 1;  // 1 = serial (in-process); >1 = subprocess parallelism
};

/// Cell state (RUNTIME_OUTPUT.md): ok; excluded, intentionally not run (the
/// steepness filter); failed. The codes are those of /cells/status.
enum class CellStatus : uint8_t {
    kOk       = 0,
    kExcluded = 1,
    kFailed   = 2
};

struct CellRecord {
    /// Identity: position on the hs, tp, heading and seed axes. Carried in the
    /// cell configuration and result and checked when the result is applied.
    std::array<int, 4> index{};
    double hs         = 0.0;
    double tp         = 0.0;
    double heading_deg = 0.0;
    int    seed       = 1;
    CellStatus status = CellStatus::kOk;
    std::string skip_reason;

    double mean_absorbed_power_W   = std::numeric_limits<double>::quiet_NaN();
    double total_absorbed_energy_J = std::numeric_limits<double>::quiet_NaN();
    double wall_time_s             = 0.0;
    int    exit_code               = -1;

    std::vector<double> pto_total_time_s;
    std::vector<double> pto_total_power_W;
};

/// Directory name and log label in the v1.1.0 form, e.g. Hs=2.3_Tp=8_Dir=0_S=1
/// (six significant digits). It is not the cell's identity (CellRecord::index):
/// a campaign in which two cells would share a name stops before any cell runs.
std::string CellRecordLabel(const CellRecord& c) {
    std::ostringstream label;
    label << "Hs=" << c.hs << "_Tp=" << c.tp << "_Dir=" << c.heading_deg << "_S=" << c.seed;
    return label.str();
}

std::string CellIndexText(const std::vector<int>& index) {
    if (index.size() != 4) return "(none)";
    return "(hs " + std::to_string(index[0]) + ", tp " + std::to_string(index[1]) + ", heading " +
           std::to_string(index[2]) + ", seed " + std::to_string(index[3]) + ")";
}

std::vector<int> CellIndexVector(const CellRecord& c) { return {c.index.begin(), c.index.end()}; }

/// Coverage of the scatter table by ok cells, and the AEP when it is complete
/// (RUNTIME_OUTPUT.md): every scatter row with positive probability is matched
/// by exactly one ok cell.
struct AepCoverage {
    bool requested = false;
    bool complete = false;
    std::string reason;  ///< Why the AEP is unavailable; empty when complete.
    double annual_energy_Wh = std::numeric_limits<double>::quiet_NaN();
    double probability_covered = 0.0;   ///< Sum of the matched positive probabilities.
    double probability_positive = 0.0;  ///< Sum of all positive probabilities in the table.
    int matched_cells = 0;
    int ok_cells = 0;
};

// ============================================================================
// Helpers
// ============================================================================

/// Parse a YAML node that is either a bare list [1,2,3] or {linspace: {start,stop,num}}.
AxisSpec ParseAxisValues(const YAML::Node& node) {
    AxisSpec spec;
    if (node.IsSequence()) {
        for (const auto& v : node) {
            spec.values.push_back(v.as<double>());
        }
    } else if (node.IsMap() && node["linspace"]) {
        auto ls = node["linspace"];
        if (node.size() != 1) throw std::runtime_error("an axis map holds only linspace");
        if (!ls.IsMap() || ls.size() != 3 || !ls["start"] || !ls["stop"] || !ls["num"]) {
            throw std::runtime_error("linspace needs exactly start, stop and num");
        }
        double start = ls["start"].as<double>();
        double stop  = ls["stop"].as<double>();
        int    num   = ls["num"].as<int>();
        // v1.1.0 ran a single cell at start for num 0 or below, without a message.
        if (num < 1) throw std::runtime_error("linspace num must be at least 1");
        for (int i = 0; i < num; ++i) {
            double val = (num == 1) ? start : start + i * (stop - start) / (num - 1);
            spec.values.push_back(val);
        }
    } else if (node.IsScalar()) {
        spec.values.push_back(node.as<double>());
    } else {
        // Any other form (e.g. {values: [...]}, an empty entry) would otherwise
        // leave the axis empty, so the template's value would run unannounced.
        throw std::runtime_error("an axis must be a list [a, b, ...], {linspace: {start, stop, num}} or a number");
    }
    if (spec.values.empty()) throw std::runtime_error("an axis has no values");
    return spec;
}

/// Deep-water wave steepness proxy: Hs / (g * Tp^2 / (2*pi))
double WaveSteepness(double hs, double tp) {
    constexpr double g  = 9.80665;
    constexpr double pi = 3.14159265358979323846;
    if (tp <= 0.0) return 0.0;
    return hs / (g * tp * tp / (2.0 * pi));
}

/// Parse a simple CSV scatter table.
std::vector<ScatterEntry> LoadScatterCSV(const std::string& path,
                                          const std::string& hs_col,
                                          const std::string& tp_col,
                                          const std::string& weight_col) {
    std::vector<ScatterEntry> entries;
    std::ifstream in(path);
    if (!in.is_open()) return entries;

    std::string header_line;
    if (!std::getline(in, header_line)) return entries;

    // Parse header to find column indices
    std::vector<std::string> headers;
    {
        std::stringstream ss(header_line);
        std::string tok;
        while (std::getline(ss, tok, ',')) {
            // Trim whitespace
            auto ltrim = [](std::string& s) { s.erase(0, s.find_first_not_of(" \t\r\n")); };
            auto rtrim = [](std::string& s) { auto p = s.find_last_not_of(" \t\r\n"); if (p == std::string::npos) s.clear(); else s.erase(p+1); };
            ltrim(tok); rtrim(tok);
            headers.push_back(tok);
        }
    }

    int hs_idx = -1, tp_idx = -1, w_idx = -1;
    for (int i = 0; i < static_cast<int>(headers.size()); ++i) {
        if (headers[i] == hs_col) hs_idx = i;
        if (headers[i] == tp_col) tp_idx = i;
        if (headers[i] == weight_col) w_idx = i;
    }
    if (hs_idx < 0 || tp_idx < 0 || w_idx < 0) return entries;

    std::string line;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        std::vector<std::string> cols;
        std::stringstream ss(line);
        std::string tok;
        while (std::getline(ss, tok, ',')) cols.push_back(tok);
        if (static_cast<int>(cols.size()) <= std::max({hs_idx, tp_idx, w_idx})) return {};
        try {
            ScatterEntry e;
            auto read_number = [&](int column, double& value) {
                size_t end = 0;
                value = std::stod(cols[column], &end);
                return cols[column].find_first_not_of(" \t\r\n", end) == std::string::npos;
            };
            if (!read_number(hs_idx, e.hs) || !read_number(tp_idx, e.tp) ||
                !read_number(w_idx, e.weight)) return {};
            if (!std::isfinite(e.hs) || !std::isfinite(e.tp) || !std::isfinite(e.weight) || e.weight < 0.0)
                return {};
            entries.push_back(e);
        } catch (...) {
            return {};
        }
    }
    return entries;
}

/// Find the nearest scatter entry within tolerance for a given (hs, tp) pair.
/// Retain the row identity so the same probability cannot be used twice.
const ScatterEntry* FindScatterEntry(const std::vector<ScatterEntry>& entries,
                                     double hs, double tp, bool& ambiguous,
                                     double tol = 1e-3) {
    double best_dist2 = std::numeric_limits<double>::max();
    const ScatterEntry* best = nullptr;
    bool tied = false;
    for (const auto& e : entries) {
        double dh = e.hs - hs;
        double dt = e.tp - tp;
        double d2 = dh * dh + dt * dt;
        if (d2 < best_dist2) {
            best_dist2 = d2;
            best = &e;
            tied = false;
        } else if (best && d2 == best_dist2 && (best->weight > 0.0 || e.weight > 0.0)) {
            tied = true;
        }
    }
    if (std::sqrt(best_dist2) <= tol) {
        if (tied) ambiguous = true;
        return best;
    }
    return nullptr;
}

// ============================================================================
// Campaign YAML parsing
// ============================================================================

CampaignConfig ParseCampaignYAML(const std::string& yaml_path) {
    CampaignConfig cfg;
    auto root = YAML::LoadFile(yaml_path);
    std::filesystem::path yaml_dir = std::filesystem::path(yaml_path).parent_path();

    // Validate kind
    if (!root["kind"] || root["kind"].as<std::string>() != "performance_matrix") {
        throw std::runtime_error("Campaign YAML must have 'kind: performance_matrix'");
    }

    // Case resolution
    if (root["case"]) {
        if (root["case"].IsScalar()) {
            cfg.case_directory = (yaml_dir / root["case"].as<std::string>()).lexically_normal().string();
        } else if (root["case"].IsMap()) {
            if (root["case"]["directory"]) {
                cfg.case_directory = (yaml_dir / root["case"]["directory"].as<std::string>()).lexically_normal().string();
            }
            if (root["case"]["setup"]) {
                cfg.setup_file = root["case"]["setup"].as<std::string>();
            }
        }
    }
    if (cfg.case_directory.empty()) {
        throw std::runtime_error("Campaign YAML must specify 'case' directory");
    }

    // Axes (required: hs and tp; optional: heading, seed)
    if (!root["axes"] || !root["axes"]["hs"] || !root["axes"]["tp"]) {
        throw std::runtime_error("Campaign YAML must have 'axes' with at least 'hs' and 'tp'");
    }
    auto axis = [&](const char* name) {
        try {
            return ParseAxisValues(root["axes"][name]);
        } catch (const std::exception& e) {
            throw std::runtime_error(std::string("axes.") + name + ": " + e.what());
        }
    };
    cfg.hs = axis("hs");
    cfg.tp = axis("tp");
    if (cfg.hs.values.empty() || cfg.tp.values.empty()) throw std::runtime_error("hs and tp axes must be non-empty");
    if (root["axes"]["heading"]) {
        cfg.heading = axis("heading");
    }
    if (root["axes"]["seed"]) {
        cfg.seed = axis("seed");
    }

    // Filters
    if (root["filters"]) {
        if (root["filters"]["steepness_max"]) {
            cfg.steepness_max = root["filters"]["steepness_max"].as<double>();
        }
        if (root["filters"]["enabled"]) {
            cfg.filters_enabled = root["filters"]["enabled"].as<bool>();
        }
    }

    // Scatter
    if (root["scatter"]) {
        if (root["scatter"]["file"]) {
            cfg.scatter_file = (yaml_dir / root["scatter"]["file"].as<std::string>()).lexically_normal().string();
        }
        if (root["scatter"]["hs_column"]) cfg.scatter_hs_column = root["scatter"]["hs_column"].as<std::string>();
        if (root["scatter"]["tp_column"]) cfg.scatter_tp_column = root["scatter"]["tp_column"].as<std::string>();
        if (root["scatter"]["weight_column"]) cfg.scatter_weight_column = root["scatter"]["weight_column"].as<std::string>();
    }

    // Output
    if (root["output"]) {
        if (root["output"]["directory"]) {
            cfg.output_directory = (yaml_dir / root["output"]["directory"].as<std::string>()).lexically_normal().string();
        }
        if (root["output"]["per_cell_h5"]) cfg.per_cell_h5 = root["output"]["per_cell_h5"].as<bool>();
        if (root["output"]["csv"]) cfg.csv_output = root["output"]["csv"].as<bool>();
        if (root["output"]["summary_timeseries"]) {
            cfg.summary_timeseries = root["output"]["summary_timeseries"].as<bool>();
        }
    }
    if (cfg.output_directory.empty()) {
        cfg.output_directory = (yaml_dir / "power_matrix_output").lexically_normal().string();
    }

    // Execution
    if (root["execution"]) {
        if (root["execution"]["max_workers"]) {
            cfg.max_workers = std::max(1, root["execution"]["max_workers"].as<int>());
        }
    }

    return cfg;
}

/// Resolve the base case's setup, model, simulation and hydro files, once per
/// campaign.
///
/// Setup: an explicit case.setup (relative to the case directory) takes
/// precedence and must exist. Otherwise model.setup.yaml, else the only
/// *.setup.yaml in the directory; several candidates are an error. Files the
/// setup does not name are discovered by suffix (*.model.yaml,
/// *.simulation.yaml, *.hydro.yaml); several candidates are an error.
bool ResolveCaseFiles(CampaignConfig& cfg) {
    namespace fs = std::filesystem;
    fs::path case_dir(cfg.case_directory);
    if (!fs::exists(case_dir) || !fs::is_directory(case_dir)) {
        seastack::infra::cli::LogError("Campaign case directory not found: " + cfg.case_directory);
        return false;
    }
    // Regular files of the case directory whose name ends with `suffix`, sorted.
    auto matching = [&](const std::string& suffix) {
        std::vector<fs::path> found;
        for (const auto& entry : fs::directory_iterator(case_dir)) {
            const std::string name = entry.path().filename().u8string();
            if (entry.is_regular_file() && name.size() > suffix.size() &&
                name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
                found.push_back(entry.path());
            }
        }
        std::sort(found.begin(), found.end());
        return found;
    };
    auto names = [](const std::vector<fs::path>& paths) {
        std::string list;
        for (const auto& path : paths) list += (list.empty() ? "" : ", ") + path.filename().u8string();
        return list;
    };

    fs::path setup_path;
    if (!cfg.setup_file.empty()) {
        setup_path = case_dir / fs::u8path(cfg.setup_file);
        if (!fs::is_regular_file(setup_path)) {
            seastack::infra::cli::LogError("[campaign] case.setup names " + setup_path.lexically_normal().string() +
                                           ", which is not a file");
            return false;
        }
        cfg.setup_source = "case.setup";
    } else if (fs::is_regular_file(case_dir / "model.setup.yaml")) {
        setup_path = case_dir / "model.setup.yaml";
        cfg.setup_source = "discovered: model.setup.yaml in the case directory";
    } else {
        const auto setups = matching(".setup.yaml");
        if (setups.size() > 1) {
            seastack::infra::cli::LogError("[campaign] The case directory has several setup files (" + names(setups) +
                                           "); name one with case.setup");
            return false;
        }
        if (setups.size() == 1) {
            setup_path = setups.front();
            cfg.setup_source = "discovered: the only *.setup.yaml in the case directory";
        }
    }

    if (!setup_path.empty()) {
        cfg.setup_path = setup_path.lexically_normal().string();
        auto sc = seastack::infra::ParseSetupFile(setup_path);
        if (sc.has_model_file)
            cfg.model_file = (case_dir / sc.model_file).lexically_normal().string();
        if (sc.has_simulation_file)
            cfg.simulation_file = (case_dir / sc.simulation_file).lexically_normal().string();
        if (sc.has_hydro_file)
            cfg.hydro_file = (case_dir / sc.hydro_file).lexically_normal().string();
        if (sc.has_controller_file)
            cfg.controller_file = (case_dir / sc.controller_file).lexically_normal().string();
        if (sc.has_ropes_file)
            cfg.ropes_file = (case_dir / sc.ropes_file).lexically_normal().string();
#ifdef SEASTACK_HAVE_EXTERNAL
        try {
            LoadExternalPtoFromSetupYaml(setup_path, sc);
            cfg.has_external_pto = sc.has_external_pto;
            cfg.external_pto = sc.external_pto;
            cfg.external_ptos = sc.external_ptos;
        } catch (const std::exception& e) {
            seastack::infra::cli::LogError(
                std::string("Failed to parse external_pto: ") + e.what());
            return false;
        }
#endif
    } else {
        cfg.setup_source = "none: no setup file in the case directory";
    }

    // Files the setup does not name: the only match in the case directory.
    auto discover = [&](const std::string& suffix, std::string& file) {
        if (!file.empty()) return true;
        const auto found = matching(suffix);
        if (found.size() > 1) {
            seastack::infra::cli::LogError("[campaign] The case directory has several *" + suffix + " files (" +
                                           names(found) + ") and no setup file names one");
            return false;
        }
        if (found.size() == 1) file = found.front().lexically_normal().string();
        return true;
    };
    if (!discover(".model.yaml", cfg.model_file) || !discover(".simulation.yaml", cfg.simulation_file) ||
        !discover(".hydro.yaml", cfg.hydro_file)) {
        return false;
    }

    if (cfg.model_file.empty() || cfg.simulation_file.empty()) {
        seastack::infra::cli::LogError("Could not resolve model and simulation YAML from case: " + cfg.case_directory);
        return false;
    }

    return true;
}

#ifdef SEASTACK_HAVE_HYDRO_IO
/// Floating-point compare for axis values (YAML-derived doubles in cells vs axes).
bool NearlyEqualAxis(double a, double b) {
    const double scale = std::max({1.0, std::abs(a), std::abs(b)});
    return std::abs(a - b) <= 1e-9 * scale;
}

/// When the campaign is a full hs×tp grid with one heading and one seed, fill row-major
/// 2D buffers (index = i_hs * n_tp + i_tp) for /matrix datasets. Returns false if layout
/// does not match enumeration order or axis values disagree.
bool FillPowerMatrixBuffers(const CampaignConfig& cfg,
                            const std::vector<CellRecord>& cells,
                            size_t& n_hs_out,
                            size_t& n_tp_out,
                            std::vector<double>& power2d,
                            std::vector<double>& energy2d,
                            std::vector<double>& status2d) {
    const size_t n_hs = cfg.hs.values.size();
    const size_t n_tp = cfg.tp.values.size();
    n_hs_out = n_hs;
    n_tp_out = n_tp;
    if (cfg.heading.values.size() != 1 || cfg.seed.values.size() != 1) {
        return false;
    }
    if (n_hs == 0 || n_tp == 0) {
        return false;
    }
    if (cells.size() != n_hs * n_tp) {
        return false;
    }

    const double nanv = std::numeric_limits<double>::quiet_NaN();
    power2d.assign(n_hs * n_tp, nanv);
    energy2d.assign(n_hs * n_tp, nanv);
    status2d.assign(n_hs * n_tp, nanv);

    const double heading0 = cfg.heading.values[0];
    const int seed0       = static_cast<int>(std::lround(cfg.seed.values[0]));

    size_t idx = 0;
    for (size_t i_hs = 0; i_hs < n_hs; ++i_hs) {
        for (size_t i_tp = 0; i_tp < n_tp; ++i_tp, ++idx) {
            const CellRecord& c = cells[idx];
            if (c.index[0] != static_cast<int>(i_hs) || c.index[1] != static_cast<int>(i_tp) ||
                !NearlyEqualAxis(c.hs, cfg.hs.values[i_hs]) ||
                !NearlyEqualAxis(c.tp, cfg.tp.values[i_tp]) ||
                !NearlyEqualAxis(c.heading_deg, heading0) || c.seed != seed0) {
                return false;
            }
            const size_t k = i_hs * n_tp + i_tp;
            status2d[k] = static_cast<double>(static_cast<uint8_t>(c.status));
            if (c.status == CellStatus::kOk) {
                power2d[k]  = c.mean_absorbed_power_W;
                energy2d[k] = c.total_absorbed_energy_J;
            }
        }
    }
    return true;
}

/// Write the sparse summary HDF5 file (summary version 2, RUNTIME_OUTPUT.md).
/// /meta@file_complete is written last, after a checked flush of everything
/// else; a file without it is partial.
void WriteSummaryHDF5(const std::string& path,
                      const std::vector<CellRecord>& cells,
                      const CampaignConfig& cfg,
                      const std::string& campaign_yaml_path,
                      const AepCoverage& aep) {
    seastack::hydro_io::H5Writer writer(path);

    // /meta
    auto g_meta = writer.RequireGroup("/meta");
    const auto count = [&](CellStatus status) {
        return static_cast<double>(std::count_if(cells.begin(), cells.end(),
                                                 [&](const auto& c) { return c.status == status; }));
    };
    const double n_ok = count(CellStatus::kOk);
    const double n_excluded = count(CellStatus::kExcluded);
    const double n_failed = count(CellStatus::kFailed);
    g_meta.WriteAttribute("version", std::string("2"));
    g_meta.WriteAttribute("seastack_version", std::string(SEASTACK_VERSION_FULL));
    g_meta.WriteAttribute("campaign_file", campaign_yaml_path);
    g_meta.WriteAttribute("setup_file", cfg.setup_path);
    g_meta.WriteAttribute("setup_source", cfg.setup_source);
    g_meta.WriteAttribute("model_file", cfg.model_file);
    g_meta.WriteAttribute("simulation_file", cfg.simulation_file);
    g_meta.WriteAttribute("hydro_template", cfg.hydro_file);
    g_meta.WriteAttribute("seed_source", cfg.seed_source);
    g_meta.WriteAttribute("cells_total", static_cast<double>(cells.size()));
    g_meta.WriteAttribute("cells_ok", n_ok);
    g_meta.WriteAttribute("cells_excluded", n_excluded);
    g_meta.WriteAttribute("cells_failed", n_failed);
    // Every cell that was not excluded is ok.
    g_meta.WriteAttribute("matrix_complete", std::string(n_failed == 0.0 ? "true" : "false"));
    if (!aep.requested) {
        g_meta.WriteAttribute("aep_status", std::string("not_requested"));
    } else {
        g_meta.WriteAttribute("aep_status", std::string(aep.complete ? "complete" : "unavailable"));
        if (!aep.complete) g_meta.WriteAttribute("aep_reason", aep.reason);
        g_meta.WriteAttribute("aep_probability_covered", aep.probability_covered);
        g_meta.WriteAttribute("aep_probability_positive", aep.probability_positive);
    }
    g_meta.WriteAttribute("mean_absorbed_power_W_units", std::string("W"));
    g_meta.WriteAttribute("mean_absorbed_power_W_long_name",
                          std::string("time_mean_viscous_damper_power_sum_PTOs"));
    g_meta.WriteAttribute(
        "mean_absorbed_power_W_definition",
        std::string("Sum over exported PTO links (TSDA/RSDA) of time-mean viscous damper power: "
                    "c*v^2 (TSDA) and c*omega^2 (RSDA) using Chrono attachment rates; c is taken from "
                    "the link when set, else from model YAML damping_coefficient (Chrono MBS YAML often "
                    "leaves link damping zero). Excludes spring and preload mechanical power. TSDA links "
                    "using SEA-Stack PTOForceFunctor (IPTOModel) fall back to time-mean -(F*v) instead "
                    "of c*v^2; the CLI logs a one-time warning per link. Non-negative for linear damper "
                    "power when c*v^2 / c*omega^2 applies."));
    g_meta.WriteAttribute("total_absorbed_energy_J_units", std::string("J"));
    g_meta.WriteAttribute("total_absorbed_energy_J_long_name",
                          std::string("total_absorbed_energy_sum_PTOs_end_of_run"));

    const size_t n = cells.size();
    bool any_timeseries = false;
    for (size_t i = 0; i < n; ++i) {
        if (!cells[i].pto_total_time_s.empty() &&
            cells[i].pto_total_time_s.size() == cells[i].pto_total_power_W.size()) {
            any_timeseries = true;
            break;
        }
    }
    if (any_timeseries) {
        g_meta.WriteAttribute("summary_timeseries", std::string("true"));
        g_meta.WriteAttribute(
            "total_pto_power_timeseries_definition",
            std::string("Under /timeseries/cell_*: decimated time base (time_s) and sum of all exported "
                        "TSDA/RSDA absorbed_power samples (total_absorbed_power_W) per step — same "
                        "physics semantics as mean_absorbed_power_W (see mean_absorbed_power_W_definition)."));
    }

    std::array<hsize_t, 1> dims{static_cast<hsize_t>(n)};

    // Build column vectors
    std::vector<double> hs_vec(n), tp_vec(n), heading_vec(n), seed_vec(n);
    std::vector<double> status_vec(n);
    std::vector<std::string> reason_vec(n);
    std::vector<double> power_vec(n), energy_vec(n), wall_vec(n), exit_vec(n);

    for (size_t i = 0; i < n; ++i) {
        hs_vec[i]      = cells[i].hs;
        tp_vec[i]      = cells[i].tp;
        heading_vec[i] = cells[i].heading_deg;
        seed_vec[i]    = static_cast<double>(cells[i].seed);
        status_vec[i]  = static_cast<double>(static_cast<uint8_t>(cells[i].status));
        reason_vec[i]  = cells[i].skip_reason;
        power_vec[i]   = cells[i].mean_absorbed_power_W;
        energy_vec[i]  = cells[i].total_absorbed_energy_J;
        wall_vec[i]    = cells[i].wall_time_s;
        exit_vec[i]    = static_cast<double>(cells[i].exit_code);
    }

    auto g_cells = writer.RequireGroup("/cells");
    g_cells.WriteAttribute("table_role", std::string("sparse_cell_records"));
    g_cells.WriteAttribute("status_codes", std::string("0=ok 1=excluded 2=failed"));
    // Cell identity: zero-based position on each axis.
    for (int axis = 0; axis < 4; ++axis) {
        static const char* const kIndexNames[] = {"hs_index", "tp_index", "heading_index", "seed_index"};
        std::vector<double> position(n);
        for (size_t i = 0; i < n; ++i) position[i] = static_cast<double>(cells[i].index[axis]);
        g_cells.WriteDataset(kIndexNames[axis], position, dims);
    }
    g_cells.WriteDataset("hs",                      hs_vec,      dims);
    g_cells.WriteDataset("tp",                      tp_vec,      dims);
    g_cells.WriteDataset("heading_deg",             heading_vec, dims);
    g_cells.WriteDataset("seed",                    seed_vec,    dims);
    g_cells.WriteDataset("status",                  status_vec,  dims);
    g_cells.WriteStringArray("skip_reason",         reason_vec);
    g_cells.WriteDataset("mean_absorbed_power_W",   power_vec,   dims);
    g_cells.WriteDataset("total_absorbed_energy_J", energy_vec,  dims);
    g_cells.WriteDataset("wall_time_s",             wall_vec,    dims);
    g_cells.WriteDataset("exit_code",               exit_vec,    dims);

    // /axes
    auto g_axes = writer.RequireGroup("/axes");
    {
        std::array<hsize_t, 1> hs_d{static_cast<hsize_t>(cfg.hs.values.size())};
        g_axes.WriteDataset("hs", cfg.hs.values, hs_d);
    }
    {
        std::array<hsize_t, 1> tp_d{static_cast<hsize_t>(cfg.tp.values.size())};
        g_axes.WriteDataset("tp", cfg.tp.values, tp_d);
    }

    // /matrix — dense hs×tp slabs for HDFView (single heading, single seed, full grid only)
    size_t n_hs_mat = 0;
    size_t n_tp_mat = 0;
    std::vector<double> power_mat;
    std::vector<double> energy_mat;
    std::vector<double> status_mat;
    if (FillPowerMatrixBuffers(cfg, cells, n_hs_mat, n_tp_mat, power_mat, energy_mat, status_mat)) {
        auto g_matrix = writer.RequireGroup("/matrix");
        g_matrix.WriteAttribute("layout", std::string("row_major"));
        g_matrix.WriteAttribute("axis_0", std::string("hs"));
        g_matrix.WriteAttribute("axis_1", std::string("tp"));
        g_matrix.WriteAttribute("mean_absorbed_power_W_units", std::string("W"));
        g_matrix.WriteAttribute("total_absorbed_energy_J_units", std::string("J"));
        g_matrix.WriteAttribute("cell_status_codes", std::string("0=ok 1=excluded 2=failed"));
        std::array<hsize_t, 1> ax0{static_cast<hsize_t>(n_hs_mat)};
        std::array<hsize_t, 1> ax1{static_cast<hsize_t>(n_tp_mat)};
        g_matrix.WriteDataset("hs", cfg.hs.values, ax0);
        g_matrix.WriteDataset("tp", cfg.tp.values, ax1);
        std::array<hsize_t, 2> dim2{static_cast<hsize_t>(n_hs_mat), static_cast<hsize_t>(n_tp_mat)};
        g_matrix.WriteDataset("mean_absorbed_power_W", power_mat, dim2);
        g_matrix.WriteDataset("total_absorbed_energy_J", energy_mat, dim2);
        g_matrix.WriteDataset("cell_status", status_mat, dim2);
    }

    if (any_timeseries) {
        seastack::hydro_io::WriteOptions wopts;
        wopts.compression_level = 1;
        auto g_ts = writer.RequireGroup("/timeseries");
        g_ts.WriteAttribute("time_units", std::string("s"));
        g_ts.WriteAttribute("total_absorbed_power_W_units", std::string("W"));
        g_ts.WriteAttribute("cell_group_naming", std::string("cell_<index> matches row index in /cells"));
        for (size_t i = 0; i < n; ++i) {
            if (cells[i].pto_total_time_s.empty() ||
                cells[i].pto_total_time_s.size() != cells[i].pto_total_power_W.size()) {
                continue;
            }
            std::ostringstream gname;
            gname << "cell_" << std::setw(5) << std::setfill('0') << i;
            auto gc = g_ts.CreateGroup(gname.str());
            std::array<hsize_t, 1> d1{static_cast<hsize_t>(cells[i].pto_total_time_s.size())};
            gc.WriteDataset("time_s", cells[i].pto_total_time_s, d1, wopts);
            gc.WriteDataset("total_absorbed_power_W", cells[i].pto_total_power_W, d1, wopts);
            gc.WriteAttribute("hs", cells[i].hs);
            gc.WriteAttribute("tp", cells[i].tp);
            gc.WriteAttribute("heading_deg", cells[i].heading_deg);
            gc.WriteAttribute("seed", static_cast<double>(cells[i].seed));
            gc.WriteAttribute("cell_label", CellRecordLabel(cells[i]));
        }
    }

    // /aep only when the coverage is complete (/meta@aep_status says why not).
    if (aep.requested && aep.complete) {
        auto g_aep = writer.RequireGroup("/aep");
        g_aep.WriteAttribute("annual_energy_Wh", aep.annual_energy_Wh);
        g_aep.WriteAttribute("hours_per_year", 8766.0);
        g_aep.WriteAttribute("method", std::string("weighted_sum"));
        g_aep.WriteAttribute("matched_cells", static_cast<double>(aep.matched_cells));
        g_aep.WriteAttribute("total_ok_cells", static_cast<double>(aep.ok_cells));
        g_aep.WriteAttribute("probability_covered", aep.probability_covered);
    }

    // Completeness marker, last: everything above is flushed (an error throws).
    writer.Flush();
    if (std::getenv("SEASTACK_TEST_INTERRUPT_SUMMARY")) {
        // Tests only: stop as an interrupted write would, before the marker.
        std::_Exit(9);
    }
    g_meta.WriteAttribute("file_complete", std::string("true"));
    writer.Flush();
}
#endif

/// Write flat CSV summary.
bool WriteSummaryCSV(const std::string& path,
                     const std::vector<CellRecord>& cells) {
    std::ofstream out(path);
    if (!out.is_open()) {
        seastack::infra::cli::LogWarning("Could not write CSV: " + path);
        return false;
    }
    out << std::setprecision(std::numeric_limits<double>::max_digits10)
        << "hs,tp,heading_deg,seed,status,skip_reason,mean_absorbed_power_W,"
           "total_absorbed_energy_J,wall_time_s\n";
    for (const auto& c : cells) {
        out << c.hs << "," << c.tp << "," << c.heading_deg << "," << c.seed << ","
            << static_cast<int>(c.status) << "," << std::quoted(c.skip_reason, '"', '"') << ","
            << c.mean_absorbed_power_W << "," << c.total_absorbed_energy_J << ","
            << c.wall_time_s << "\n";
    }
    out.close();
    return static_cast<bool>(out);
}

}  // anonymous namespace


// ============================================================================
// RunCampaign
// ============================================================================
int RunCampaign(const std::string& campaign_yaml_path,
                bool debug_mode,
                bool profile_mode,
                bool quiet_mode) {
    namespace fs = std::filesystem;
    const bool concise_cells = !debug_mode;
    const bool subprocess_quiet = !debug_mode || quiet_mode;

    seastack::infra::cli::ShowSectionSeparator();
    seastack::infra::cli::LogInfo("[campaign] Power matrix generation starting");

    // 1. Parse campaign YAML
    CampaignConfig cfg;
    try {
        cfg = ParseCampaignYAML(campaign_yaml_path);
    } catch (const std::exception& e) {
        seastack::infra::cli::LogError(std::string("[campaign] YAML parse error: ") + e.what());
        return 1;
    }

    // 2. Resolve base-case files
    if (!ResolveCaseFiles(cfg)) {
        return 1;
    }
    seastack::infra::cli::LogInfo("[campaign] Base case: " + cfg.case_directory);
    seastack::infra::cli::LogInfo("[campaign] Setup:     " +
                                  (cfg.setup_path.empty() ? std::string("none")
                                                          : fs::path(cfg.setup_path).filename().string()) +
                                  " (" + cfg.setup_source + ")");
    seastack::infra::cli::LogInfo("[campaign] Model:     " + fs::path(cfg.model_file).filename().string());
    seastack::infra::cli::LogInfo("[campaign] Sim:       " + fs::path(cfg.simulation_file).filename().string());
    seastack::infra::cli::LogInfo("[campaign] Hydro:     " + (cfg.hydro_file.empty() ? "none" : fs::path(cfg.hydro_file).filename().string()));

    // 3. Load hydro template (needed for default heading/seed)
    YAMLHydroData hydro_template;
    std::string hydro_template_text;
    if (!cfg.hydro_file.empty()) {
        try {
            hydro_template = ReadHydroYAML(cfg.hydro_file);
            // Embedded in each cell's results: the text that was parsed here.
            std::ifstream template_file(cfg.hydro_file, std::ios::in | std::ios::binary);
            std::ostringstream template_text;
            template_text << template_file.rdbuf();
            hydro_template_text = template_text.str();
        } catch (const std::exception& e) {
            seastack::infra::cli::LogError("[campaign] Could not load " + cfg.hydro_file + ": " + e.what());
            return 1;
        }
    }

    // Every cell would otherwise simulate the same forcing under different
    // Hs and Tp labels, and the summary would describe sea states never run.
    if (const std::string reason = FixedSeaReason(cfg.hydro_file, hydro_template.waves); !reason.empty()) {
        seastack::infra::cli::LogError(
            "[campaign] The hs and tp axes cannot change the sea: " + reason +
            ". Use a template with waves.type: regular, or irregular with waves.height and "
            "waves.period and no partitions or eta_file.");
        return 1;
    }

    // Fill in default heading/seed from template if not specified in axes
    if (cfg.heading.values.empty()) {
        cfg.heading.values.push_back(hydro_template.waves.direction);
    }
    // The seed in each cell's label is the seed it simulates.
    std::string template_type = hydro_template.waves.type;
    std::transform(template_type.begin(), template_type.end(), template_type.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (!cfg.seed.values.empty()) {
        // FixedSeaReason has excluded still water, partitions and eta files, so
        // only a single irregular spectrum has random phases.
        if (template_type != "irregular") {
            seastack::infra::cli::LogError("[campaign] A seed axis needs a sea with random phases; the template's sea "
                                           "(waves.type: " + hydro_template.waves.type + ") has none");
            return 1;
        }
        for (double seed : cfg.seed.values) {
            if (!std::isfinite(seed) || std::trunc(seed) != seed || seed < 1.0 ||
                seed > std::numeric_limits<int>::max()) {
                std::ostringstream value;
                value << std::setprecision(std::numeric_limits<double>::max_digits10) << seed;
                seastack::infra::cli::LogError("[campaign] Seed axis value " + value.str() +
                                               " is not an integer from 1 to " +
                                               std::to_string(std::numeric_limits<int>::max()) +
                                               " (0 and below select the wave model's default seed)");
                return 1;
            }
        }
        cfg.seed_source = "axis";
    } else if (hydro_template.waves.seed < 0) {
        // The template sets no seed (or a negative one): campaigns have always used 1.
        cfg.seed.values.push_back(1.0);
        cfg.seed_source = "campaign default 1: the template's waves.seed is unset or negative";
    } else {
        // The seed the wave model uses for the template's value (0 or below
        // selects its default), so the label names the seed simulated.
        const int simulated = seastack::chrono::SeaStateDefinitionFromYAML(hydro_template.waves).seed;
        cfg.seed.values.push_back(static_cast<double>(simulated));
        cfg.seed_source = hydro_template.waves.seed > 0
                              ? std::string("template")
                              : "template: waves.seed " + std::to_string(hydro_template.waves.seed) +
                                    " selects the wave model's default " + std::to_string(simulated);
    }

    // Axis values are finite, and a value is not repeated on its axis.
    {
        const std::pair<const char*, const AxisSpec*> axes[] = {
            {"hs", &cfg.hs}, {"tp", &cfg.tp}, {"heading", &cfg.heading}, {"seed", &cfg.seed}};
        for (const auto& [name, axis] : axes) {
            for (size_t i = 0; i < axis->values.size(); ++i) {
                std::ostringstream value;
                value << std::setprecision(std::numeric_limits<double>::max_digits10) << axis->values[i];
                if (!std::isfinite(axis->values[i])) {
                    seastack::infra::cli::LogError(std::string("[campaign] Axis ") + name + " value " + value.str() +
                                                   " is not finite");
                    return 1;
                }
                for (size_t j = 0; j < i; ++j) {
                    if (axis->values[j] == axis->values[i]) {
                        seastack::infra::cli::LogError(std::string("[campaign] Axis ") + name + " repeats the value " +
                                                       value.str() + " (positions " + std::to_string(j) + " and " +
                                                       std::to_string(i) + ")");
                        return 1;
                    }
                }
            }
        }
    }

    // 4. Enumerate cells (Cartesian product) and apply steepness filter
    std::vector<CellRecord> cells;
    std::map<std::string, std::array<int, 4>> labels;  // directory name -> first cell with it
    for (size_t i_hs = 0; i_hs < cfg.hs.values.size(); ++i_hs) {
        const double hs = cfg.hs.values[i_hs];
        for (size_t i_tp = 0; i_tp < cfg.tp.values.size(); ++i_tp) {
            const double tp = cfg.tp.values[i_tp];
            for (size_t i_heading = 0; i_heading < cfg.heading.values.size(); ++i_heading) {
                const double heading = cfg.heading.values[i_heading];
                for (size_t i_seed = 0; i_seed < cfg.seed.values.size(); ++i_seed) {
                    const double seed_d = cfg.seed.values[i_seed];
                    CellRecord cell;
                    cell.index = {static_cast<int>(i_hs), static_cast<int>(i_tp), static_cast<int>(i_heading),
                                  static_cast<int>(i_seed)};
                    cell.hs          = hs;
                    cell.tp          = tp;
                    cell.heading_deg = heading;
                    if (std::trunc(seed_d) != seed_d || seed_d < std::numeric_limits<int>::min() ||
                        seed_d > std::numeric_limits<int>::max()) {
                        seastack::infra::cli::LogError("[campaign] Seeds must be integers");
                        return 1;
                    }
                    cell.seed = static_cast<int>(seed_d);
                    // Distinct values that print alike would share a directory: stop before any cell runs.
                    const auto [named, inserted] = labels.emplace(CellRecordLabel(cell), cell.index);
                    if (!inserted) {
                        const std::vector<int> first(named->second.begin(), named->second.end());
                        seastack::infra::cli::LogError(
                            "[campaign] Cells " + CellIndexText(first) + " and " + CellIndexText(CellIndexVector(cell)) +
                            " would share the directory name " + CellRecordLabel(cell) +
                            "; give axis values that differ within six significant digits");
                        return 1;
                    }

                    if (cfg.filters_enabled) {
                        double steepness = WaveSteepness(hs, tp);
                        if (steepness > cfg.steepness_max) {
                            cell.status = CellStatus::kExcluded;
                            std::ostringstream reason;
                            reason << std::fixed << std::setprecision(4)
                                   << "steepness " << steepness << " > " << cfg.steepness_max;
                            cell.skip_reason = reason.str();
                        }
                    }
                    cells.push_back(cell);
                }
            }
        }
    }

    int n_total   = static_cast<int>(cells.size());
    int n_skipped = static_cast<int>(std::count_if(cells.begin(), cells.end(),
        [](const CellRecord& c){ return c.status == CellStatus::kExcluded; }));
    int n_runnable = n_total - n_skipped;

    seastack::infra::cli::LogInfo("[campaign] Cells: " + std::to_string(n_total) +
        " total, " + std::to_string(n_runnable) + " runnable, " +
        std::to_string(n_skipped) + " filtered");

    // 5. Create output directory
    std::error_code ec;
    fs::create_directories(cfg.output_directory, ec);
    CampaignOutputLock lock(cfg.output_directory);
    if (ec || !lock.acquired()) {
        seastack::infra::cli::LogError("[campaign] Cannot reserve output directory for writing: " + cfg.output_directory);
        return 1;
    }
    // A summary from an earlier campaign in this directory would describe
    // other results; it is removed before any cell runs.
    for (const char* name : {"power_matrix_summary.h5", "power_matrix_summary.csv",
                             "power_matrix_summary.csv.partial"}) {
        const fs::path stale = fs::path(cfg.output_directory) / name;
        if (fs::exists(stale)) {
            fs::remove(stale, ec);
            if (ec) {
                seastack::infra::cli::LogError("[campaign] Cannot remove the earlier summary " + stale.string());
                return 1;
            }
            seastack::infra::cli::LogInfo("[campaign] Removed the earlier summary " + stale.filename().string());
        }
    }
    // Likewise each of this campaign's cell directories: a cell that now fails
    // or is excluded must not keep results from an earlier run.
    int removed_cells = 0;
    for (const auto& cell : cells) {
        const fs::path directory = fs::path(cfg.output_directory) / CellRecordLabel(cell);
        if (!fs::exists(directory)) continue;
        fs::remove_all(directory, ec);
        if (ec) {
            seastack::infra::cli::LogError("[campaign] Cannot remove the earlier cell directory " + directory.string());
            return 1;
        }
        ++removed_cells;
    }
    if (removed_cells > 0) {
        seastack::infra::cli::LogInfo("[campaign] Removed " + std::to_string(removed_cells) +
                                      " earlier directories of this campaign's cells");
    }
    {
        fs::path out_abs = fs::absolute(cfg.output_directory);
        seastack::infra::cli::LogInfo("[campaign] Output directory (absolute): " + out_abs.string());
#ifdef SEASTACK_HAVE_HYDRO_IO
        seastack::infra::cli::LogInfo("[campaign] Summary HDF5 will be written to: " +
                                      (out_abs / "power_matrix_summary.h5").string());
#endif
        if (cfg.csv_output) {
            seastack::infra::cli::LogInfo("[campaign] Summary CSV will be written to: " +
                                          (out_abs / "power_matrix_summary.csv").string());
        }
    }

    auto make_config = [&](const CellRecord& cell) {
        SingleRunConfig run;
        run.model_file = cfg.model_file;
        run.simulation_file = cfg.simulation_file;
        run.setup_file = cfg.setup_path;  // embedded in each cell's results, as for a single run
        run.cell_index = CellIndexVector(cell);
        run.hydro_yaml_path = cfg.hydro_file;
        run.hydro_yaml_text = hydro_template_text;
        run.hydro_source = cfg.hydro_file;
        run.debug_mode = debug_mode;
        run.profile_mode = profile_mode;
        run.cell_label = CellRecordLabel(cell);
        run.concise_cli = concise_cells;
        run.capture_pto_total_timeseries = cfg.summary_timeseries;
        run.has_external_pto = cfg.has_external_pto;
        run.external_pto = cfg.external_pto;
        run.external_ptos = cfg.external_ptos;
        run.controller_file = cfg.controller_file;
        run.ropes_file = cfg.ropes_file;
        const auto directory = fs::path(cfg.output_directory) / run.cell_label;
        fs::create_directories(directory);
        run.diagnostics_output_directory = directory.string();
        if (cfg.per_cell_h5) run.output_directory = directory.string();
        return run;
    };

    // Serial and parallel results pass this one check of the cell's identity.
    auto ApplyResult = [](CellRecord& cell, const SingleRunResult& result) {
        cell.exit_code   = result.exit_code;
        cell.wall_time_s = result.wall_time_s;
        cell.pto_total_time_s.clear();
        cell.pto_total_power_W.clear();
        const bool same_cell = result.cell_index == CellIndexVector(cell);
        if (result.exit_code == 0 && !result.diverged && !same_cell) {
            cell.status = CellStatus::kFailed;
            cell.skip_reason = "result is for cell " + CellIndexText(result.cell_index) + ", not " +
                               CellIndexText(CellIndexVector(cell));
        } else if (result.exit_code == 0 && !result.diverged) {
            cell.status = CellStatus::kOk;
            cell.mean_absorbed_power_W   = result.total_mean_power_W;
            cell.total_absorbed_energy_J = result.total_energy_J;
            cell.pto_total_time_s        = result.pto_total_time_s;
            cell.pto_total_power_W       = result.pto_total_power_W;
        } else {
            cell.status = CellStatus::kFailed;
            cell.skip_reason = result.error_message.empty()
                ? (result.diverged ? "diverged" : "unknown failure")
                : result.error_message;
        }
    };

    // 6. Execute cells
    fs::path exe_path;
    if (cfg.max_workers > 1) {
        const auto dir = seastack::infra::GetExecutableDirectory();
#ifdef _WIN32
        if (!dir.empty()) exe_path = fs::path(dir) / "run_seastack.exe";
#else
        if (!dir.empty()) exe_path = fs::path(dir) / "run_seastack";
#endif
        if (!fs::is_regular_file(exe_path)) {
            seastack::infra::cli::LogWarning("[campaign] Cannot locate run_seastack; using serial execution.");
            exe_path.clear();
        }
    }
    if (exe_path.empty()) {
        // ---- Serial (in-process) execution ----
        int run_index = 0;
        for (auto& cell : cells) {
            if (cell.status == CellStatus::kExcluded) continue;

            run_index++;
            std::string label = CellRecordLabel(cell);

            if (debug_mode) {
                seastack::infra::cli::ShowSectionSeparator();
            }
            seastack::infra::cli::LogInfo("[campaign] Cell " + std::to_string(run_index) +
                "/" + std::to_string(n_runnable) + ": " + label);

            YAMLHydroData cell_hydro = hydro_template;
            cell_hydro.waves.height    = cell.hs;
            cell_hydro.waves.period    = cell.tp;
            cell_hydro.waves.direction = cell.heading_deg;
            cell_hydro.waves.seed      = cell.seed;

            SingleRunResult result;
            try {
                auto run_cfg = make_config(cell);
                if (!cfg.hydro_file.empty()) run_cfg.hydro_source = std::move(cell_hydro);
                result = RunSingleCase(run_cfg);
            } catch (const std::exception& error) {
                result.error_message = error.what();
            }
            ApplyResult(cell, result);

            seastack::infra::cli::LogInfo("[campaign] Cell " + label +
                " -> " + (cell.status == CellStatus::kOk ? "OK" : "FAILED") +
                " (wall=" + seastack::infra::FormatNumber(cell.wall_time_s, 1) + "s" +
                ", P=" + seastack::infra::FormatNumber(cell.mean_absorbed_power_W, 1) + " W)");
        }
    } else {
        // ---- Parallel (subprocess) execution [EXPERIMENTAL] ----
        seastack::infra::cli::LogWarning(
            "[campaign] Parallel execution is experimental. "
            "Set execution.max_workers: 1 (or omit it) for stable serial mode.");
        seastack::infra::cli::LogInfo("[campaign] Parallel mode: max_workers=" +
            std::to_string(cfg.max_workers));

        // Prepare cell configs as YAML files in a temp subdirectory
        const fs::path parent = fs::path(cfg.output_directory) / ".cells";
        fs::create_directories(parent);
        fs::path cells_dir;
        for (size_t attempt = 0; ; ++attempt) {
            cells_dir = parent / ("attempt_" + std::to_string(attempt));
            if (fs::create_directory(cells_dir)) break;
        }

        // Build list of runnable cell indices
        std::vector<size_t> runnable_indices;
        for (size_t i = 0; i < cells.size(); ++i) {
            if (cells[i].status != CellStatus::kExcluded) {
                runnable_indices.push_back(i);
            }
        }

        // A result belongs to this attempt and this cell, even after an interrupted run.
        auto RunSubprocess = [&](size_t idx) -> SingleRunResult {
            try {
                const auto& cell = cells[idx];
                const auto path = (cells_dir / ("cell_" + std::to_string(idx) + ".yaml")).string();
                WriteCellConfigYAML(path, make_config(cell), cell.hs, cell.tp, cell.heading_deg, cell.seed);
                const int code = RunCellProcess(exe_path, path, subprocess_quiet, debug_mode);
                // Identity is checked by position in ApplyResult, not by label.
                auto result = ReadCellResultYAML(path + ".result.yaml");
                if (code != result.exit_code) throw std::runtime_error("Child exit and result code disagree");
                const bool missing_capture = cfg.summary_timeseries && (result.pto_total_time_s.empty() ||
                    result.pto_total_time_s.size() != result.pto_total_power_W.size());
                if (code == 0 && (!std::isfinite(result.total_mean_power_W) ||
                                  !std::isfinite(result.total_energy_J) || missing_capture)) {
                    throw std::runtime_error("Incomplete campaign result for " + CellRecordLabel(cell));
                }
                return result;
            } catch (const std::exception& error) {
                SingleRunResult failed;
                failed.error_message = error.what();
                return failed;
            }
        };

        // Process in batches of max_workers
        size_t cursor = 0;
        int completed = 0;
        while (cursor < runnable_indices.size()) {
            size_t batch_size = std::min(
                static_cast<size_t>(cfg.max_workers),
                runnable_indices.size() - cursor);

            std::vector<std::future<SingleRunResult>> futures;
            futures.reserve(batch_size);

            for (size_t b = 0; b < batch_size; ++b) {
                size_t idx = runnable_indices[cursor + b];
                futures.push_back(std::async(std::launch::async, RunSubprocess, idx));
            }

            for (size_t b = 0; b < batch_size; ++b) {
                size_t idx = runnable_indices[cursor + b];
                SingleRunResult result = futures[b].get();
                ApplyResult(cells[idx], result);
                completed++;

                std::string label = CellRecordLabel(cells[idx]);
                seastack::infra::cli::LogInfo("[campaign] [" + std::to_string(completed) +
                    "/" + std::to_string(n_runnable) + "] " + label +
                    " -> " + (cells[idx].status == CellStatus::kOk ? "OK" : "FAILED") +
                    " (wall=" + seastack::infra::FormatNumber(cells[idx].wall_time_s, 1) + "s)");
            }

            cursor += batch_size;
        }

        // Clean up temp cell configs
        fs::remove_all(cells_dir, ec);

    }

    // 7. Compute AEP if scatter data present: only when every scatter row with
    // positive probability is matched by exactly one ok cell.
    AepCoverage aep;
    aep.requested = !cfg.scatter_file.empty();
    aep.ok_cells = static_cast<int>(std::count_if(cells.begin(), cells.end(),
        [](const CellRecord& c) { return c.status == CellStatus::kOk; }));
    if (aep.requested && !fs::exists(cfg.scatter_file)) {
        aep.reason = "scatter file not found: " + cfg.scatter_file;
        seastack::infra::cli::LogWarning("[campaign] Scatter file not found: " + cfg.scatter_file);
    } else if (aep.requested) {
        auto scatter_entries = LoadScatterCSV(cfg.scatter_file,
                                              cfg.scatter_hs_column,
                                              cfg.scatter_tp_column,
                                              cfg.scatter_weight_column);
        if (scatter_entries.empty()) {
            aep.reason = "scatter file could not be parsed: " + cfg.scatter_file;
            seastack::infra::cli::LogWarning("[campaign] Scatter file could not be parsed: " + cfg.scatter_file);
        } else {
            constexpr double hours_per_year = 8766.0;
            std::set<const ScatterEntry*> used;
            bool ambiguous = false;
            std::vector<std::string> not_ok;     // positive rows whose cell is not ok
            std::vector<std::string> repeated;   // positive rows matched by several ok cells
            double aep_wh = 0.0;
            for (const auto& cell : cells) {
                const auto* row = FindScatterEntry(scatter_entries, cell.hs, cell.tp, ambiguous);
                if (!row || row->weight == 0.0) continue;
                if (cell.status != CellStatus::kOk) {
                    not_ok.push_back(CellRecordLabel(cell) +
                                     (cell.status == CellStatus::kExcluded ? " (excluded)" : " (failed)"));
                    continue;
                }
                if (!used.insert(row).second) {
                    repeated.push_back(CellRecordLabel(cell));
                    continue;
                }
                aep_wh += cell.mean_absorbed_power_W * row->weight * hours_per_year;
                aep.probability_covered += row->weight;
                aep.matched_cells++;
            }
            int unmatched = 0;
            for (const auto& row : scatter_entries) {
                if (row.weight > 0.0) {
                    aep.probability_positive += row.weight;
                    if (used.count(&row) == 0) ++unmatched;
                }
            }
            if (aep.matched_cells == 0) {
                seastack::infra::cli::LogError(
                    "[campaign] AEP: no scatter entries matched any OK cells — "
                    "check that scatter CSV (Hs, Tp) values align with the campaign axes.");
            }
            auto first = [](const std::vector<std::string>& list) {
                return list.front() + (list.size() > 1 ? " and " + std::to_string(list.size() - 1) + " more" : "");
            };
            if (!not_ok.empty()) {
                aep.reason = "positive-probability scatter rows match cells that are not ok: " + first(not_ok);
            } else if (!repeated.empty() || ambiguous) {
                aep.reason = repeated.empty() ? std::string("a cell is equidistant from two scatter rows")
                                              : "a positive-probability scatter row matches several ok cells: " +
                                                    first(repeated);
            } else if (aep.probability_positive == 0.0) {
                aep.reason = "the scatter table has no row with positive probability";
            } else if (used.empty() || unmatched > 0) {
                aep.reason = std::to_string(unmatched) + " positive-probability scatter row(s) match no cell";
            } else if (!std::isfinite(aep_wh)) {
                aep.reason = "the weighted sum is not finite";
            }
            aep.complete = aep.reason.empty();
            if (aep.complete) {
                aep.annual_energy_Wh = aep_wh;
                seastack::infra::cli::LogInfo("[campaign] AEP = " +
                seastack::infra::FormatNumber(aep_wh / 1000.0, 1) + " kWh/year" +
                " (" + std::to_string(aep.matched_cells) + "/" +
                std::to_string(aep.ok_cells) + " cells matched)");
            } else {
                seastack::infra::cli::LogWarning("[campaign] AEP unavailable: " + aep.reason);
            }
        }
    }

    // 8. Write summary outputs
    seastack::infra::cli::ShowSectionSeparator();

    bool summary_ok = true;
#ifdef SEASTACK_HAVE_HYDRO_IO
    std::string h5_path = (fs::path(cfg.output_directory) / "power_matrix_summary.h5").string();
    try {
        // /meta@file_complete is written last; any earlier summary was removed
        // before the cells ran, so a file without the marker is this
        // campaign's partial write.
        WriteSummaryHDF5(h5_path, cells, cfg, campaign_yaml_path, aep);
        seastack::infra::cli::LogSuccess("[campaign] Summary HDF5: " + h5_path);
    } catch (const H5::Exception& e) {
        summary_ok = false;
        seastack::infra::cli::LogError(
            std::string("[campaign] Failed to write summary HDF5 (HDF5): ") + e.getFuncName() + " — " +
            e.getDetailMsg());
    } catch (const std::exception& e) {
        summary_ok = false;
        seastack::infra::cli::LogError("[campaign] Failed to write summary HDF5: " + std::string(e.what()));
    } catch (...) {
        summary_ok = false;
        seastack::infra::cli::LogError(
            "[campaign] Failed to write summary HDF5: unexpected exception (possible HDF5 cross-library issue).");
    }
#else
    seastack::infra::cli::LogWarning("[campaign] HDF5 support not available — summary file not written.");
#endif

    if (cfg.csv_output) {
        std::string csv_path = (fs::path(cfg.output_directory) / "power_matrix_summary.csv").string();
        std::error_code rename_error;
        if (WriteSummaryCSV(csv_path + ".partial", cells) &&
            (fs::rename(csv_path + ".partial", csv_path, rename_error), !rename_error)) {
            seastack::infra::cli::LogSuccess("[campaign] Summary CSV:  " + csv_path);
        } else {
            summary_ok = false;
            seastack::infra::cli::LogError("[campaign] Incomplete summary CSV: " + csv_path);
        }
    }

    // 9. Final summary
    int n_ok     = static_cast<int>(std::count_if(cells.begin(), cells.end(),
        [](const CellRecord& c){ return c.status == CellStatus::kOk; }));
    int n_failed = static_cast<int>(std::count_if(cells.begin(), cells.end(),
        [](const CellRecord& c){ return c.status == CellStatus::kFailed; }));

    std::vector<std::string> summary_lines;
    summary_lines.push_back(seastack::infra::cli::CreateAlignedLine("📊", "Total cells", std::to_string(n_total)));
    summary_lines.push_back(seastack::infra::cli::CreateAlignedLine("✅", "Completed", std::to_string(n_ok)));
    summary_lines.push_back(seastack::infra::cli::CreateAlignedLine("⏭️", "Filtered", std::to_string(n_skipped)));
    if (n_failed > 0) {
        summary_lines.push_back(seastack::infra::cli::CreateAlignedLine("❌", "Failed", std::to_string(n_failed)));
    }
    if (aep.complete && aep.annual_energy_Wh > 0.0) {
        summary_lines.push_back(seastack::infra::cli::CreateAlignedLine("⚡", "AEP", seastack::infra::FormatNumber(aep.annual_energy_Wh / 1000.0, 1) + " kWh/year"));
    }
    seastack::infra::cli::ShowSectionBox("Power Matrix Results", summary_lines);

    return (n_failed > 0 || !summary_ok) ? 3 : 0;
}

}  // namespace seastack::app
