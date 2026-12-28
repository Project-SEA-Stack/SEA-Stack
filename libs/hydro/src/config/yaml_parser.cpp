/*********************************************************************
 * @file  yaml_parser.cpp
 *
 * @brief Implementation of YAML parser for hydro.yaml files.
 *********************************************************************/

#include <seastack/hydro/config/yaml_parser.h>
#include <seastack/infra/logging.h>
#include <array>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <filesystem>
#include <algorithm>
#include <vector>

namespace {

/// DOF order of per-body 6-vectors (damping coefficients) in hydro YAML.
constexpr const char* kSixDofOrder = "[surge, sway, heave, roll, pitch, yaw]";

std::string Trim(const std::string& s) {
    const size_t first = s.find_first_not_of(" \t");
    if (first == std::string::npos) {
        return "";
    }
    const size_t last = s.find_last_not_of(" \t");
    return s.substr(first, last - first + 1);
}

std::string StripMatchingQuotes(const std::string& s) {
    if (s.size() >= 2 && ((s.front() == '"' && s.back() == '"') ||
                          (s.front() == '\'' && s.back() == '\''))) {
        return s.substr(1, s.size() - 2);
    }
    return s;
}

/**
 * @brief The numeric rule of the hydro reader: one complete, finite number.
 *
 * Every numeric value read from a hydro file goes through this function. A real
 * value is a YAML 1.2 core-schema decimal: an optional sign, digits with an
 * optional fraction, and an optional exponent ("2", "-0.5", ".5", "8.", "1e-3").
 * With `integer`, only an optional sign and digits, within the range of int.
 * Anything else is rejected, including "2,5", "8 s", hexadecimal, "inf", "nan"
 * and ".inf", so no setting can silently become a partial, default or
 * non-finite value.
 *
 * @param token   Text to read, already trimmed
 * @param integer Accept integers only
 * @param value   Set to the number on success
 * @return false if `token` is not such a number
 */
bool ParseNumberToken(const std::string& token, bool integer, double& value) {
    const size_t n = token.size();
    size_t i = 0;
    auto digits = [&]() {
        const size_t start = i;
        while (i < n && token[i] >= '0' && token[i] <= '9') ++i;
        return i - start;
    };
    if (i < n && (token[i] == '+' || token[i] == '-')) ++i;
    const size_t whole = digits();
    size_t fraction = 0;
    if (!integer && i < n && token[i] == '.') {
        ++i;
        fraction = digits();
    }
    if (whole + fraction == 0) return false;
    if (!integer && i < n && (token[i] == 'e' || token[i] == 'E')) {
        ++i;
        if (i < n && (token[i] == '+' || token[i] == '-')) ++i;
        if (digits() == 0) return false;
    }
    if (i != n) return false;
    char* end = nullptr;
    value = std::strtod(token.c_str(), &end);
    if (end != token.c_str() + n || !std::isfinite(value)) return false;  // overflow gives HUGE_VAL
    if (value == 0.0) {
        // Underflow: a nonzero mantissa (e.g. "1e-400") must not become 0.
        const size_t mantissa_end = token.find_first_of("eE");
        if (token.substr(0, mantissa_end).find_first_of("123456789") != std::string::npos) return false;
    }
    if (integer && (value < std::numeric_limits<int>::min() || value > std::numeric_limits<int>::max())) {
        return false;
    }
    return true;
}

/// "<file>:<line>: " prefix for error and warning messages.
std::string Location(const std::string& file, int line) {
    return file + ":" + std::to_string(line) + ": ";
}

// Keys accepted at each place in a hydro file, for error messages. The parser
// below is the authority; keep these lists in step with it.
constexpr const char* kHydroKeys =
    "bodies, waves, excitation, radiation, moordyn, divergence, current, radiation_method, nonlinear_hydrostatics";
constexpr const char* kExcitationKeys = "truncation_time, method";
constexpr const char* kRadiationKeys =
    "method, truncation_time, frequency_tolerance, smoothing, taper, diagnostics, state_space";
constexpr const char* kSmoothingKeys = "type, window_length";
constexpr const char* kTaperKeys = "enabled, start_percent, end_percent, final_amplitude";
constexpr const char* kDiagnosticsKeys = "export_csv, output_kernel_fit";
constexpr const char* kStateSpaceKeys = "max_order, r2_threshold, max_hankel_size, r2_num_samples";
constexpr const char* kBodyKeys =
    "name, h5_file, mesh_file, wetted_surface, wave_pressure, hydrostatics, include_excitation, "
    "include_radiation, linear_damping, quadratic_damping";
constexpr const char* kHydrostaticsKeys = "model, mesh_file";
constexpr const char* kWavesKeys =
    "type, height (h), amplitude (a), period (t, tp, p), direction, phase, spectrum, gamma, seed, depth, "
    "eta_file (eta_file_path), method, ramp_type, ramp_duration, frequency_min, frequency_max, nfrequencies, "
    "spreading, discretization, partitions";
constexpr const char* kPeriodKeys = "values, linspace, range";
/// Largest number of wave periods a `linspace` or `range` may generate (each
/// period is a separate regular-wave condition).
constexpr std::size_t kMaxPeriodValues = 100000;
constexpr const char* kLinspaceKeys = "start, stop, num";
constexpr const char* kRangeKeys = "start, stop, step, inclusive";
constexpr const char* kSpreadingKeys = "type, s";
constexpr const char* kDiscretizationKeys = "n_omega, n_theta";
constexpr const char* kPartitionKeys = "spectrum, hs, tp, gamma, direction, spreading";
constexpr const char* kMoorDynKeys =
    "enabled, input_file, bodies, visualization_line_radius, visualization_endpoint_radius, "
    "visualization_node_marker_radius";
constexpr const char* kDivergenceKeys =
    "enabled, max_roll_pitch, max_position, max_velocity, max_angular_velocity, max_force";
constexpr const char* kCurrentKeys = "speed, direction, ramp_duration, bodies";
constexpr const char* kCurrentBodyKeys = "name, cd, area, speed";

/**
 * @brief Throw for a key that the hydro parser does not read.
 *
 * Every key under hydrodynamics: is either read or rejected: a misspelt key
 * would otherwise leave a default in place (for example still water for a
 * misspelt waves: section) without any message.
 *
 * @param what  The key and its place, e.g. "'hydrodynamics.waves.directon'"
 * @param valid Keys accepted at that place
 */
[[noreturn]] void ThrowUnknownKey(const std::string& file, int line, const std::string& what,
                                  const std::string& valid) {
    throw std::runtime_error(Location(file, line) + "unknown key " + what + ". Valid keys here: " + valid +
                             ". Check the spelling and the indentation (2 spaces per level).");
}

/// True for a YAML block-sequence item line ("- value" or a bare "-").
bool IsSequenceItem(const std::string& trimmed) {
    return trimmed == "-" ||
           (trimmed.size() >= 2 && trimmed[0] == '-' && (trimmed[1] == ' ' || trimmed[1] == '\t'));
}

/// Value of a block-sequence item line: the text after "-", without an
/// inline comment, surrounding whitespace or matching quotes.
std::string SequenceItemValue(const std::string& trimmed) {
    std::string v = trimmed.substr(1);
    const size_t hash_pos = v.find('#');
    if (hash_pos != std::string::npos) {
        v = v.substr(0, hash_pos);
    }
    return StripMatchingQuotes(Trim(v));
}

/**
 * @brief Parse a finite double; throw if the whole token is not one (ParseNumberToken).
 *
 * @param token Text to parse (surrounding whitespace and quotes allowed)
 * @param what  Message prefix naming the entry, e.g. "file:12: body 'b': linear_damping entry 3"
 */
double ParseStrictDouble(const std::string& token, const std::string& what) {
    const std::string t = StripMatchingQuotes(Trim(token));
    if (t.empty()) {
        throw std::runtime_error(what + " is empty");
    }
    double v = 0.0;
    if (!ParseNumberToken(t, false, v)) {
        throw std::runtime_error(what + " (\"" + t + "\") is not a finite number");
    }
    return v;
}

/**
 * @brief Split an inline flow list "[a, b, c]" into trimmed items.
 *
 * Throws if the value is not a single-line inline list. An empty entry
 * (e.g. "[1, , 3]" or a trailing comma) is kept as "" so the caller reports it.
 *
 * @param context Message prefix, e.g. "file:12: body 'b': linear_damping"
 */
std::vector<std::string> SplitInlineList(const std::string& value, const std::string& context) {
    const size_t lb = value.find('[');
    if (lb == std::string::npos || !Trim(value.substr(0, lb)).empty()) {
        throw std::runtime_error(context + " must be an inline list [a, b, ...] or a block list of '- value' "
                                 "items on the following lines; got \"" + value + "\"");
    }
    const size_t rb = value.find(']', lb);
    if (rb == std::string::npos) {
        throw std::runtime_error(context + " has an unterminated inline list (missing ']'); multi-line [...] "
                                 "lists are not supported, use a block list of '- value' items instead");
    }
    if (!Trim(value.substr(rb + 1)).empty()) {
        throw std::runtime_error(context + " has unexpected text after ']': \"" + value + "\"");
    }
    const std::string inner = Trim(value.substr(lb + 1, rb - lb - 1));
    std::vector<std::string> items;
    if (inner.empty()) {
        return items;
    }
    std::stringstream ss(inner);
    std::string token;
    while (std::getline(ss, token, ',')) {
        items.push_back(Trim(token));
    }
    if (inner.back() == ',') {
        items.emplace_back();
    }
    return items;
}

/**
 * @brief Convert exactly six list items to a per-DOF vector [surge, sway, heave, roll, pitch, yaw].
 *
 * @param item_lines Line number of each item (block form); empty for inline lists
 * @param key_line   Line number of the key
 * @param context    Message context without location, e.g. "body 'b': linear_damping"
 */
std::array<double, 6> ParseSixVector(const std::vector<std::string>& items,
                                     const std::vector<int>& item_lines,
                                     const std::string& file,
                                     int key_line,
                                     const std::string& context) {
    if (items.size() != 6) {
        throw std::runtime_error(Location(file, key_line) + context + " has " + std::to_string(items.size()) +
                                 " values; expected 6 " + kSixDofOrder);
    }
    std::array<double, 6> out{};
    for (size_t i = 0; i < 6; ++i) {
        const int line = item_lines.empty() ? key_line : item_lines[i];
        out[i] = ParseStrictDouble(items[i], Location(file, line) + context + " entry " + std::to_string(i + 1));
    }
    return out;
}

/// Required keys and value ranges of hydrodynamics.current (numbers are
/// checked again when the force component is built).
void ValidateCurrentSettings(const seastack::hydro::CurrentSettings& current, const std::string& file) {
    const std::string where = file + ": current: ";
    const bool every_body_has_speed =
        !current.bodies.empty() &&
        std::all_of(current.bodies.begin(), current.bodies.end(),
                    [](const seastack::hydro::CurrentBodySettings& b) { return b.speed >= 0.0; });
    if (!current.has_direction || !(current.has_speed || every_body_has_speed)) {
        throw std::runtime_error(where + "direction and a speed are required: give current.speed, or speed for "
                                 "every body (direction is where the current flows TOWARD, counter-clockwise "
                                 "from +x, as for waves.direction)");
    }
    if (current.speed < 0.0) {
        throw std::runtime_error(where + "speed must be >= 0; reverse the flow with direction");
    }
    if (current.ramp_duration < 0.0) {
        throw std::runtime_error(where + "ramp_duration must be >= 0");
    }
    if (current.bodies.empty()) {
        throw std::runtime_error(where + "bodies must list at least one body ('- name: <body>' with cd and area)");
    }
    for (size_t i = 0; i < current.bodies.size(); ++i) {
        const auto& body = current.bodies[i];
        const std::string which = where + "body '" + body.name + "': ";
        if (body.cd < 0.0) {
            throw std::runtime_error(which + "cd is required and must be >= 0");
        }
        if (body.area <= 0.0) {
            throw std::runtime_error(which + "area is required and must be > 0");
        }
        for (size_t j = 0; j < i; ++j) {
            if (current.bodies[j].name == body.name) {
                throw std::runtime_error(which + "is listed more than once");
            }
        }
    }
}

/**
 * @brief Get the indentation level of a line.
 * 
 * @param line The line to check
 * @return Number of spaces at the beginning of the line
 */
int GetIndentation(const std::string& line) {
    int indent = 0;
    for (char c : line) {
        if (c == ' ' || c == '\t') {
            indent++;
        } else {
            break;
        }
    }
    return indent;
}

/**
 * @brief Simple YAML line parser for key-value pairs.
 * 
 * @param line The line to parse
 * @param key Output key
 * @param value Output value
 * @return true if successfully parsed, false otherwise
 */
bool ParseYAMLLine(const std::string& line, std::string& key, std::string& value) {
    // Remove leading/trailing whitespace
    std::string trimmed = line;
    trimmed.erase(0, trimmed.find_first_not_of(" \t"));
    trimmed.erase(trimmed.find_last_not_of(" \t") + 1);
    // Strip trailing carriage return if present (Windows CRLF)
    if (!trimmed.empty() && trimmed.back() == '\r') {
        trimmed.pop_back();
    }
    
    // Skip empty lines and comments
    if (trimmed.empty() || trimmed[0] == '#') {
        return false;
    }
    
    // Find the colon separator
    size_t colon_pos = trimmed.find(':');
    if (colon_pos == std::string::npos) {
        return false;
    }
    
    // Extract key and value
    key = trimmed.substr(0, colon_pos);
    value = trimmed.substr(colon_pos + 1);
    
    // Remove inline comments (anything after '#')
    size_t hash_pos = std::string::npos;
    // simple heuristic: treat first '#' as comment start
    hash_pos = value.find('#');
    if (hash_pos != std::string::npos) {
        value = value.substr(0, hash_pos);
    }

    // Trim whitespace
    key.erase(0, key.find_first_not_of(" \t"));
    key.erase(key.find_last_not_of(" \t") + 1);
    value.erase(0, value.find_first_not_of(" \t"));
    value.erase(value.find_last_not_of(" \t") + 1);
    if (!value.empty() && value.back() == '\r') {
        value.pop_back();
    }
    
    // Remove quotes if present
    if (value.length() >= 2 && value[0] == '"' && value[value.length()-1] == '"') {
        value = value.substr(1, value.length() - 2);
    }
    
    return true;
}

/// Parse true/false (also yes/no, 1/0); throw naming `what` for anything else.
bool ParseStrictBool(const std::string& token, const std::string& what) {
    std::string lower = StripMatchingQuotes(Trim(token));
    std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
    if (lower == "true" || lower == "yes" || lower == "1") return true;
    if (lower == "false" || lower == "no" || lower == "0") return false;
    throw std::runtime_error(what + " must be true or false; got \"" + token + "\"");
}

/**
 * @brief Resolve a relative path based on the YAML file's location.
 * 
 * @param path The path to resolve (can be relative or absolute)
 * @param yaml_file_path The path to the YAML file
 * @return Resolved absolute path
 */
std::string ResolvePath(const std::string& path, const std::string& yaml_file_path) {
    std::filesystem::path file_path(path);
    
    if (file_path.is_absolute()) {
        return path;
    }
    
    std::filesystem::path yaml_path(yaml_file_path);
    std::filesystem::path yaml_dir = yaml_path.parent_path();
    std::filesystem::path resolved_path = yaml_dir / file_path;
    
    try {
        return std::filesystem::weakly_canonical(resolved_path).string();
    } catch (const std::exception&) {
        return resolved_path.string();
    }
}

} // anonymous namespace

namespace seastack::hydro {

namespace {

/// The MoorDyn input rule, used by ReadHydroYAML (which adds the line of
/// `enabled`) and ValidateHydroConfig: a requested mooring needs its MoorDyn
/// input, and an empty input_file names the hydro file's directory, not a file.
/// Returns the problem, or an empty string.
std::string MoorDynInputProblem(const YAMLHydroData& data) {
    if (!data.moordyn_enabled ||
        (!data.moordyn_input_file.empty() && !std::filesystem::is_directory(data.moordyn_input_file))) {
        return {};
    }
    return "hydrodynamics.moordyn.enabled is true but moordyn.input_file names no file (" +
           (data.moordyn_input_file.empty() ? std::string("not set") : "'" + data.moordyn_input_file + "'") + ")";
}

}  // namespace

YAMLHydroData ReadHydroYAML(const std::string& hydro_file_path) {
    YAMLHydroData data;
    
    std::ifstream file(hydro_file_path);
    if (!file.is_open()) {
        throw std::runtime_error("Could not open hydro file: " + hydro_file_path);
    }
    
    std::string line;
    bool in_hydrodynamics = false;
    bool hydrodynamics_found = false;
    bool in_bodies = false;
    bool in_waves = false;
    bool in_excitation = false;             // excitation: section
    bool in_radiation = false;              // radiation: section
    bool in_radiation_state_space = false;  // radiation.state_space: subsection
    bool in_radiation_smoothing = false;    // radiation.smoothing: subsection
    bool in_radiation_taper = false;        // radiation.taper: subsection
    bool in_radiation_diagnostics = false;  // radiation.diagnostics: subsection
    bool in_body = false;
    bool in_body_hydrostatics = false;
    bool body_had_hydrostatics_block = false;
    bool in_moordyn = false;
    bool in_divergence = false;             // divergence: section
    bool in_current = false;                // current: section
    bool in_current_bodies = false;         // current.bodies: list
    HydroBody current_body;
    int line_number = 0;

    // Track which bodies had an explicit hydrostatics: block for legacy compat
    std::vector<bool> explicit_hydrostatics_flags;
    // Per-body wetted_surface value ("" if unset) and whether wave_pressure was
    // set, indexed like data.bodies. The current body is pushed next, at index
    // data.bodies.size().
    std::vector<std::string> wetted_surface_values;
    std::vector<bool> wave_pressure_flags;
    
    bool in_period_block = false;
    int period_block_indent = 0;
    bool period_block_seen = false;
    int period_block_line = 0;  // line of the `period:` block key, for its messages
    bool period_form_values = false;
    bool period_form_linspace = false;
    bool period_form_range = false;
    int moordyn_enabled_line = 0;  // where moordyn.enabled was set, for the file check below

    // Wave sub-section tracking for spreading/discretization/partitions
    bool in_waves_spreading = false;
    bool in_waves_discretization = false;
    bool in_waves_partitions = false;
    bool in_waves_partition_item = false;
    bool in_waves_partition_spreading = false;
    WavePartitionSettings current_partition;

    // Wave convenience fields
    bool waves_amplitude_set = false;
    double waves_amplitude = 0.0;
    bool period_set_by_synonym = false; // scalar period given via t/p/tp

    // An inline mapping "{ key: value, ... }" filling the whole value. Commas
    // inside [...] belong to the value. Every entry must be "key: value"; the
    // caller matches the keys exactly.
    auto parse_inline_brace_kv = [&](const std::string& raw) -> std::vector<std::pair<std::string, std::string>> {
        const std::string where = Location(hydro_file_path, line_number);
        const std::string v = Trim(raw);
        if (v.size() < 2 || v.front() != '{' || v.back() != '}') {
            throw std::runtime_error(where + "expected an inline mapping { key: value, ... }; got \"" + raw + "\"");
        }
        std::vector<std::pair<std::string, std::string>> out;
        const std::string inner = Trim(v.substr(1, v.size() - 2));
        if (inner.empty()) return out;
        std::vector<std::string> entries(1);
        int depth = 0;
        for (char c : inner) {
            if (c == '{' || c == '}') {
                throw std::runtime_error(where + "nested inline mappings are not supported: \"" + raw + "\"");
            }
            if (c == '[') ++depth;
            if (c == ']') --depth;
            if (depth < 0) break;
            if (c == ',' && depth == 0) {
                entries.emplace_back();
            } else {
                entries.back() += c;
            }
        }
        if (depth != 0) {
            throw std::runtime_error(where + "unbalanced [ ] in the inline mapping \"" + raw + "\"");
        }
        for (const auto& entry : entries) {
            const std::string e = Trim(entry);
            const size_t pos = e.find(':');
            if (pos == std::string::npos || Trim(e.substr(0, pos)).empty()) {
                throw std::runtime_error(where + "\"" + e + "\" in the inline mapping \"" + raw +
                                         "\" is not 'key: value'");
            }
            out.emplace_back(Trim(e.substr(0, pos)), StripMatchingQuotes(Trim(e.substr(pos + 1))));
        }
        return out;
    };

    // Block-sequence support: a recognised list key with an empty value
    // ("key:") opens a pending list that collects the following "- value"
    // lines (indented or at the key's own indent). The list is handed to
    // on_complete at the first other significant line or at end of file.
    struct PendingBlockList {
        bool active = false;
        int key_indent = 0;
        int key_line = 0;
        std::vector<std::string> items;
        std::vector<int> item_lines;
        std::function<void(const PendingBlockList&)> on_complete;
    };
    PendingBlockList pending_list;
    auto open_block_list = [&](int key_indent, std::function<void(const PendingBlockList&)> on_complete) {
        pending_list = PendingBlockList();
        pending_list.active = true;
        pending_list.key_indent = key_indent;
        pending_list.key_line = line_number;
        pending_list.on_complete = std::move(on_complete);
    };
    auto finish_block_list = [&]() {
        if (!pending_list.active) {
            return;
        }
        PendingBlockList done = std::move(pending_list);
        pending_list = PendingBlockList();
        done.on_complete(done);
    };

    // Close the open section and every sub-block, completing an open body or
    // partition. Every section header and the global-key path call this, so no
    // state from an earlier section can admit or redirect a later line.
    auto leave_section = [&]() {
        if (in_body && !current_body.name.empty()) {
            data.bodies.push_back(current_body);
            explicit_hydrostatics_flags.push_back(body_had_hydrostatics_block);
        }
        if (in_waves_partition_item) {
            data.waves.partitions.push_back(current_partition);
            current_partition = WavePartitionSettings();
        }
        in_bodies = in_waves = in_body = in_body_hydrostatics = false;
        in_excitation = in_radiation = in_moordyn = in_divergence = false;
        in_radiation_state_space = in_radiation_smoothing = in_radiation_taper = in_radiation_diagnostics = false;
        in_waves_spreading = in_waves_discretization = in_waves_partitions = false;
        in_waves_partition_item = in_waves_partition_spreading = false;
        in_period_block = false;
        in_current = in_current_bodies = false;
    };

    // The radiation method may be given as radiation.method or, in older files,
    // as the global radiation_method; giving both is ambiguous.
    int radiation_method_line = 0;
    std::string radiation_method_key;
    auto set_radiation_method = [&](const std::string& value, const std::string& key_path) {
        if (radiation_method_line > 0) {
            throw std::runtime_error(Location(hydro_file_path, line_number) + key_path +
                                     " repeats the radiation method already set by " + radiation_method_key +
                                     " on line " + std::to_string(radiation_method_line) +
                                     "; give it once, as radiation.method");
        }
        radiation_method_line = line_number;
        radiation_method_key = key_path;
        data.radiation_method = value;
    };

    // Scalar setting values. An empty value keeps the default. Any other value
    // must be one complete token (ParseNumberToken): "2,5", "8 s", "inf" or
    // "ture" stop with the line instead of being read as 2, 8, infinity or the
    // default.
    auto value_error = [&](const std::string& token, const char* expected) {
        return std::runtime_error(Location(hydro_file_path, line_number) + "\"" + Trim(line) + "\": the value \"" +
                                  Trim(token) + "\" is not " + expected);
    };
    auto ParseDouble = [&](const std::string& str, double default_val) {
        const std::string token = Trim(str);
        if (token.empty()) return default_val;
        double v = 0.0;
        if (!ParseNumberToken(token, false, v)) throw value_error(str, "a finite number");
        return v;
    };
    auto ParseInt = [&](const std::string& str, int default_val) {
        const std::string token = Trim(str);
        if (token.empty()) return default_val;
        double v = 0.0;
        if (!ParseNumberToken(token, true, v)) throw value_error(str, "an integer");
        return static_cast<int>(v);
    };
    auto ParseBool = [&](const std::string& str, bool default_val) {
        std::string lower = Trim(str);
        if (lower.empty()) return default_val;
        std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
        if (lower == "true" || lower == "yes" || lower == "1") return true;
        if (lower == "false" || lower == "no" || lower == "0") return false;
        throw value_error(str, "true or false");
    };

    // Most recent "key:" line and whether its value was empty; used to name
    // the parent key when an unsupported "- item" line is found.
    std::string last_key;
    bool last_key_empty = false;

    // hydrodynamics.current: every line of the block is consumed here, so its
    // keys (e.g. direction) can never be read as keys of another section.
    auto parse_current_line = [&](int ind, const std::string& text) {
        const std::string where = Location(hydro_file_path, line_number) + "current: ";
        auto& cur = data.current;
        std::string key;
        std::string value;
        if (ind == 4) {
            in_current_bodies = false;
            if (IsSequenceItem(text) || !ParseYAMLLine(text, key, value)) {
                throw std::runtime_error(where + "expected 'key: value', got \"" + text + "\"");
            }
            std::transform(key.begin(), key.end(), key.begin(), ::tolower);
            if (key == "speed") {
                cur.speed = ParseStrictDouble(value, where + "speed");
                cur.has_speed = true;
            } else if (key == "direction") {
                cur.direction_deg = ParseStrictDouble(value, where + "direction");
                cur.has_direction = true;
            } else if (key == "ramp_duration") {
                cur.ramp_duration = ParseStrictDouble(value, where + "ramp_duration");
            } else if (key == "bodies" && value.empty()) {
                in_current_bodies = true;
            } else {
                ThrowUnknownKey(hydro_file_path, line_number, "'hydrodynamics.current." + key + "'", kCurrentKeys);
            }
            return;
        }
        if (in_current_bodies && ind == 6 && IsSequenceItem(text)) {
            if (!ParseYAMLLine(SequenceItemValue(text), key, value) || key != "name" || value.empty()) {
                throw std::runtime_error(where + "each entry in bodies must start with '- name: <body>'; got \"" +
                                         text + "\"");
            }
            cur.bodies.push_back(seastack::hydro::CurrentBodySettings{value});
            return;
        }
        if (in_current_bodies && ind == 8 && !cur.bodies.empty() && !IsSequenceItem(text) &&
            ParseYAMLLine(text, key, value)) {
            std::transform(key.begin(), key.end(), key.begin(), ::tolower);
            auto& body = cur.bodies.back();
            const std::string context = where + "body '" + body.name + "': " + key;
            if (key == "cd") {
                body.cd = ParseStrictDouble(value, context);
            } else if (key == "area") {
                body.area = ParseStrictDouble(value, context);
            } else if (key == "speed") {
                body.speed = ParseStrictDouble(value, context);
                if (body.speed < 0.0) {
                    throw std::runtime_error(context + " must be >= 0; reverse the flow with direction");
                }
            } else {
                ThrowUnknownKey(hydro_file_path, line_number, "'hydrodynamics.current.bodies." + key + "'",
                                kCurrentBodyKeys);
            }
            return;
        }
        throw std::runtime_error(where + "unexpected line \"" + text + "\"; expected speed, direction, "
                                 "ramp_duration and a bodies list of '- name:' entries with cd and area, "
                                 "indented 2 spaces per level");
    };

    while (std::getline(file, line)) {
        line_number++;
        // A UTF-8 byte-order mark (some Windows editors) is not part of the first key.
        if (line_number == 1 && line.compare(0, 3, "\xEF\xBB\xBF") == 0) {
            line.erase(0, 3);
        }
        // Strip CR from CRLF files (std::getline keeps it on POSIX).
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        
        // Get indentation level
        int indent = GetIndentation(line);
        
        // Remove leading/trailing whitespace
        std::string trimmed = line;
        trimmed.erase(0, trimmed.find_first_not_of(" \t"));
        trimmed.erase(trimmed.find_last_not_of(" \t") + 1);
        
        // Skip empty lines and comments
        if (trimmed.empty() || trimmed[0] == '#') {
            continue;
        }

        if (pending_list.active) {
            if (IsSequenceItem(trimmed) && indent >= pending_list.key_indent) {
                pending_list.items.push_back(SequenceItemValue(trimmed));
                pending_list.item_lines.push_back(line_number);
                continue;
            }
            finish_block_list();
        }
        if (!IsSequenceItem(trimmed)) {
            std::string k;
            std::string v;
            if (ParseYAMLLine(line, k, v)) {
                last_key = k;
                last_key_empty = v.empty();
            }
        }
        
        // Key and value of a "key: value" line, inline comment removed. A
        // section header is a key line with an empty value.
        std::string line_key;
        std::string line_value;
        const bool is_key_line = !IsSequenceItem(trimmed) && ParseYAMLLine(line, line_key, line_value);
        const bool is_header = is_key_line && line_value.empty();

        // current: block (see parse_current_line). Handled before every other
        // section check; any line at indent <= 2 closes it.
        if (in_current) {
            if (indent > 2) {
                parse_current_line(indent, trimmed);
                continue;
            }
            in_current = in_current_bodies = false;
        }

        // Check for section headers based on indentation
        if (indent == 0 && is_header && line_key == "hydrodynamics") {
            if (hydrodynamics_found) {
                throw std::runtime_error(Location(hydro_file_path, line_number) +
                                         "'hydrodynamics:' appears twice; a hydro file has one such section");
            }
            leave_section();
            in_hydrodynamics = true;
            hydrodynamics_found = true;
            continue;
        }

        // A hydro file has one top-level section. Any other top-level entry,
        // including a misspelt root, is an error rather than skipped text.
        if (indent == 0) {
            if (trimmed == "---" && !hydrodynamics_found) {
                continue;  // YAML document start marker
            }
            if (is_key_line && line_key == "hydrodynamics") {
                throw std::runtime_error(Location(hydro_file_path, line_number) +
                                         "'hydrodynamics' must be a block: put its sections on the following "
                                         "lines, indented by 2 spaces");
            }
            throw std::runtime_error(
                Location(hydro_file_path, line_number) +
                (is_key_line ? "unknown top-level key '" + line_key + "'"
                             : "unexpected top-level line \"" + trimmed + "\"") +
                ". A hydro file has a single top-level section, 'hydrodynamics:', with its keys indented "
                "below it.");
        }

        if (!in_hydrodynamics) {
            throw std::runtime_error(Location(hydro_file_path, line_number) +
                                     "indented line before 'hydrodynamics:'. A hydro file starts with the "
                                     "top-level key 'hydrodynamics:'.");
        }
        
        // Check for subsections (indent = 2)
        if (indent == 2 && is_header && line_key == "bodies") {
            leave_section();
            in_bodies = true;
            continue;
        }
        
        if (indent == 2 && is_header && line_key == "waves") {
            leave_section();
            in_waves = true;
            continue;
        }

        if (indent == 2 && is_header && line_key == "excitation") {
            leave_section();
            in_excitation = true;
            continue;
        }

        if (indent == 2 && is_header && line_key == "radiation") {
            leave_section();
            in_radiation = true;
            continue;
        }

        if (indent == 2 && is_header && line_key == "moordyn") {
            leave_section();
            in_moordyn = true;
            continue;
        }

        if (indent == 2 && is_header && line_key == "divergence") {
            leave_section();
            in_divergence = true;
            data.divergence.has_any = true;
            continue;
        }

        if (indent == 2 && is_header && line_key == "current") {
            if (data.current.enabled) {
                throw std::runtime_error(Location(hydro_file_path, line_number) +
                                         "'current:' appears twice; give it once");
            }
            leave_section();
            data.current.enabled = true;
            in_current = true;
            continue;
        }
        
        // Any other entry at the section level is a global key or an error.
        // Global keys may follow a section, so close the open section first;
        // otherwise its state would hide the key.
        if (indent == 2 && !IsSequenceItem(trimmed)) {
            const std::string where = Location(hydro_file_path, line_number);
            if (!is_key_line) {
                throw std::runtime_error(where + "cannot read \"" + trimmed + "\"; expected 'key: value'");
            }
            static const std::array<const char*, 7> kSections = {"bodies",    "waves",   "excitation",
                                                                 "radiation", "moordyn", "divergence",
                                                                 "current"};
            if (std::find(kSections.begin(), kSections.end(), line_key) != kSections.end()) {
                throw std::runtime_error(where + "'hydrodynamics." + line_key + "' must be a block: put its keys "
                                         "on the following lines, indented by 4 spaces");
            }
            if (line_key != "radiation_method" && line_key != "nonlinear_hydrostatics" &&
                line_key != "attach_infinite_frequency_added_mass") {
                ThrowUnknownKey(hydro_file_path, line_number, "'hydrodynamics." + line_key + "'", kHydroKeys);
            }
            leave_section();
        }

        // Check for body list item (indent = 4, starts with "- name")
        if (in_bodies && indent == 4 && trimmed.substr(0, 6) == "- name") {
            // Save previous body if exists
            if (in_body && !current_body.name.empty()) {
                data.bodies.push_back(current_body);
                explicit_hydrostatics_flags.push_back(body_had_hydrostatics_block);
            }
            
            // Start new body
            current_body = HydroBody();
            in_body = true;
            in_body_hydrostatics = false;
            body_had_hydrostatics_block = false;
            
            // Parse the name from this line (remove the "- " prefix first)
            std::string name_line = trimmed.substr(2); // Remove "- "
            std::string key, value;
            if (!ParseYAMLLine(name_line, key, value) || key != "name" || value.empty()) {
                throw std::runtime_error(Location(hydro_file_path, line_number) +
                                         "each hydrodynamic body requires a nonempty name");
            }
            current_body.name = value;
            continue;
        }
        
        // Check for partition list item in waves section (indent = 6, starts with "- ")
        if (in_waves && in_waves_partitions && indent == 6
            && trimmed.size() >= 2 && trimmed.substr(0, 2) == "- ") {
            if (in_waves_partition_item) {
                data.waves.partitions.push_back(current_partition);
            }
            current_partition = WavePartitionSettings();
            in_waves_partition_item = true;
            in_waves_partition_spreading = false;

            std::string item_line = trimmed.substr(2);
            std::string item_key, item_value;
            if (ParseYAMLLine(item_line, item_key, item_value)) {
                std::string k = item_key;
                std::transform(k.begin(), k.end(), k.begin(), ::tolower);
                if (k == "spectrum") current_partition.spectrum_type = item_value;
                else if (k == "hs") current_partition.Hs = ParseDouble(item_value, 0.0);
                else if (k == "tp") current_partition.Tp = ParseDouble(item_value, 0.0);
                else if (k == "gamma") current_partition.gamma = ParseDouble(item_value, 3.3);
                else if (k == "direction") current_partition.mean_direction_deg = ParseDouble(item_value, 0.0);
                else if (k == "spreading" && item_value.empty()) in_waves_partition_spreading = true;
                else if (k == "spreading") {
                    throw std::runtime_error(Location(hydro_file_path, line_number) +
                                             "'hydrodynamics.waves.partitions[" +
                                             std::to_string(data.waves.partitions.size() + 1) +
                                             "].spreading' must be a block: put its keys on the following lines, "
                                             "indented by 10 spaces");
                }
                else ThrowUnknownKey(hydro_file_path, line_number,
                                     "'hydrodynamics.waves.partitions[" +
                                         std::to_string(data.waves.partitions.size() + 1) + "]." + item_key + "'",
                                     kPartitionKeys);
            } else {
                throw std::runtime_error(Location(hydro_file_path, line_number) + "each partition item must be a "
                                         "mapping, e.g. '- spectrum: jonswap'; got \"" + trimmed + "\"");
            }
            continue;
        }

        // Any "- item" line not consumed above would be silently dropped.
        if (IsSequenceItem(trimmed)) {
            const std::string where = Location(hydro_file_path, line_number);
            if (in_bodies && trimmed.compare(0, 6, "- name") == 0) {
                throw std::runtime_error(where + "body list items must be indented by 4 spaces "
                                         "(\"    - name: <name>\"); got \"" + trimmed + "\"");
            }
            if (in_bodies && indent <= 4) {
                throw std::runtime_error(where + "each body in 'bodies' must start with '- name: <name>'; got \"" +
                                         trimmed + "\"");
            }
            std::string parent;
            if (last_key_empty && !last_key.empty()) {
                parent = " under '" + last_key + "'";
            }
            throw std::runtime_error(where + "unexpected YAML list item \"" + trimmed + "\"" + parent +
                                     ": block lists are not supported here; use an inline list [a, b, ...]");
        }

        // Parse key-value pairs
        // - Global hydrodynamics properties at indent == 2
        // - Body properties at indent == 6
        // - Wave properties at indent == 4
        // - Nested period block under waves at indent >= period_block_indent + 2 when in_period_block
        {
            std::string key;
            std::string value;
            bool should_parse = (
                (!in_bodies && !in_waves && in_hydrodynamics && !in_excitation && !in_radiation && !in_moordyn && !in_divergence && indent == 2) ||
                (in_excitation && indent == 4) ||
                (in_radiation && indent == 4) ||
                (in_radiation_state_space && indent == 6) ||
                (in_radiation_smoothing && indent == 6) ||
                (in_radiation_taper && indent == 6) ||
                (in_radiation_diagnostics && indent == 6) ||
                (in_body && indent == 6) ||
                (in_body_hydrostatics && indent == 8) ||
                (in_waves && (indent == 4 || (in_period_block && indent >= period_block_indent + 2) || ((in_waves_spreading || in_waves_discretization) && indent == 6) || (in_waves_partition_item && indent == 8) || (in_waves_partition_spreading && indent == 10))) ||
                (in_moordyn && indent == 4) ||
                (in_divergence && indent == 4)
            );
            // A line that no branch below reads would otherwise be dropped.
            if (!should_parse || !is_key_line) {
                std::string section = "hydrodynamics";
                if (in_body) section = "body '" + current_body.name + "'";
                else if (in_bodies) section = "hydrodynamics.bodies";
                else if (in_waves) section = "hydrodynamics.waves";
                else if (in_excitation) section = "hydrodynamics.excitation";
                else if (in_radiation) section = "hydrodynamics.radiation";
                else if (in_moordyn) section = "hydrodynamics.moordyn";
                else if (in_divergence) section = "hydrodynamics.divergence";
                throw std::runtime_error(
                    Location(hydro_file_path, line_number) +
                    (is_key_line ? "key '" + line_key + "' is not expected at an indentation of " +
                                       std::to_string(indent) + " spaces in " + section
                                 : "cannot read \"" + trimmed + "\" in " + section + "; expected 'key: value'") +
                    ". Check the indentation (2 spaces per level) and the enclosing section.");
            }
            if (should_parse && ParseYAMLLine(line, key, value)) {
                // ─────────────────────────────────────────────────────────────
                // excitation: section parsing
                // ─────────────────────────────────────────────────────────────
                if (in_excitation && indent == 4) {
                    if (key == "truncation_time") {
                        data.excitation_truncation_time = ParseDouble(value, 0.0);
                    } else if (key == "method") {
                        data.excitation_method = value;
                    } else {
                        ThrowUnknownKey(hydro_file_path, line_number, "'hydrodynamics.excitation." + key + "'",
                                        kExcitationKeys);
                    }
                }
                // ─────────────────────────────────────────────────────────────
                // radiation: section parsing
                // ─────────────────────────────────────────────────────────────
                else if (in_radiation && indent == 4) {
                    // A key at this level ends any open smoothing, taper,
                    // diagnostics or state_space block; the block keys reopen theirs.
                    in_radiation_state_space = in_radiation_smoothing = in_radiation_taper = false;
                    in_radiation_diagnostics = false;
                    if (key == "method") {
                        set_radiation_method(value, "hydrodynamics.radiation.method");
                    } else if (key == "truncation_time") {
                        const std::string what = Location(hydro_file_path, line_number) +
                                                 "radiation.truncation_time";
                        data.radiation_truncation_time = ParseStrictDouble(value, what);
                        if (data.radiation_truncation_time < 0.0) {
                            throw std::runtime_error(what + " must be >= 0 (0 = full kernel); got " + value);
                        }
                    } else if (key == "frequency_tolerance") {
                        data.radiation_frequency_tolerance =
                            ParseDouble(value, data.radiation_frequency_tolerance);
                    } else if (key == "smoothing") {
                        if (!value.empty()) {
                            data.radiation_kernel_processing.smoothing_type = value;
                        } else {
                            in_radiation_smoothing = true;
                            in_radiation_taper = in_radiation_diagnostics = in_radiation_state_space = false;
                        }
                    } else if ((key == "taper" || key == "diagnostics") && !value.empty()) {
                        throw std::runtime_error(Location(hydro_file_path, line_number) + "'hydrodynamics.radiation." +
                                                 key + "' must be a block: put its keys on the following lines, "
                                                 "indented by 6 spaces");
                    } else if (key == "taper") {
                        in_radiation_taper = true;
                        in_radiation_smoothing = in_radiation_diagnostics = in_radiation_state_space = false;
                    } else if (key == "diagnostics") {
                        in_radiation_diagnostics = true;
                        in_radiation_smoothing = in_radiation_taper = in_radiation_state_space = false;
                    } else if (key == "state_space") {
                        if (!value.empty()) {
                            throw std::runtime_error(Location(hydro_file_path, line_number) +
                                                     "'hydrodynamics.radiation.state_space' must be a block: put "
                                                     "its keys on the following lines, indented by 6 spaces");
                        }
                        in_radiation_state_space = true;
                        in_radiation_smoothing = in_radiation_taper = in_radiation_diagnostics = false;
                    } else {
                        ThrowUnknownKey(hydro_file_path, line_number, "'hydrodynamics.radiation." + key + "'",
                                        kRadiationKeys);
                    }
                } else if (in_radiation_smoothing && indent == 6) {
                    auto& kp = data.radiation_kernel_processing;
                    if (key == "type") {
                        kp.smoothing_type = value;
                    } else if (key == "window_length") {
                        kp.smoothing_window = ParseInt(value, kp.smoothing_window);
                    } else {
                        ThrowUnknownKey(hydro_file_path, line_number,
                                        "'hydrodynamics.radiation.smoothing." + key + "'", kSmoothingKeys);
                    }
                } else if (in_radiation_taper && indent == 6) {
                    auto& kp = data.radiation_kernel_processing;
                    if (key == "enabled") {
                        kp.taper_enabled = ParseBool(value, false);
                    } else if (key == "start_percent") {
                        kp.taper_enabled = true;
                        kp.taper_start_fraction = ParseDouble(value, kp.taper_start_fraction);
                    } else if (key == "end_percent") {
                        kp.taper_enabled = true;
                        kp.taper_end_fraction = ParseDouble(value, kp.taper_end_fraction);
                    } else if (key == "final_amplitude") {
                        kp.taper_enabled = true;
                        kp.taper_final_amplitude = ParseDouble(value, kp.taper_final_amplitude);
                    } else {
                        ThrowUnknownKey(hydro_file_path, line_number, "'hydrodynamics.radiation.taper." + key + "'",
                                        kTaperKeys);
                    }
                } else if (in_radiation_diagnostics && indent == 6) {
                    if (key == "export_csv") {
                        data.radiation_kernel_processing.export_csv = ParseBool(value, false);
                    } else if (key == "output_kernel_fit") {
                        data.output_kernel_fit = ParseBool(value, false);
                    } else {
                        ThrowUnknownKey(hydro_file_path, line_number,
                                        "'hydrodynamics.radiation.diagnostics." + key + "'", kDiagnosticsKeys);
                    }
                } else if (in_radiation_state_space && indent == 6) {
                    if (key == "max_order") {
                        data.ss_max_order = ParseInt(value, data.ss_max_order);
                    } else if (key == "r2_threshold") {
                        const std::string what = Location(hydro_file_path, line_number) +
                                                 "radiation.state_space.r2_threshold";
                        data.ss_r2_threshold = ParseStrictDouble(value, what);
                        if (!(data.ss_r2_threshold > 0.0 && data.ss_r2_threshold <= 1.0)) {
                            throw std::runtime_error(what + " must be in (0, 1]; got " + value);
                        }
                    } else if (key == "max_hankel_size") {
                        data.ss_max_hankel_size = ParseInt(value, data.ss_max_hankel_size);
                    } else if (key == "r2_num_samples") {
                        data.ss_r2_num_samples = ParseInt(value, data.ss_r2_num_samples);
                    } else {
                        ThrowUnknownKey(hydro_file_path, line_number,
                                        "'hydrodynamics.radiation.state_space." + key + "'", kStateSpaceKeys);
                    }
                } else if (!in_bodies && !in_waves && in_hydrodynamics && !in_excitation && !in_radiation && !in_moordyn && !in_divergence && indent == 2) {
                    // Global hydrodynamics properties at top level
                    if (key == "radiation_method") {
                        set_radiation_method(value, "hydrodynamics.radiation_method");
                    } else if (key == "nonlinear_hydrostatics") {
                        data.nonlinear_hydrostatics = ParseBool(value, false);
                    } else if (key == "attach_infinite_frequency_added_mass") {
                        LOG_WARNING(
                            "hydrodynamics.attach_infinite_frequency_added_mass is deprecated and "
                            "ignored; infinite-frequency added mass from H5 is always applied via "
                            "Chrono ChLoadHydrodynamics when using HydroSystem.");
                    } else {
                        ThrowUnknownKey(hydro_file_path, line_number, "'hydrodynamics." + key + "'", kHydroKeys);
                    }
                } else if (in_body && (indent == 6 || (in_body_hydrostatics && indent == 8))) {
                    // Reset hydrostatics sub-block when indent returns to body level
                    if (indent <= 6) {
                        in_body_hydrostatics = false;
                    }

                    // hydrostatics keys, shared by the block and inline-brace forms
                    auto apply_hydrostatics_key = [&](const std::string& k, const std::string& v) {
                        if (k == "model") {
                            std::string val_lower = v;
                            std::transform(val_lower.begin(), val_lower.end(), val_lower.begin(), ::tolower);
                            if (val_lower == "nonlinear") {
                                current_body.hydrostatics.model = HydrostaticsModel::kNonlinear;
                            } else if (val_lower == "linear") {
                                current_body.hydrostatics.model = HydrostaticsModel::kLinear;
                            } else {
                                throw std::runtime_error(Location(hydro_file_path, line_number) + "body '" +
                                                         current_body.name + "': hydrostatics.model must be "
                                                         "'linear' or 'nonlinear'; got \"" + v + "\"");
                            }
                        } else if (k == "mesh_file") {
                            current_body.hydrostatics.mesh_file = ResolvePath(v, hydro_file_path);
                        } else {
                            ThrowUnknownKey(hydro_file_path, line_number,
                                            "'hydrostatics." + k + "' in body '" + current_body.name + "'",
                                            kHydrostaticsKeys);
                        }
                    };

                    if (in_body_hydrostatics && indent == 8) {
                        apply_hydrostatics_key(key, value);
                    } else if (key == "hydrostatics" && value.empty()) {
                        in_body_hydrostatics = true;
                        body_had_hydrostatics_block = true;
                    } else if (key == "hydrostatics" && value.find('{') == std::string::npos) {
                        // Scalar form: hydrostatics: nonlinear (mesh from the body-level mesh_file)
                        apply_hydrostatics_key("model", value);
                        body_had_hydrostatics_block = true;
                    } else if (key == "hydrostatics") {
                        // Inline form: hydrostatics: { model: nonlinear, mesh_file: hull.stl }
                        const auto kv = parse_inline_brace_kv(value);
                        if (kv.empty()) {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "body '" +
                                                     current_body.name + "': hydrostatics must be a block or an "
                                                     "inline mapping { model: ..., mesh_file: ... }; got \"" +
                                                     value + "\"");
                        }
                        body_had_hydrostatics_block = true;
                        for (const auto& [k, v] : kv) {
                            apply_hydrostatics_key(k, v);
                        }
                    } else if (key == "name") {
                        current_body.name = value;
                    } else if (key == "h5_file") {
                        if (value.empty()) {
                            throw std::runtime_error(Location(hydro_file_path, line_number) +
                                                     "empty h5_file for body '" + current_body.name + "'");
                        }
                        current_body.h5_file = ResolvePath(value, hydro_file_path);
                    } else if (key == "mesh_file") {
                        current_body.mesh_file = ResolvePath(value, hydro_file_path);
                    } else if (key == "wetted_surface") {
                        std::string val_lower = value;
                        std::transform(val_lower.begin(), val_lower.end(), val_lower.begin(), ::tolower);
                        if (val_lower != "mean" && val_lower != "calm_water" && val_lower != "instantaneous") {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "body '" +
                                                     current_body.name + "': wetted_surface must be 'mean', "
                                                     "'calm_water' or 'instantaneous'; got \"" + value + "\"");
                        }
                        wetted_surface_values.resize(data.bodies.size() + 1);
                        wetted_surface_values[data.bodies.size()] = val_lower;
                    } else if (key == "wave_pressure") {
                        std::string val_lower = value;
                        std::transform(val_lower.begin(), val_lower.end(), val_lower.begin(), ::tolower);
                        if (val_lower == "airy_wheeler") {
                            current_body.froude_krylov_pressure = FroudeKrylovPressureModel::kAiryWheeler;
                        } else if (val_lower == "long_wave") {
                            current_body.froude_krylov_pressure = FroudeKrylovPressureModel::kHydrostatic;
                        } else {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "body '" +
                                                     current_body.name + "': wave_pressure must be "
                                                     "'airy_wheeler' or 'long_wave'; got \"" + value + "\"");
                        }
                        wave_pressure_flags.resize(data.bodies.size() + 1, false);
                        wave_pressure_flags[data.bodies.size()] = true;
                    } else if (key == "froude_krylov" || key == "froude_krylov_pressure") {
                        throw std::runtime_error(Location(hydro_file_path, line_number) + "body '" +
                                                 current_body.name + "': '" + key + "' is not a hydro YAML key. " +
                                                 (key == "froude_krylov"
                                                      ? "Use wetted_surface: instantaneous for nonlinear "
                                                        "hydrostatics and Froude-Krylov."
                                                      : "Use wave_pressure: airy_wheeler or long_wave."));
                    } else if (key == "include_excitation") {
                        current_body.include_excitation = ParseStrictBool(
                            value, Location(hydro_file_path, line_number) + "body '" +
                                       current_body.name + "': include_excitation");
                    } else if (key == "include_radiation") {
                        current_body.include_radiation = ParseStrictBool(
                            value, Location(hydro_file_path, line_number) + "body '" +
                                       current_body.name + "': include_radiation");
                    } else if (key == "linear_damping" || key == "quadratic_damping") {
                        // Per-DOF hull damping [surge, sway, heave, roll, pitch, yaw], either
                        // inline "[a, b, c, d, e, f]" or as six "- value" lines. Anything else
                        // throws: a silently zeroed damping vector changes the physics.
                        const bool is_linear = (key == "linear_damping");
                        const std::string context = "body '" + current_body.name + "': " + key;
                        auto assign = [&current_body, is_linear](const std::array<double, 6>& v) {
                            (is_linear ? current_body.linear_damping : current_body.quadratic_damping) = v;
                        };
                        if (value.empty()) {
                            open_block_list(indent, [&hydro_file_path, context, assign](const PendingBlockList& list) {
                                if (list.items.empty()) {
                                    throw std::runtime_error(
                                        Location(hydro_file_path, list.key_line) + context +
                                        " has no value; expected an inline list of 6 values " + kSixDofOrder +
                                        " or 6 '- value' lines below the key");
                                }
                                assign(ParseSixVector(list.items, list.item_lines, hydro_file_path,
                                                      list.key_line, context));
                            });
                        } else {
                            const auto items =
                                SplitInlineList(value, Location(hydro_file_path, line_number) + context);
                            assign(ParseSixVector(items, {}, hydro_file_path, line_number, context));
                        }
                    } else {
                        ThrowUnknownKey(hydro_file_path, line_number,
                                        "'" + key + "' in body '" + current_body.name + "'", kBodyKeys);
                    }
                } else if (in_waves) {
                    // Parse wave properties
                    // normalize key for shorthand handling
                    std::string key_lower = key;
                    std::transform(key_lower.begin(), key_lower.end(), key_lower.begin(), ::tolower);

                    // Handle partition spreading sub-properties (indent >= 10)
                    const std::string partition_path =
                        "hydrodynamics.waves.partitions[" + std::to_string(data.waves.partitions.size() + 1) + "]";
                    if (in_waves_partition_spreading && indent >= 10) {
                        if (key_lower == "type") {
                            current_partition.spreading.type = value;
                        } else if (key_lower == "s") {
                            current_partition.spreading.s = ParseDouble(value, 12.0);
                        } else {
                            ThrowUnknownKey(hydro_file_path, line_number,
                                            "'" + partition_path + ".spreading." + key + "'", kSpreadingKeys);
                        }
                        continue;
                    }
                    // Handle partition item properties (indent >= 8)
                    if (in_waves_partition_item && indent >= 8) {
                        if (indent < 10) in_waves_partition_spreading = false;
                        if (key_lower == "spreading" && value.empty()) {
                            in_waves_partition_spreading = true;
                        } else if (key_lower == "spectrum") {
                            current_partition.spectrum_type = value;
                        } else if (key_lower == "hs") {
                            current_partition.Hs = ParseDouble(value, 0.0);
                        } else if (key_lower == "tp") {
                            current_partition.Tp = ParseDouble(value, 0.0);
                        } else if (key_lower == "gamma") {
                            current_partition.gamma = ParseDouble(value, 3.3);
                        } else if (key_lower == "direction") {
                            current_partition.mean_direction_deg = ParseDouble(value, 0.0);
                        } else if (key_lower == "spreading") {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "'" + partition_path +
                                                     ".spreading' must be a block: put its keys on the following "
                                                     "lines, indented by 10 spaces");
                        } else {
                            ThrowUnknownKey(hydro_file_path, line_number, "'" + partition_path + "." + key + "'",
                                            kPartitionKeys);
                        }
                        continue;
                    }

                    // Handle wave sub-sections (spreading, discretization)
                    if (in_waves_spreading && indent >= 6) {
                        if (key_lower == "type") {
                            data.waves.spreading.type = value;
                        } else if (key_lower == "s") {
                            data.waves.spreading.s = ParseDouble(value, 12.0);
                        } else {
                            ThrowUnknownKey(hydro_file_path, line_number,
                                            "'hydrodynamics.waves.spreading." + key + "'", kSpreadingKeys);
                        }
                        continue;
                    }
                    if (in_waves_discretization && indent >= 6) {
                        if (key_lower == "n_omega") {
                            data.waves.discretization.n_omega = ParseInt(value, data.waves.discretization.n_omega);
                        } else if (key_lower == "n_theta") {
                            data.waves.discretization.n_theta = ParseInt(value, data.waves.discretization.n_theta);
                        } else {
                            ThrowUnknownKey(hydro_file_path, line_number,
                                            "'hydrodynamics.waves.discretization." + key + "'", kDiscretizationKeys);
                        }
                        continue;
                    }

                    // Leaving sub-sections when indent drops back to waves level
                    if (indent <= 4) {
                        in_waves_spreading = false;
                        in_waves_discretization = false;
                        if (in_waves_partition_item) {
                            data.waves.partitions.push_back(current_partition);
                            current_partition = WavePartitionSettings();
                        }
                        in_waves_partitions = false;
                        in_waves_partition_item = false;
                        in_waves_partition_spreading = false;
                    }
                    // A key at or above the period: key's indent ends the period
                    // block and is itself a waves key (otherwise it was dropped).
                    if (in_period_block && indent <= period_block_indent) {
                        in_period_block = false;
                    }

                    if (!in_period_block && key_lower == "type") {
                        data.waves.type = value;
                    } else if (!in_period_block && (key_lower == "height" || key_lower == "h")) {
                        data.waves.height = ParseDouble(value, 0.0);
                    } else if (!in_period_block && (key_lower == "amplitude" || key_lower == "a")) {
                        waves_amplitude = ParseDouble(value, 0.0);
                        waves_amplitude_set = true;
                    } else if (!in_period_block && (key_lower == "period" || key_lower == "t" || key_lower == "tp" || key_lower == "p")) {
                        period_block_seen = true;
                        period_block_line = line_number;
                        period_form_values = period_form_linspace = period_form_range = false;
                        data.waves.period_values.clear();
                        // Scalar on same line
                        bool looks_structured = (value.find('{') != std::string::npos || value.find('[') != std::string::npos || value.empty());
                        if (!looks_structured) {
                            data.waves.period = ParseDouble(value, 0.0);
                            data.waves.period_values.push_back(data.waves.period);
                            period_set_by_synonym = (key_lower != "period");
                        } else if (!value.empty() && value.front() == '[') {
                            // Bare inline list: period: [6.0, 7.0, 8.0] (same as values: [...])
                            const std::string where = Location(hydro_file_path, line_number);
                            const auto items = SplitInlineList(value, where + "waves.period");
                            if (items.empty()) {
                                throw std::runtime_error(where + "waves.period list is empty");
                            }
                            for (size_t i = 0; i < items.size(); ++i) {
                                data.waves.period_values.push_back(ParseStrictDouble(
                                    items[i], where + "waves.period entry " + std::to_string(i + 1)));
                            }
                            data.waves.period = data.waves.period_values.front();
                            period_form_values = true;
                        } else if (value.empty() || value == "|" || value == ">") {
                            // Block form on the following lines
                            in_period_block = true;
                            period_block_indent = indent;
                        } else {
                            // Inline mapping: period: {values: [a, b, ...]}
                            const std::string where = Location(hydro_file_path, line_number);
                            const auto kv = parse_inline_brace_kv(value);
                            if (kv.size() != 1 || kv.front().first != "values") {
                                throw std::runtime_error(where + "waves.period as an inline mapping must be "
                                                         "{values: [a, b, ...]}; got \"" + value +
                                                         "\". Use a period: block for linspace or range.");
                            }
                            const auto items = SplitInlineList(kv.front().second, where + "waves.period.values");
                            if (items.empty()) {
                                throw std::runtime_error(where + "waves.period.values list is empty");
                            }
                            for (size_t i = 0; i < items.size(); ++i) {
                                data.waves.period_values.push_back(ParseStrictDouble(
                                    items[i], where + "waves.period.values entry " + std::to_string(i + 1)));
                            }
                            data.waves.period = data.waves.period_values.front();
                            period_form_values = true;
                        }
                    } else if (in_period_block && key == "values" && value.empty()) {
                        // period:\n  values:\n    - a\n    - b
                        open_block_list(indent, [&](const PendingBlockList& list) {
                            if (list.items.empty()) {
                                throw std::runtime_error(Location(hydro_file_path, list.key_line) +
                                                         "waves.period.values has no values");
                            }
                            if (period_form_linspace || period_form_range) {
                                throw std::runtime_error(Location(hydro_file_path, list.key_line) + "waves.period: multiple forms specified (values + other)");
                            }
                            data.waves.period_values.clear();
                            for (size_t i = 0; i < list.items.size(); ++i) {
                                data.waves.period_values.push_back(ParseStrictDouble(
                                    list.items[i], Location(hydro_file_path, list.item_lines[i]) +
                                                       "waves.period.values entry " + std::to_string(i + 1)));
                            }
                            data.waves.period = data.waves.period_values.front();
                            period_form_values = true;
                        });
                    } else if (in_period_block && key == "values") {
                        // period:\n  values: [a, b, c]
                        const std::string where = Location(hydro_file_path, line_number);
                        const auto items = SplitInlineList(value, where + "waves.period.values");
                        if (items.empty()) {
                            throw std::runtime_error(where + "waves.period.values list is empty");
                        }
                        data.waves.period_values.clear();
                        for (size_t i = 0; i < items.size(); ++i) {
                            data.waves.period_values.push_back(ParseStrictDouble(
                                items[i], where + "waves.period.values entry " + std::to_string(i + 1)));
                        }
                        data.waves.period = data.waves.period_values.front();
                        if (period_form_linspace || period_form_range) {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "waves.period: multiple forms specified (values + other)");
                        }
                        period_form_values = true;
                    } else if (in_period_block && key == "linspace") {
                        // linspace: { start: a, stop: b, num: n }
                        auto kv = parse_inline_brace_kv(value);
                        double start = 0.0, stop = 0.0; int num = 0; bool hasS=false, hasE=false, hasN=false;
                        for (auto& p : kv) {
                            if (p.first == "start") { start = ParseDouble(p.second, 0.0); hasS = true; }
                            else if (p.first == "stop") { stop = ParseDouble(p.second, 0.0); hasE = true; }
                            else if (p.first == "num") {
                                num = ParseInt(p.second, 0);
                                hasN = true;
                            } else {
                                ThrowUnknownKey(hydro_file_path, line_number,
                                                "'hydrodynamics.waves.period.linspace." + p.first + "'", kLinspaceKeys);
                            }
                        }
                        if (!(hasS && hasE && hasN) || num < 2) {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "waves.period: invalid linspace (require start, stop, num>=2)");
                        }
                        if (static_cast<std::size_t>(num) > kMaxPeriodValues) {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "waves.period: linspace num " + std::to_string(num) +
                                                     " exceeds " + std::to_string(kMaxPeriodValues) + " periods");
                        }
                        if (period_form_values || period_form_range) {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "waves.period: multiple forms specified");
                        }
                        period_form_linspace = true;
                        data.waves.period_values.clear();
                        if (num == 2) {
                            data.waves.period_values.push_back(start);
                            data.waves.period_values.push_back(stop);
                        } else {
                            double step = (stop - start) / static_cast<double>(num - 1);
                            for (int k = 0; k < num; ++k) {
                                data.waves.period_values.push_back(start + step * static_cast<double>(k));
                            }
                        }
                        data.waves.period = data.waves.period_values.front();
                    } else if (in_period_block && key == "range") {
                        // range: { start: a, stop: b, step: s, inclusive: true }
                        auto kv = parse_inline_brace_kv(value);
                        double start = 0.0, stop = 0.0, step = 0.0; bool inclusive = true; bool hasS=false, hasE=false, hasStep=false;
                        for (auto& p : kv) {
                            if (p.first == "start") { start = ParseDouble(p.second, 0.0); hasS = true; }
                            else if (p.first == "stop") { stop = ParseDouble(p.second, 0.0); hasE = true; }
                            else if (p.first == "step") { step = ParseDouble(p.second, 0.0); hasStep = true; }
                            else if (p.first == "inclusive") { inclusive = ParseBool(p.second, true); }
                            else {
                                ThrowUnknownKey(hydro_file_path, line_number,
                                                "'hydrodynamics.waves.period.range." + p.first + "'", kRangeKeys);
                            }
                        }
                        if (!(hasS && hasE && hasStep) || step <= 0.0 || stop < start) {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "waves.period: invalid range (require start<=stop, step>0)");
                        }
                        if ((stop - start) / step > static_cast<double>(kMaxPeriodValues)) {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "waves.period: range gives more than " +
                                                     std::to_string(kMaxPeriodValues) + " periods");
                        }
                        if (period_form_values || period_form_linspace) {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "waves.period: multiple forms specified");
                        }
                        period_form_range = true;
                        data.waves.period_values.clear();
                        double t = start;
                        const double eps = 1e-9;
                        while (t < stop - eps) {
                            data.waves.period_values.push_back(t);
                            if (t + step == t || data.waves.period_values.size() > kMaxPeriodValues) {
                                // The step is lost in rounding at this magnitude, so t cannot reach stop.
                                throw std::runtime_error(Location(hydro_file_path, line_number) + "waves.period: range step does not advance from " +
                                                         std::to_string(t) + " in double precision");
                            }
                            t += step;
                        }
                        if (inclusive) {
                            if (data.waves.period_values.empty() ||
                                std::abs(data.waves.period_values.back() - stop) > eps) {
                                // Include stop (also the single period of start == stop).
                                data.waves.period_values.push_back(stop);
                            } else {
                                // if already at stop within eps, ensure exact stop
                                data.waves.period_values.back() = stop;
                            }
                        }
                        if (data.waves.period_values.size() > kMaxPeriodValues) {
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "waves.period: range gives more than " +
                                                     std::to_string(kMaxPeriodValues) + " periods");
                        }
                        if (data.waves.period_values.empty()) {
                            // Degenerate (start==stop and inclusive false) not allowed per rules
                            throw std::runtime_error(Location(hydro_file_path, line_number) + "waves.period: range produced no values");
                        }
                        data.waves.period = data.waves.period_values.front();
                    } else if (!in_period_block && key_lower == "direction") {
                        data.waves.direction = ParseDouble(value, 0.0);
                    } else if (!in_period_block && key_lower == "phase") {
                        data.waves.phase = ParseDouble(value, 0.0);
                    } else if (!in_period_block && key_lower == "spectrum") {
                        data.waves.spectrum = value;
                    } else if (!in_period_block && key_lower == "seed") {
                        data.waves.seed = ParseInt(value, data.waves.seed);
                    } else if (!in_period_block && (key_lower == "eta_file" || key_lower == "eta_file_path")) {
                        data.waves.eta_file = ResolvePath(value, hydro_file_path);
                    } else if (!in_period_block && key_lower == "method") {
                        data.waves.method = value;
                    } else if (!in_period_block && key_lower == "ramp_type") {
                        std::string shape = value;
                        std::transform(shape.begin(), shape.end(), shape.begin(), ::tolower);
                        if (shape != "linear" && shape != "cosine") {
                            throw std::runtime_error(Location(hydro_file_path, line_number) +
                                                     "waves.ramp_type must be 'linear' or 'cosine'; got \"" +
                                                     value + "\"");
                        }
                        data.waves.ramp_type = shape;
                    } else if (!in_period_block && key_lower == "ramp_duration") {
                        data.waves.ramp_duration = ParseDouble(value, 0.0);
                    } else if (!in_period_block && key_lower == "frequency_min") {
                        data.waves.frequency_min = ParseDouble(value, 0.0);
                    } else if (!in_period_block && key_lower == "frequency_max") {
                        data.waves.frequency_max = ParseDouble(value, 0.0);
                    } else if (!in_period_block && key_lower == "nfrequencies") {
                        data.waves.nfrequencies = ParseInt(value, data.waves.nfrequencies);
                    } else if (!in_period_block && key_lower == "gamma") {
                        data.waves.gamma = ParseDouble(value, 3.3);
                    } else if (!in_period_block && key_lower == "depth") {
                        data.waves.depth = ParseDouble(value, 0.0);
                    } else if (!in_period_block &&
                               (key_lower == "spreading" || key_lower == "discretization" ||
                                key_lower == "partitions") && !value.empty()) {
                        throw std::runtime_error(Location(hydro_file_path, line_number) + "'hydrodynamics.waves." +
                                                 key + "' must be a block: put its entries on the following "
                                                 "lines, indented by 6 spaces");
                    } else if (!in_period_block && key_lower == "spreading") {
                        in_waves_spreading = true;
                        in_waves_discretization = false;
                    } else if (!in_period_block && key_lower == "discretization") {
                        in_waves_discretization = true;
                        in_waves_spreading = false;
                    } else if (!in_period_block && key_lower == "partitions") {
                        in_waves_partitions = true;
                        in_waves_spreading = false;
                        in_waves_discretization = false;
                    } else if (in_period_block) {
                        ThrowUnknownKey(hydro_file_path, line_number, "'hydrodynamics.waves.period." + key + "'",
                                        kPeriodKeys);
                    } else {
                        ThrowUnknownKey(hydro_file_path, line_number, "'hydrodynamics.waves." + key + "'",
                                        kWavesKeys);
                    }
                } else if (in_moordyn && indent == 4) {
                    std::string key_lower = key;
                    std::transform(key_lower.begin(), key_lower.end(), key_lower.begin(), ::tolower);
                    if (key_lower == "enabled") {
                        data.moordyn_enabled = ParseBool(value, false);
                        moordyn_enabled_line = line_number;
                    } else if (key_lower == "input_file") {
                        data.moordyn_input_file = ResolvePath(value, hydro_file_path);
                    } else if (key_lower == "bodies" && value.empty()) {
                        // Block form: bodies: followed by "- body1" lines
                        open_block_list(indent, [&](const PendingBlockList& list) {
                            if (list.items.empty()) {
                                throw std::runtime_error(Location(hydro_file_path, list.key_line) +
                                                         "moordyn.bodies has no value; expected [body1, ...] "
                                                         "or '- body1' lines below the key");
                            }
                            for (size_t i = 0; i < list.items.size(); ++i) {
                                if (list.items[i].empty()) {
                                    throw std::runtime_error(Location(hydro_file_path, list.item_lines[i]) +
                                                             "moordyn.bodies entry is empty");
                                }
                                data.moordyn_body_names.push_back(list.items[i]);
                            }
                        });
                    } else if (key_lower == "bodies") {
                        // Inline list [body1, body2]
                        const std::string where = Location(hydro_file_path, line_number) + "moordyn.bodies";
                        const auto items = SplitInlineList(value, where);
                        for (size_t i = 0; i < items.size(); ++i) {
                            if (items[i].empty()) {
                                throw std::runtime_error(where + " entry " + std::to_string(i + 1) + " is empty");
                            }
                            data.moordyn_body_names.push_back(items[i]);
                        }
                    } else if (key_lower == "visualization_line_radius") {
                        data.moordyn_visualization_line_radius = ParseDouble(value, -1.0);
                    } else if (key_lower == "visualization_endpoint_radius") {
                        data.moordyn_visualization_endpoint_radius = ParseDouble(value, -1.0);
                    } else if (key_lower == "visualization_node_marker_radius") {
                        data.moordyn_visualization_node_marker_radius = ParseDouble(value, -1.0);
                    } else {
                        ThrowUnknownKey(hydro_file_path, line_number, "'hydrodynamics.moordyn." + key + "'",
                                        kMoorDynKeys);
                    }
                } else if (in_divergence && indent == 4) {
                    std::string key_lower = key;
                    std::transform(key_lower.begin(), key_lower.end(), key_lower.begin(), ::tolower);
                    if (key_lower == "enabled") {
                        data.divergence.enabled = ParseBool(value, true);
                        data.divergence.has_enabled = true;
                    } else if (key_lower == "max_roll_pitch") {
                        data.divergence.max_roll_pitch_deg = ParseDouble(value, 90.0);
                        data.divergence.has_max_roll_pitch = true;
                    } else if (key_lower == "max_position") {
                        data.divergence.max_position = ParseDouble(value, 200.0);
                        data.divergence.has_max_position = true;
                    } else if (key_lower == "max_velocity") {
                        data.divergence.max_velocity = ParseDouble(value, 20.0);
                        data.divergence.has_max_velocity = true;
                    } else if (key_lower == "max_angular_velocity") {
                        data.divergence.max_angular_velocity = ParseDouble(value, 5.0);
                        data.divergence.has_max_angular_velocity = true;
                    } else if (key_lower == "max_force") {
                        data.divergence.max_force = ParseDouble(value, 1.0e10);
                        data.divergence.has_max_force = true;
                    } else {
                        ThrowUnknownKey(hydro_file_path, line_number, "'hydrodynamics.divergence." + key + "'",
                                        kDivergenceKeys);
                    }
                } else {
                    // Admitted by the indentation rule above but read by no section.
                    throw std::runtime_error(Location(hydro_file_path, line_number) + "key '" + key +
                                             "' at an indentation of " + std::to_string(indent) +
                                             " spaces is not read here. Check the indentation (2 spaces per "
                                             "level) and the enclosing section.");
                }
            }
        }
            // Detect leaving the period block when indentation drops below the
            // period: key (a sibling at the same indent is handled in the waves
            // branch; "<=" here would close the block on its own opening line).
            if (in_period_block && indent < period_block_indent) {
                in_period_block = false;
            }
    }

    // A block list may run to the end of the file.
    finish_block_list();
    
    // Don't forget to add the last body
    if (in_body && !current_body.name.empty()) {
        data.bodies.push_back(current_body);
        explicit_hydrostatics_flags.push_back(body_had_hydrostatics_block);
    }

    // Save last partition if still building one
    if (in_waves_partition_item) {
        data.waves.partitions.push_back(current_partition);
    }

    if (data.current.enabled) {
        ValidateCurrentSettings(data.current, hydro_file_path);
    }
    
    // Finalize period block validation if it was started
    if (period_block_seen) {
        // Exactly one form or a scalar must have been provided
        int forms = 0;
        if (period_form_values) forms++;
        if (period_form_linspace) forms++;
        if (period_form_range) forms++;
        if (forms > 1) {
            throw std::runtime_error(Location(hydro_file_path, period_block_line) + "waves.period: multiple forms specified");
        }
        if (data.waves.period_values.empty()) {
            if (data.waves.period > 0.0) {
                data.waves.period_values.push_back(data.waves.period);
            } else {
                throw std::runtime_error(Location(hydro_file_path, period_block_line) + "waves.period: invalid or empty specification");
            }
        }
    } else {
        // If no structured values captured, ensure period_values mirrors scalar period
        if (data.waves.period_values.empty() && data.waves.period > 0.0) {
            data.waves.period_values.push_back(data.waves.period);
        }
    }

    // Apply amplitude to height if provided
    if (waves_amplitude_set) {
        const double derived_height = 2.0 * waves_amplitude;
        if (data.waves.height > 0.0) {
            const double eps = 1e-9;
            if (std::abs(data.waves.height - derived_height) > eps) {
                throw std::runtime_error("waves: both height and amplitude provided but inconsistent (expected height = 2*amplitude)");
            }
        } else {
            data.waves.height = derived_height;
        }
    }

    // Validation and helpful errors for regular waves
    {
        std::string type_lower = data.waves.type;
        std::transform(type_lower.begin(), type_lower.end(), type_lower.begin(), ::tolower);
        if (type_lower == "regular") {
            if (data.waves.height <= 0.0) {
                throw std::runtime_error("waves: regular requires wave height (use 'height' or 'h', or 'amplitude'/'a')");
            }
            bool has_period = (data.waves.period > 0.0) || !data.waves.period_values.empty();
            if (!has_period) {
                throw std::runtime_error("waves: regular requires wave period (use 'period' or shorthand 't', 'tp', or 'p')");
            }
        }
    }

    // Validate that we found the required sections
    if (!hydrodynamics_found) {
        throw std::runtime_error("No 'hydrodynamics:' section found in hydro file: " + hydro_file_path);
    }
    
    if (data.bodies.empty()) {
        LOG_WARNING("WARNING: No bodies found in hydro file: " << hydro_file_path);
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Legacy backward compatibility: map global nonlinear_hydrostatics flag
    // + bare mesh_file to per-body HydrostaticsSettings.
    // This is the single normalization point: all downstream code only ever
    // sees the normalized per-body HydrostaticsSettings.
    // ─────────────────────────────────────────────────────────────────────────
    if (data.nonlinear_hydrostatics) {
        bool any_explicit = false;
        for (size_t i = 0; i < data.bodies.size(); ++i) {
            if (i < explicit_hydrostatics_flags.size() && explicit_hydrostatics_flags[i]) {
                any_explicit = true;
            }
        }
        if (any_explicit) {
            LOG_WARNING(
                "WARNING: Both global 'nonlinear_hydrostatics' flag and "
                "per-body 'hydrostatics:' blocks are present. Per-body "
                "config takes precedence. The global flag is deprecated.");
        } else {
            LOG_WARNING(
                "WARNING: Global 'nonlinear_hydrostatics' flag is deprecated. "
                "Use per-body 'wetted_surface: calm_water' (or 'instantaneous' in "
                "waves) instead.");
        }
        for (size_t i = 0; i < data.bodies.size(); ++i) {
            bool has_explicit = ((i < explicit_hydrostatics_flags.size()) && explicit_hydrostatics_flags[i]) ||
                                ((i < wetted_surface_values.size()) && !wetted_surface_values[i].empty());
            if (has_explicit) continue;  // per-body config wins

            data.bodies[i].hydrostatics.model = HydrostaticsModel::kNonlinear;
            if (!data.bodies[i].mesh_file.empty()) {
                data.bodies[i].hydrostatics.mesh_file = data.bodies[i].mesh_file;
            }
        }
    }

    // wetted_surface selects the surface over which the static and incident-wave
    // pressure are integrated:
    //   mean          linear: BEM stiffness and BEM excitation on the mean hull
    //   calm_water    mesh buoyancy below z = 0 (same as hydrostatics: nonlinear)
    //   instantaneous mesh below the incident wave: nonlinear hydrostatics and
    //                 Froude-Krylov (docs/theory/NONLINEAR_FROUDE_KRYLOV.md)
    // In still water the calm-water and instantaneous surfaces coincide, so
    // instantaneous uses the cheaper calm-water integrator (same force).
    {
        std::string wave_type = data.waves.type;
        std::transform(wave_type.begin(), wave_type.end(), wave_type.begin(), ::tolower);
        std::string wave_method = data.waves.method;
        std::transform(wave_method.begin(), wave_method.end(), wave_method.begin(), ::tolower);
        const bool still_water = wave_type == "no_wave" || wave_type == "still_ci" || wave_type == "still";
        const bool eta_table = !data.waves.eta_file.empty() &&
                               (wave_method == "irf_convolution" || wave_method == "irf");

        for (size_t i = 0; i < data.bodies.size(); ++i) {
            auto& body = data.bodies[i];
            const std::string surface = i < wetted_surface_values.size() ? wetted_surface_values[i] : "";
            const bool hs_explicit = i < explicit_hydrostatics_flags.size() && explicit_hydrostatics_flags[i];
            const bool pressure_set = i < wave_pressure_flags.size() && wave_pressure_flags[i];

            if (!surface.empty() && hs_explicit) {
                throw std::runtime_error("body '" + body.name + "': set either wetted_surface or "
                                         "hydrostatics, not both. wetted_surface replaces hydrostatics "
                                         "(hydrostatics: nonlinear is wetted_surface: calm_water).");
            }
            if (pressure_set && surface != "instantaneous") {
                throw std::runtime_error("body '" + body.name + "': wave_pressure applies only to "
                                         "wetted_surface: instantaneous.");
            }

            if (surface == "mean") {
                body.hydrostatics.model = HydrostaticsModel::kLinear;
            } else if (surface == "calm_water") {
                body.hydrostatics.model = HydrostaticsModel::kNonlinear;
            } else if (surface == "instantaneous") {
                body.hydrostatics.model = HydrostaticsModel::kNonlinear;
                if (still_water) {
                    LOG_INFO("body '" << body.name << "': wetted_surface: instantaneous in still "
                             "water; the wave surface is z = 0, so the calm-water integrator is "
                             "used (same force).");
                } else if (eta_table) {
                    throw std::runtime_error("body '" + body.name + "': wetted_surface: instantaneous "
                                             "needs waves with discrete components. An eta table with "
                                             "waves.method: irf_convolution has none; omit waves.method "
                                             "for DFT eta import, or use wetted_surface: calm_water.");
                } else if (!body.include_excitation) {
                    throw std::runtime_error("body '" + body.name + "': wetted_surface: instantaneous "
                                             "needs include_excitation: true. The nonlinear force "
                                             "replaces only the linear Froude-Krylov part of the BEM "
                                             "excitation; diffraction still comes from the BEM data.");
                } else {
                    body.froude_krylov = FroudeKrylovModel::kNonlinear;
                }
            }
        }
    }

    // Body-level mesh_file is the canonical hull for all nonlinear models;
    // hydrostatics.mesh_file is still accepted. Downstream code reads
    // hydrostatics.mesh_file only.
    for (auto& body : data.bodies) {
        if (body.hydrostatics.model == HydrostaticsModel::kNonlinear && !body.mesh_file.empty()) {
            if (body.hydrostatics.mesh_file.empty()) {
                body.hydrostatics.mesh_file = body.mesh_file;
            } else if (body.hydrostatics.mesh_file != body.mesh_file) {
                throw std::runtime_error("body '" + body.name + "': mesh_file ('" + body.mesh_file +
                                         "') and hydrostatics.mesh_file ('" + body.hydrostatics.mesh_file +
                                         "') differ. Set the hull once, with the body-level mesh_file.");
            }
        }
    }
    
    // Checked here as well as in ValidateHydroConfig, so that the message has the line.
    if (const std::string problem = MoorDynInputProblem(data); !problem.empty()) {
        throw std::runtime_error(Location(hydro_file_path, moordyn_enabled_line) + problem);
    }
    try {
        ValidateHydroConfig(data);
    } catch (const std::exception& e) {
        throw std::runtime_error(hydro_file_path + ": " + e.what());
    }
    return data;
}

void ValidateHydroConfig(const YAMLHydroData& data) {
    // Fields that a campaign cell replaces after parsing must stay finite.
    const auto& w = data.waves;
    const std::pair<const char*, double> overridden[] = {
        {"waves.height", w.height}, {"waves.period", w.period}, {"waves.direction", w.direction}};
    for (const auto& [name, value] : overridden) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument(std::string("hydrodynamics.") + name + " is not finite");
        }
    }
    for (double v : w.period_values) {
        if (!std::isfinite(v)) throw std::invalid_argument("hydrodynamics.waves.period contains a non-finite value");
    }

    // A requested mooring needs its MoorDyn input; an empty input_file names the
    // hydro file's directory, not a file.
    if (const std::string problem = MoorDynInputProblem(data); !problem.empty()) {
        throw std::invalid_argument(problem);
    }

    // Enumerated settings: an unrecognised name is an error, not a default.
    auto require_one_of = [](const std::string& key, const std::string& value, const std::string& normalised,
                             std::initializer_list<const char*> valid, const char* listed) {
        for (const char* v : valid) {
            if (normalised == v) return;
        }
        throw std::invalid_argument("hydrodynamics." + key + " '" + value + "' is not supported; valid: " + listed);
    };
    std::string excitation;
    for (char c : data.excitation_method) {
        if (!std::isspace(static_cast<unsigned char>(c))) {
            excitation += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        }
    }
    require_one_of("excitation.method", data.excitation_method, excitation,
                   {"", "auto", "irf_convolution", "irf", "frequency_domain", "fd"},
                   "auto, irf_convolution (irf), frequency_domain (fd)");
    std::string radiation = data.radiation_method;
    std::transform(radiation.begin(), radiation.end(), radiation.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    require_one_of("radiation.method", data.radiation_method, radiation,
                   {"", "rirf_convolution", "state_space", "constant_coefficients"},
                   "rirf_convolution, state_space, constant_coefficients");
    const std::string& smoothing = data.radiation_kernel_processing.smoothing_type;
    require_one_of("radiation.smoothing.type", smoothing, smoothing, {"none", "moving_average", "sg"},
                   "none, moving_average, sg (Savitzky-Golay)");
}

}  // namespace seastack::hydro

