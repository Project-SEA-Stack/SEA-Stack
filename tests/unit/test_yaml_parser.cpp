/*********************************************************************
 * @file  test_yaml_parser.cpp
 * @brief Unit tests for the hand-rolled hydro YAML parser.
 *
 * Tests cover:
 *   1. Minimal valid regular-wave config
 *   2. Irregular wave with JONSWAP spectrum
 *   3. Body linear damping
 *   4. Radiation method selection (state_space, constant_coefficients)
 *   5. MoorDyn coupling section
 *   6. Empty file → error
 *   7. Missing wave section defaults
 *   8. Multi-body config
 *   9. Block-list forms (damping, moordyn.bodies, period.values), CRLF,
 *      loud errors for malformed lists, parse of every shipped hydro YAML
 *  10. wetted_surface (mean, calm_water, instantaneous), the v1.0.0
 *      hydrostatics forms it replaces, and their errors
 *********************************************************************/

#include <seastack/hydro/config/yaml_parser.h>
#include <seastack/hydro/config/hydro_config.h>

#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iostream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

using namespace seastack::hydro;

static constexpr double kTol = 1e-9;

/// Write a string to a temporary file (bytes written as-is) and return the path.
static std::string WriteTempYaml(const std::string& content, const std::string& suffix) {
    std::filesystem::path path =
        std::filesystem::temp_directory_path() /
        ("test_yaml_" + suffix + ".yaml");
    std::ofstream f(path, std::ios::binary);
    f << content;
    f.close();
    return path.string();
}

/// Best effort: on Windows another process (e.g. a virus scanner) may briefly
/// hold a freshly written temp file open. With SEASTACK_TEST_KEEP_YAML_DIR set,
/// each case file is first copied there, so the same inputs can be read by
/// another parser version.
static void CleanupFile(const std::string& path) {
    std::error_code ec;
    if (const char* keep = std::getenv("SEASTACK_TEST_KEEP_YAML_DIR")) {
        std::filesystem::copy_file(path, std::filesystem::path(keep) / std::filesystem::path(path).filename(),
                                   std::filesystem::copy_options::overwrite_existing, ec);
    }
    std::filesystem::remove(path, ec);
}

/// Like assert(), but also active in Release builds.
static void Check(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error("check failed: " + message);
    }
}

/// Parse `yaml` and require a std::runtime_error whose message contains every
/// string in `expected`. Returns the message.
static std::string ExpectParseError(const std::string& yaml, const std::string& suffix,
                                    std::initializer_list<std::string> expected) {
    auto path = WriteTempYaml(yaml, suffix);
    std::string message;
    bool threw = false;
    try {
        ReadHydroYAML(path);
    } catch (const std::runtime_error& e) {
        threw = true;
        message = e.what();
    }
    CleanupFile(path);
    Check(threw, suffix + ": expected a parse error");
    for (const auto& s : expected) {
        Check(message.find(s) != std::string::npos,
              suffix + ": error message \"" + message + "\" does not contain \"" + s + "\"");
    }
    return message;
}

static std::string Filename(const std::string& path) {
    return std::filesystem::path(path).filename().string();
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 1: Minimal valid regular-wave config
// ─────────────────────────────────────────────────────────────────────────────
static bool test_minimal_regular() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: sphere.h5
  waves:
    type: regular
    height: 2.0
    period: 8.0
)";
    auto path = WriteTempYaml(yaml, "regular");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    assert(data.bodies.size() == 1);
    assert(data.bodies[0].name == "body1");
    assert(Filename(data.bodies[0].h5_file) == "sphere.h5");
    assert(data.waves.type == "regular");
    assert(std::abs(data.waves.height - 2.0) < kTol);
    assert(std::abs(data.waves.period - 8.0) < kTol);

    std::cout << "  PASSED: test_minimal_regular\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 2: Irregular wave with JONSWAP
// ─────────────────────────────────────────────────────────────────────────────
static bool test_irregular_jonswap() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: buoy.h5
  waves:
    type: irregular
    height: 3.5
    period: 10.0
    spectrum: jonswap
    gamma: 2.5
    nfrequencies: 128
    seed: 99
)";
    auto path = WriteTempYaml(yaml, "irreg");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    assert(data.waves.type == "irregular");
    assert(std::abs(data.waves.height - 3.5) < kTol);
    assert(std::abs(data.waves.period - 10.0) < kTol);
    assert(data.waves.spectrum == "jonswap");
    assert(std::abs(data.waves.gamma - 2.5) < kTol);
    assert(data.waves.nfrequencies == 128);
    assert(data.waves.seed == 99);

    std::cout << "  PASSED: test_irregular_jonswap\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 3: Body linear damping
// ─────────────────────────────────────────────────────────────────────────────
static bool test_body_linear_damping() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: hull.h5
      linear_damping: [100, 200, 300, 0, 0, 0]
  waves:
    type: no_wave
)";
    auto path = WriteTempYaml(yaml, "damping");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    assert(data.bodies.size() == 1);
    assert(std::abs(data.bodies[0].linear_damping[0] - 100.0) < kTol);
    assert(std::abs(data.bodies[0].linear_damping[1] - 200.0) < kTol);
    assert(std::abs(data.bodies[0].linear_damping[2] - 300.0) < kTol);
    assert(std::abs(data.bodies[0].linear_damping[3]) < kTol);

    std::cout << "  PASSED: test_body_linear_damping\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 3b: Body quadratic damping
// ─────────────────────────────────────────────────────────────────────────────
static bool test_body_quadratic_damping() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: hull.h5
      linear_damping: [100, 200, 300, 0, 0, 0]
      quadratic_damping: [10, 20, 30, 40, 50, 60]
  waves:
    type: no_wave
)";
    auto path = WriteTempYaml(yaml, "qdamping");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    assert(data.bodies.size() == 1);
    assert(std::abs(data.bodies[0].linear_damping[0] - 100.0) < kTol);
    assert(std::abs(data.bodies[0].quadratic_damping[0] - 10.0) < kTol);
    assert(std::abs(data.bodies[0].quadratic_damping[1] - 20.0) < kTol);
    assert(std::abs(data.bodies[0].quadratic_damping[2] - 30.0) < kTol);
    assert(std::abs(data.bodies[0].quadratic_damping[3] - 40.0) < kTol);
    assert(std::abs(data.bodies[0].quadratic_damping[4] - 50.0) < kTol);
    assert(std::abs(data.bodies[0].quadratic_damping[5] - 60.0) < kTol);

    std::cout << "  PASSED: test_body_quadratic_damping\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 4: Radiation method = state_space
// ─────────────────────────────────────────────────────────────────────────────
static bool test_radiation_state_space() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: wec.h5
  waves:
    type: regular
    height: 1.0
    period: 6.0
  radiation:
    method: state_space
    state_space:
      max_order: 8
      r2_threshold: 0.99
)";
    auto path = WriteTempYaml(yaml, "ss");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    assert(data.radiation_method == "state_space");
    assert(data.ss_max_order == 8);
    assert(std::abs(data.ss_r2_threshold - 0.99) < kTol);

    std::cout << "  PASSED: test_radiation_state_space\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 4b: Radiation method = constant_coefficients (+ frequency_tolerance)
// ─────────────────────────────────────────────────────────────────────────────
static bool test_radiation_constant_coefficients() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: wec.h5
  waves:
    type: regular
    height: 1.0
    period: 6.0
  radiation:
    method: constant_coefficients
    frequency_tolerance: 2.5e-5
)";
    auto path = WriteTempYaml(yaml, "cc");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    if (data.radiation_method != "constant_coefficients") return false;
    if (std::abs(data.radiation_frequency_tolerance - 2.5e-5) > 1e-18) return false;

    // Omitted key keeps the default relative tolerance (1e-4).
    YAMLHydroData defaults;
    if (defaults.radiation_frequency_tolerance != 1e-4) return false;

    std::cout << "  PASSED: test_radiation_constant_coefficients\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 5: MoorDyn coupling section
// ─────────────────────────────────────────────────────────────────────────────
static bool test_moordyn_section() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: platform.h5
  waves:
    type: regular
    height: 1.0
    period: 8.0
  moordyn:
    enabled: true
    input_file: lines.txt
    bodies: [body1]
)";
    auto path = WriteTempYaml(yaml, "moordyn");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    assert(data.moordyn_enabled == true);
    assert(Filename(data.moordyn_input_file) == "lines.txt");
    assert(data.moordyn_body_names.size() == 1);
    assert(data.moordyn_body_names[0] == "body1");

    std::cout << "  PASSED: test_moordyn_section\n";
    return true;
}

static bool test_moordyn_visualization_radii() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: platform.h5
  waves:
    type: regular
    height: 1.0
    period: 8.0
  moordyn:
    enabled: true
    input_file: lines.txt
    bodies: [body1]
    visualization_line_radius: 0.02
    visualization_endpoint_radius: 0.07
    visualization_node_marker_radius: 0.03
)";
    auto path = WriteTempYaml(yaml, "moordyn_viz");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    assert(data.moordyn_visualization_line_radius == 0.02);
    assert(data.moordyn_visualization_endpoint_radius == 0.07);
    assert(data.moordyn_visualization_node_marker_radius == 0.03);

    std::cout << "  PASSED: test_moordyn_visualization_radii\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 6: Empty file → error
// ─────────────────────────────────────────────────────────────────────────────
static bool test_empty_file_error() {
    auto path = WriteTempYaml("", "empty");
    bool threw = false;
    try {
        ReadHydroYAML(path);
    } catch (const std::exception&) {
        threw = true;
    }
    CleanupFile(path);

    assert(threw);
    std::cout << "  PASSED: test_empty_file_error\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 7: Missing wave section → no error (defaults to no_wave)
// ─────────────────────────────────────────────────────────────────────────────
static bool test_missing_waves_defaults() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: data.h5
)";
    auto path = WriteTempYaml(yaml, "nowaves");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    assert(data.bodies.size() == 1);

    std::cout << "  PASSED: test_missing_waves_defaults\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 8: Multi-body config
// ─────────────────────────────────────────────────────────────────────────────
static bool test_multi_body() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: float.h5
    - name: body2
      h5_file: spar.h5
  waves:
    type: regular
    height: 1.5
    period: 7.0
)";
    auto path = WriteTempYaml(yaml, "multi");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    assert(data.bodies.size() == 2);
    assert(data.bodies[0].name == "body1");
    assert(data.bodies[1].name == "body2");
    assert(Filename(data.bodies[0].h5_file) == "float.h5");
    assert(Filename(data.bodies[1].h5_file) == "spar.h5");

    std::cout << "  PASSED: test_multi_body\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 9: Hull damping, inline vs block lists
// ─────────────────────────────────────────────────────────────────────────────
static const std::array<double, 6> kLinearB = {1.0e3, 2.5e3, 3.25e4, 4.0e5, 5.0e5, 6.0e2};
static const std::array<double, 6> kQuadB = {10.0, 20.0, 30.0, 40.0, 50.0, 60.0};

static void CheckDamping(const YAMLHydroData& data, const std::string& label) {
    Check(data.bodies.size() == 1, label + ": one body");
    for (size_t i = 0; i < 6; ++i) {
        Check(data.bodies[0].linear_damping[i] == kLinearB[i], label + ": linear_damping[" + std::to_string(i) + "]");
        Check(data.bodies[0].quadratic_damping[i] == kQuadB[i],
              label + ": quadratic_damping[" + std::to_string(i) + "]");
    }
}

static const char* kDampingInlineYaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: hull.h5
      linear_damping: [1.0e3, 2.5e3, 3.25e4, 4.0e5, 5.0e5, 6.0e2]
      quadratic_damping: [10, 20, 30, 40, 50, 60]
  waves:
    type: no_wave
)";

// Block form with comments, blank lines, inline comments, quotes, and items
// at the key's own indentation (all valid YAML).
static const char* kDampingBlockYaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: hull.h5
      linear_damping:   # [surge, sway, heave, roll, pitch, yaw]
        - 1.0e3      # surge

        - 2.5e3
        # heave next
        - 3.25e4
        - 4.0e5
        - "5.0e5"
        - 6.0e2
      quadratic_damping:
      - 10
      - 20
      - 30
      - 40
      - 50
      - 60
  waves:
    type: no_wave
)";

static bool test_damping_inline_and_block_identical() {
    auto inline_path = WriteTempYaml(kDampingInlineYaml, "damp_inline");
    auto inline_data = ReadHydroYAML(inline_path);
    CleanupFile(inline_path);
    CheckDamping(inline_data, "inline");

    auto block_path = WriteTempYaml(kDampingBlockYaml, "damp_block");
    auto block_data = ReadHydroYAML(block_path);
    CleanupFile(block_path);
    CheckDamping(block_data, "block");

    Check(inline_data.bodies[0].linear_damping == block_data.bodies[0].linear_damping, "linear identical");
    Check(inline_data.bodies[0].quadratic_damping == block_data.bodies[0].quadratic_damping, "quadratic identical");
    Check(block_data.waves.type == "no_wave", "keys after the block list still parsed");

    std::cout << "  PASSED: test_damping_inline_and_block_identical\n";
    return true;
}

static std::string ToCrlf(const std::string& lf) {
    std::string out;
    for (char c : lf) {
        if (c == '\n') out += '\r';
        out += c;
    }
    return out;
}

static bool test_damping_crlf() {
    auto inline_path = WriteTempYaml(ToCrlf(kDampingInlineYaml), "damp_inline_crlf");
    auto inline_data = ReadHydroYAML(inline_path);
    CleanupFile(inline_path);
    CheckDamping(inline_data, "inline CRLF");

    auto block_path = WriteTempYaml(ToCrlf(kDampingBlockYaml), "damp_block_crlf");
    auto block_data = ReadHydroYAML(block_path);
    CleanupFile(block_path);
    CheckDamping(block_data, "block CRLF");

    std::cout << "  PASSED: test_damping_crlf\n";
    return true;
}

static bool test_damping_block_multi_body() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: float
      h5_file: rm3.h5
      linear_damping:
        - 0
        - 0
        - 1.5e5
        - 0
        - 0
        - 0
    - name: spar
      h5_file: rm3.h5
  waves:
    type: no_wave
)";
    auto path = WriteTempYaml(yaml, "damp_multi");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    Check(data.bodies.size() == 2, "two bodies");
    Check(data.bodies[0].linear_damping[2] == 1.5e5, "float heave damping");
    for (double c : data.bodies[1].linear_damping) {
        Check(c == 0.0, "spar has no damping");
    }
    std::cout << "  PASSED: test_damping_block_multi_body\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 10: Malformed damping lists throw with file, body, and line
// ─────────────────────────────────────────────────────────────────────────────
static bool test_damping_errors() {
    // Block list with 5 values (key on line 6).
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: hull.h5
      linear_damping:
        - 1
        - 2
        - 3
        - 4
        - 5
  waves:
    type: no_wave
)", "err_block_count", {"test_yaml_err_block_count.yaml:6:", "body 'body1': linear_damping", "has 5 values; expected 6",
                       "[surge, sway, heave, roll, pitch, yaw]"});

    // Inline list with 7 values.
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
      linear_damping: [1, 2, 3, 4, 5, 6, 7]
)", "err_inline_count", {"test_yaml_err_inline_count.yaml:5:", "body 'body1': linear_damping", "has 7 values"});

    // Non-numeric block item (line 10).
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
      h5_file: hull.h5
      linear_damping:
        - 1
        - 2
        - 3
        - 4e5x
        - 5
        - 6
)", "err_block_nan", {"test_yaml_err_block_nan.yaml:10:", "body 'body1': linear_damping entry 4", "\"4e5x\"",
                     "not a finite number"});

    // Non-numeric inline item.
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
      quadratic_damping: [1, 2, abc, 4, 5, 6]
)", "err_inline_nan", {"test_yaml_err_inline_nan.yaml:5:", "body 'body1': quadratic_damping entry 3", "\"abc\""});

    // Empty inline entry.
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
      linear_damping: [1, 2, , 4, 5, 6]
)", "err_inline_empty_entry", {":5:", "linear_damping entry 3 is empty"});

    // Empty key, no items, followed by another body key.
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
      linear_damping:
      h5_file: hull.h5
)", "err_empty_key", {"test_yaml_err_empty_key.yaml:5:", "body 'body1': linear_damping has no value"});

    // Empty key at end of file.
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
      quadratic_damping:
)", "err_empty_key_eof", {":5:", "body 'body1': quadratic_damping has no value"});

    // Unterminated inline list (multi-line flow lists are not supported).
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
      linear_damping: [1, 2, 3,
                       4, 5, 6]
)", "err_unterminated", {"test_yaml_err_unterminated.yaml:5:", "body 'body1': linear_damping",
                        "unterminated inline list"});

    // Scalar instead of a list.
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
      linear_damping: 1000
)", "err_scalar", {":5:", "must be an inline list"});

    // Quadratic block form with a wrong count, second body.
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
    - name: body2
      quadratic_damping:
        - 1
        - 2
        - 3
        - 4
        - 5
        - 6
        - 7
)", "err_quad_block_count", {":6:", "body 'body2': quadratic_damping has 7 values"});

    std::cout << "  PASSED: test_damping_errors\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 11: Other block lists and list guards
// ─────────────────────────────────────────────────────────────────────────────
static bool test_moordyn_bodies_block() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
    - name: body2
  moordyn:
    enabled: true
    input_file: lines.txt
    bodies:
      - body1
      - body2   # spar
    visualization_line_radius: 0.02
)";
    auto path = WriteTempYaml(yaml, "moordyn_block");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);

    Check(data.moordyn_body_names.size() == 2, "two moordyn bodies");
    Check(data.moordyn_body_names[0] == "body1" && data.moordyn_body_names[1] == "body2", "moordyn body names");
    Check(data.moordyn_visualization_line_radius == 0.02, "key after the block list still parsed");
    std::cout << "  PASSED: test_moordyn_bodies_block\n";
    return true;
}

static bool test_period_list_forms() {
    std::string block_yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
  waves:
    type: regular
    height: 1.0
    period:
      values:
        - 6.0
        - 7.5
        - 9.0
    direction: 30.0
)";
    auto path = WriteTempYaml(block_yaml, "period_block");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);
    Check(data.waves.period_values == std::vector<double>({6.0, 7.5, 9.0}), "period block values");
    Check(data.waves.period == 6.0, "period = first value");
    Check(data.waves.direction == 30.0, "waves key right after the period block is parsed");

    std::string inline_yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
  waves:
    type: regular
    height: 1.0
    period: [6.0, 7.5, 9.0]
)";
    path = WriteTempYaml(inline_yaml, "period_inline");
    data = ReadHydroYAML(path);
    CleanupFile(path);
    Check(data.waves.period_values == std::vector<double>({6.0, 7.5, 9.0}), "period inline values");

    std::string linspace_yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
  waves:
    type: regular
    height: 1.0
    period:
      linspace: { start: 6.0, stop: 9.0, num: 4 }
)";
    path = WriteTempYaml(linspace_yaml, "period_linspace");
    data = ReadHydroYAML(path);
    CleanupFile(path);
    Check(data.waves.period_values.size() == 4, "period linspace count");
    Check(std::abs(data.waves.period_values[1] - 7.0) < kTol && std::abs(data.waves.period_values[3] - 9.0) < kTol,
          "period linspace values");

    // An inclusive range whose start equals its stop is one period (it crashed before).
    path = WriteTempYaml("hydrodynamics:\n  bodies:\n    - name: body1\n  waves:\n    type: regular\n    height: 1.0\n"
                         "    period:\n      range: { start: 8, stop: 8, step: 1, inclusive: true }\n",
                         "period_range_single");
    data = ReadHydroYAML(path);
    CleanupFile(path);
    Check(data.waves.period_values == std::vector<double>({8.0}), "inclusive range with start == stop: one period");

    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
  waves:
    type: regular
    height: 1.0
    period:
      values: [6.0, seven, 9.0]
)", "period_bad_value", {":9:", "waves.period.values entry 2", "\"seven\""});

    std::cout << "  PASSED: test_period_list_forms\n";
    return true;
}

static bool test_unsupported_list_items_error() {
    // Block list under a key that does not accept one.
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
      mesh_file:
        - hull.obj
)", "err_unknown_list", {"test_yaml_err_unknown_list.yaml:6:", "unexpected YAML list item", "under 'mesh_file'"});

    // Body item that does not start with "- name".
    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - h5_file: hull.h5
      name: body1
)", "err_body_without_name", {":4:", "must start with '- name: <name>'"});

    std::cout << "  PASSED: test_unsupported_list_items_error\n";
    return true;
}

static bool test_hydrostatics_inline_and_model_check() {
    std::string yaml = R"(
hydrodynamics:
  bodies:
    - name: body1
      hydrostatics: { model: nonlinear, mesh_file: hull.obj }
)";
    auto path = WriteTempYaml(yaml, "hs_inline");
    auto data = ReadHydroYAML(path);
    CleanupFile(path);
    Check(data.bodies[0].hydrostatics.model == HydrostaticsModel::kNonlinear, "inline hydrostatics model");
    Check(Filename(data.bodies[0].hydrostatics.mesh_file) == "hull.obj", "inline hydrostatics mesh_file");

    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: body1
      hydrostatics:
        model: nonlinar
        mesh_file: hull.obj
)", "err_hs_model", {":6:", "hydrostatics.model must be 'linear' or 'nonlinear'", "\"nonlinar\""});

    std::cout << "  PASSED: test_hydrostatics_inline_and_model_check\n";
    return true;
}

// U10 (docs/theory/NONLINEAR_FROUDE_KRYLOV.md, section 7): the body-level
// wetted_surface key, the v1.0.0 hydrostatics forms it replaces, and their
// error cases.
static bool test_wetted_surface_keys() {
    auto parse = [](const std::string& yaml, const std::string& name) {
        auto path = WriteTempYaml(yaml, name);
        auto data = ReadHydroYAML(path);
        CleanupFile(path);
        return data;
    };
    const std::string regular_waves = R"(  waves:
    type: regular
    height: 1.0
    period: 8.0
)";

    auto data = parse(R"(
hydrodynamics:
  bodies:
    - name: float
      mesh_file: hull.obj
      wetted_surface: instantaneous
      wave_pressure: long_wave
    - name: calm
      mesh_file: hull.obj
      wetted_surface: calm_water
    - name: spar
      mesh_file: spar.obj
      wetted_surface: mean
    - name: unset
)" + regular_waves, "ws_values");
    Check(data.bodies[0].hydrostatics.model == HydrostaticsModel::kNonlinear, "instantaneous -> nonlinear hydrostatics");
    Check(data.bodies[0].froude_krylov == FroudeKrylovModel::kNonlinear, "instantaneous -> nonlinear FK");
    Check(data.bodies[0].froude_krylov_pressure == FroudeKrylovPressureModel::kHydrostatic,
          "wave_pressure: long_wave");
    Check(Filename(data.bodies[0].hydrostatics.mesh_file) == "hull.obj", "body mesh_file used for instantaneous");
    Check(data.bodies[1].hydrostatics.model == HydrostaticsModel::kNonlinear, "calm_water -> nonlinear hydrostatics");
    Check(data.bodies[1].froude_krylov == FroudeKrylovModel::kLinear, "calm_water -> linear FK");
    Check(Filename(data.bodies[1].hydrostatics.mesh_file) == "hull.obj", "body mesh_file used for calm_water");
    Check(data.bodies[2].hydrostatics.model == HydrostaticsModel::kLinear, "mean -> linear hydrostatics");
    Check(data.bodies[2].hydrostatics.mesh_file.empty(), "mean body keeps no hydrostatics mesh");
    Check(data.bodies[3].hydrostatics.model == HydrostaticsModel::kLinear, "unset -> linear hydrostatics");
    Check(data.bodies[3].froude_krylov == FroudeKrylovModel::kLinear, "unset -> linear FK");
    Check(data.bodies[3].froude_krylov_pressure == FroudeKrylovPressureModel::kAiryWheeler,
          "wave_pressure defaults to airy_wheeler");

    // The v1.0.0 forms mean calm_water, in waves too.
    data = parse(R"(
hydrodynamics:
  bodies:
    - name: scalar
      mesh_file: hull.obj
      hydrostatics: nonlinear
    - name: block
      mesh_file: hull.obj
      hydrostatics:
        model: nonlinear
        mesh_file: hull.obj
    - name: inline
      hydrostatics: { model: nonlinear, mesh_file: hull.obj }
)" + regular_waves, "ws_legacy_forms");
    for (const auto& body : data.bodies) {
        Check(body.hydrostatics.model == HydrostaticsModel::kNonlinear, body.name + ": v1.0.0 form -> nonlinear");
        Check(body.froude_krylov == FroudeKrylovModel::kLinear, body.name + ": v1.0.0 form -> calm_water");
        Check(Filename(body.hydrostatics.mesh_file) == "hull.obj", body.name + ": mesh_file");
    }

    // Deprecated global flag: calm_water, except where a body sets wetted_surface.
    data = parse(R"(
hydrodynamics:
  nonlinear_hydrostatics: true
  bodies:
    - name: legacy
      mesh_file: hull.obj
    - name: new
      mesh_file: hull.obj
      wetted_surface: mean
)" + regular_waves, "ws_global_flag");
    Check(data.bodies[0].hydrostatics.model == HydrostaticsModel::kNonlinear, "global flag -> nonlinear");
    Check(data.bodies[0].froude_krylov == FroudeKrylovModel::kLinear, "global flag -> calm_water");
    Check(data.bodies[1].hydrostatics.model == HydrostaticsModel::kLinear, "wetted_surface wins over global flag");

    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: float
      mesh_file: hull.obj
      hydrostatics:
        model: nonlinear
        mesh_file: other.obj
)", "err_ws_mesh_conflict", {"body 'float'", "differ", "body-level mesh_file"});

    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: float
      wetted_surface: instantanous
)", "err_ws_value", {":5:", "wetted_surface must be 'mean', 'calm_water' or 'instantaneous'",
                     "\"instantanous\""});

    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: float
      mesh_file: hull.obj
      hydrostatics: nonlinear
      wetted_surface: instantaneous
)", "err_ws_both_keys", {"body 'float'", "set either wetted_surface or hydrostatics"});

    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: float
      wave_pressure: wheeler
)", "err_wave_pressure_value", {":5:", "wave_pressure must be 'airy_wheeler' or 'long_wave'", "\"wheeler\""});

    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: float
      mesh_file: hull.obj
      wetted_surface: calm_water
      wave_pressure: long_wave
)", "err_wave_pressure_unused", {"body 'float'", "wave_pressure applies only to wetted_surface: instantaneous"});

    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: float
      froude_krylov: nonlinear
)", "err_removed_fk_key", {":5:", "'froude_krylov' is not a hydro YAML key", "wetted_surface: instantaneous"});

    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: float
      froude_krylov_pressure: hydrostatic
)", "err_removed_fk_pressure_key", {":5:", "'froude_krylov_pressure' is not a hydro YAML key", "wave_pressure"});

    ExpectParseError(R"(
hydrodynamics:
  bodies:
    - name: float
      hydrostatics: nonlinar
)", "err_hs_scalar_value", {":5:", "hydrostatics.model must be 'linear' or 'nonlinear'"});

    std::cout << "  PASSED: test_wetted_surface_keys\n";
    return true;
}

// wetted_surface: instantaneous needs waves with discrete components and BEM
// excitation. In still water it uses the calm-water integrator (same force).
static bool test_wetted_surface_waves() {
    auto parse = [](const std::string& yaml, const std::string& name) {
        auto path = WriteTempYaml(yaml, name);
        auto data = ReadHydroYAML(path);
        CleanupFile(path);
        return data;
    };
    const std::string body = R"(
hydrodynamics:
  bodies:
    - name: float
      mesh_file: hull.obj
      wetted_surface: instantaneous
)";
    const std::string eta_table = R"(  waves:
    type: irregular
    eta_file: eta.txt
    method: irf_convolution
)";

    auto data = parse(body + R"(  waves:
    type: irregular
    spectrum: jonswap
    height: 2.0
    period: 8.0
)", "ws_irregular");
    Check(data.bodies[0].froude_krylov == FroudeKrylovModel::kNonlinear, "instantaneous in irregular waves");

    data = parse(body, "ws_no_waves");
    Check(data.bodies[0].hydrostatics.model == HydrostaticsModel::kNonlinear, "instantaneous, no waves -> nonlinear");
    Check(data.bodies[0].froude_krylov == FroudeKrylovModel::kLinear, "instantaneous, no waves -> calm-water path");

    data = parse(body + "  waves:\n    type: still\n", "ws_still");
    Check(data.bodies[0].froude_krylov == FroudeKrylovModel::kLinear, "instantaneous, still water -> calm-water path");

    ExpectParseError(body + eta_table, "err_ws_eta_table",
                     {"body 'float'", "needs waves with discrete components", "wetted_surface: calm_water"});

    ExpectParseError(body + "      include_excitation: false\n" + R"(  waves:
    type: regular
    height: 1.0
    period: 8.0
)", "err_ws_no_excitation", {"body 'float'", "include_excitation: true"});

    // calm_water does not evaluate the wave, so an eta table is accepted.
    data = parse(R"(
hydrodynamics:
  bodies:
    - name: float
      mesh_file: hull.obj
      wetted_surface: calm_water
)" + eta_table, "ws_calm_eta_table");
    Check(data.bodies[0].hydrostatics.model == HydrostaticsModel::kNonlinear, "calm_water with eta table");
    Check(data.bodies[0].froude_krylov == FroudeKrylovModel::kLinear, "calm_water with eta table -> linear FK");

    std::cout << "  PASSED: test_wetted_surface_waves\n";
    return true;
}

// Test 11b: Settings validated in v1.1.1: ramp_type, radiation truncation_time,
// state_space r2_threshold and the per-body include_* switches.
static std::string HydroYaml(const std::string& waves_extra, const std::string& radiation,
                             const std::string& body_extra = "") {
    return "hydrodynamics:\n"
           "  bodies:\n"
           "    - name: body1\n"
           "      h5_file: wec.h5\n" +
           body_extra +
           "  waves:\n"
           "    type: regular\n"
           "    height: 1.0\n"
           "    period: 6.0\n" +
           waves_extra + radiation;
}

static bool test_v111_setting_validation() {
    auto parse = [](const std::string& yaml, const std::string& suffix) {
        auto path = WriteTempYaml(yaml, suffix);
        auto data = ReadHydroYAML(path);
        CleanupFile(path);
        return data;
    };

    // ramp_type: omitted = empty (per-method default); explicit values lower-cased.
    Check(parse(HydroYaml("", ""), "ramp_omitted").waves.ramp_type.empty(), "ramp_type omitted -> empty");
    Check(parse(HydroYaml("    ramp_type: Cosine\n", ""), "ramp_cos").waves.ramp_type == "cosine",
          "ramp_type Cosine -> cosine");
    Check(parse(HydroYaml("    ramp_type: linear\n", ""), "ramp_lin").waves.ramp_type == "linear",
          "ramp_type linear");
    ExpectParseError(HydroYaml("    ramp_type: tanh\n", ""), "ramp_bad",
                     {"waves.ramp_type must be 'linear' or 'cosine'", "tanh", ".yaml:9: "});

    // radiation.truncation_time: finite and >= 0.
    const std::string rad = "  radiation:\n    truncation_time: ";
    Check(std::abs(parse(HydroYaml("", rad + "12.5\n"), "trunc_ok").radiation_truncation_time - 12.5) < kTol,
          "truncation_time 12.5");
    ExpectParseError(HydroYaml("", rad + "-1\n"), "trunc_neg", {"radiation.truncation_time", "must be >= 0"});
    ExpectParseError(HydroYaml("", rad + "abc\n"), "trunc_nan", {"radiation.truncation_time", "not a finite number"});

    // state_space.r2_threshold: (0, 1].
    const std::string ss = "  radiation:\n    method: state_space\n    state_space:\n      r2_threshold: ";
    Check(std::abs(parse(HydroYaml("", ss + "1.0\n"), "r2_one").ss_r2_threshold - 1.0) < kTol, "r2_threshold 1.0");
    for (const char* bad : {"0", "-0.5", "1.01", "nan", "x"}) {
        ExpectParseError(HydroYaml("", ss + bad + "\n"), std::string("r2_bad_") + (bad[0] == '-' ? "neg" : bad),
                         {"radiation.state_space.r2_threshold"});
    }

    // include_* switches: booleans only (false is rejected later, at setup).
    auto body = parse(HydroYaml("", "", "      include_radiation: false\n      include_excitation: no\n"), "incl");
    Check(!body.bodies[0].include_radiation && !body.bodies[0].include_excitation, "include_* false parsed");
    ExpectParseError(HydroYaml("", "", "      include_radiation: maybe\n"), "incl_bad",
                     {"body 'body1': include_radiation must be true or false", "maybe"});

    std::cout << "  PASSED: test_v111_setting_validation\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 11c: Strict keys. Every entry under hydrodynamics: is read or rejected
// with its file and line; nothing is skipped silently.
// ─────────────────────────────────────────────────────────────────────────────

/// A valid file with one regular wave; `waves` and `tail` are inserted verbatim.
static std::string StrictYaml(const std::string& waves, const std::string& tail = "") {
    return "hydrodynamics:\n"
           "  bodies:\n"
           "    - name: body1\n"
           "      h5_file: wec.h5\n"
           "  waves:\n"
           "    type: regular\n"
           "    height: 2.0\n"
           "    period: 8.0\n" +
           waves + tail;
}

static bool test_strict_unknown_keys() {
    struct Case {
        const char* name;
        std::string yaml;
        std::vector<std::string> expected;
    };
    const std::string body = "hydrodynamics:\n  bodies:\n    - name: body1\n      h5_file: wec.h5\n";
    const std::vector<Case> cases = {
        // Root and top level
        {"root_misspelt", "hydrodynamic:\n  bodies:\n", {".yaml:1:", "unknown top-level key 'hydrodynamic'"}},
        {"root_extra", StrictYaml("", "simulation:\n  end_time: 10\n"), {".yaml:9:", "unknown top-level key 'simulation'"}},
        {"root_indented_first", "  waves:\n    type: regular\nhydrodynamics:\n", {".yaml:1:", "before 'hydrodynamics:'"}},
        {"root_text", "hydrodynamics:\nnot a key\n", {".yaml:2:", "unexpected top-level line"}},
        // Sections
        {"section_wavez", body + "  wavez:\n    type: regular\n", {".yaml:5:", "'hydrodynamics.wavez'", "Valid keys here: bodies, waves"}},
        {"section_radiaton", StrictYaml("", "  radiaton:\n    method: state_space\n"), {".yaml:9:", "'hydrodynamics.radiaton'"}},
        {"section_scalar", body + "  waves: regular\n", {".yaml:5:", "'hydrodynamics.waves' must be a block"}},
        {"global_misspelt", StrictYaml("", "  radiation_methd: state_space\n"), {".yaml:9:", "'hydrodynamics.radiation_methd'"}},
        // Wave keys (silently defaulted before)
        {"waves_directon", StrictYaml("    directon: 30\n"), {".yaml:9:", "'hydrodynamics.waves.directon'"}},
        {"waves_heigth", body + "  waves:\n    type: regular\n    heigth: 2.0\n", {".yaml:7:", "'hydrodynamics.waves.heigth'"}},
        {"waves_misplaced", StrictYaml("      depth: 50\n"), {".yaml:9:", "key 'depth' is not expected at an indentation of 6 spaces in hydrodynamics.waves"}},
        {"waves_spreading_scalar", StrictYaml("    spreading: cos2s\n"), {".yaml:9:", "'hydrodynamics.waves.spreading' must be a block"}},
        {"waves_spreading_key", StrictYaml("    spreading:\n      typ: cos2s\n"), {".yaml:10:", "'hydrodynamics.waves.spreading.typ'"}},
        {"waves_discretization_key", StrictYaml("    discretization:\n      n_omgea: 64\n"), {".yaml:10:", "'hydrodynamics.waves.discretization.n_omgea'"}},
        {"waves_partition_first", StrictYaml("    partitions:\n      - spectrm: jonswap\n"), {".yaml:10:", "'hydrodynamics.waves.partitions[1].spectrm'"}},
        {"waves_partition_key", StrictYaml("    partitions:\n      - spectrum: jonswap\n        hss: 1.0\n"), {".yaml:11:", "'hydrodynamics.waves.partitions[1].hss'"}},
        {"waves_partition_spreading", StrictYaml("    partitions:\n      - spectrum: jonswap\n        spreading:\n          ss: 4\n"), {".yaml:12:", "'hydrodynamics.waves.partitions[1].spreading.ss'"}},
        {"period_block_key", body + "  waves:\n    type: regular\n    height: 2.0\n    period:\n      valuse: [6, 7]\n", {".yaml:9:", "'hydrodynamics.waves.period.valuse'"}},
        {"period_linspace_key", body + "  waves:\n    type: regular\n    height: 2.0\n    period:\n      linspace: { start: 6, stop: 9, nmu: 4 }\n", {".yaml:9:", "'hydrodynamics.waves.period.linspace.nmu'"}},
        {"period_range_key", body + "  waves:\n    type: regular\n    height: 2.0\n    period:\n      range: { start: 6, stop: 9, stpe: 1 }\n", {".yaml:9:", "'hydrodynamics.waves.period.range.stpe'"}},
        // Finite ranges that cannot finish: the step is lost in rounding, or too many periods.
        {"period_range_no_progress", body + "  waves:\n    type: regular\n    height: 2.0\n    period:\n      range: { start: 1e17, stop: 1.0000000000000002e17, step: 1 }\n", {"range step does not advance"}},
        {"period_range_endpoint_over_limit", body + "  waves:\n    type: regular\n    height: 2.0\n    period:\n      range: { start: 6, stop: 100006, step: 1, inclusive: true }\n", {".yaml:", "more than 100000 periods"}},
        {"period_range_too_many", body + "  waves:\n    type: regular\n    height: 2.0\n    period:\n      range: { start: 0, stop: 1000, step: 1e-9 }\n", {"more than 100000 periods"}},
        {"period_linspace_too_many", body + "  waves:\n    type: regular\n    height: 2.0\n    period:\n      linspace: { start: 1, stop: 2, num: 200000 }\n", {"exceeds 100000 periods"}},
        // Other sections
        {"excitation_key", StrictYaml("", "  excitation:\n    truncation_tim: 20\n"), {".yaml:10:", "'hydrodynamics.excitation.truncation_tim'"}},
        {"radiation_key", StrictYaml("", "  radiation:\n    metod: state_space\n"), {".yaml:10:", "'hydrodynamics.radiation.metod'"}},
        {"radiation_state_space_scalar", StrictYaml("", "  radiation:\n    state_space: on\n"), {".yaml:10:", "'hydrodynamics.radiation.state_space' must be a block"}},
        {"smoothing_key", StrictYaml("", "  radiation:\n    smoothing:\n      window_lenght: 51\n"), {".yaml:11:", "'hydrodynamics.radiation.smoothing.window_lenght'"}},
        {"taper_key", StrictYaml("", "  radiation:\n    taper:\n      start_percnt: 0.8\n"), {".yaml:11:", "'hydrodynamics.radiation.taper.start_percnt'"}},
        {"diagnostics_key", StrictYaml("", "  radiation:\n    diagnostics:\n      export_cvs: true\n"), {".yaml:11:", "'hydrodynamics.radiation.diagnostics.export_cvs'"}},
        {"state_space_key", StrictYaml("", "  radiation:\n    state_space:\n      max_ordr: 6\n"), {".yaml:11:", "'hydrodynamics.radiation.state_space.max_ordr'"}},
        {"moordyn_key", StrictYaml("", "  moordyn:\n    input_fle: lines.txt\n"), {".yaml:10:", "'hydrodynamics.moordyn.input_fle'"}},
        {"divergence_key", StrictYaml("", "  divergence:\n    max_forc: 1e9\n"), {".yaml:10:", "'hydrodynamics.divergence.max_forc'"}},
        // Bodies
        {"body_key", "hydrodynamics:\n  bodies:\n    - name: body1\n      h5_fle: wec.h5\n", {".yaml:4:", "unknown key 'h5_fle' in body 'body1'"}},
        {"body_misplaced", "hydrodynamics:\n  bodies:\n    - name: body1\n        h5_file: wec.h5\n", {".yaml:4:", "key 'h5_file' is not expected at an indentation of 8 spaces in body 'body1'"}},
        {"body_hydrostatics_key", "hydrodynamics:\n  bodies:\n    - name: body1\n      hydrostatics:\n        mesh_fle: hull.obj\n", {".yaml:5:", "'hydrostatics.mesh_fle' in body 'body1'"}},
        {"body_hydrostatics_inline", "hydrodynamics:\n  bodies:\n    - name: body1\n      hydrostatics: { model: nonlinear, mesh: hull.obj }\n", {".yaml:4:", "'hydrostatics.mesh' in body 'body1'"}},
        {"line_without_colon", body + "  waves:\n    regular\n", {".yaml:6:", "cannot read \"regular\" in hydrodynamics.waves"}},
        // Block keys given a scalar value, a repeated or scalar root, and a method given twice
        {"radiation_taper_scalar", StrictYaml("", "  radiation:\n    taper: true\n"), {".yaml:10:", "'hydrodynamics.radiation.taper' must be a block"}},
        {"radiation_diagnostics_scalar", StrictYaml("", "  radiation:\n    diagnostics: true\n"), {".yaml:10:", "'hydrodynamics.radiation.diagnostics' must be a block"}},
        {"partition_spreading_scalar", StrictYaml("    partitions:\n      - spectrum: jonswap\n        spreading: cos2s\n"), {".yaml:11:", "'hydrodynamics.waves.partitions[1].spreading' must be a block"}},
        {"partition_first_spreading_scalar", StrictYaml("    partitions:\n      - spreading: cos2s\n"), {".yaml:10:", "'hydrodynamics.waves.partitions[1].spreading' must be a block"}},
        {"root_twice", StrictYaml("", "hydrodynamics:\n  bodies:\n"), {".yaml:9:", "'hydrodynamics:' appears twice"}},
        {"root_scalar", "hydrodynamics: {}\n", {".yaml:1:", "'hydrodynamics' must be a block"}},
        {"radiation_method_twice", StrictYaml("", "  radiation:\n    method: state_space\n  radiation_method: rirf_convolution\n"),
         {".yaml:11:", "hydrodynamics.radiation_method repeats the radiation method already set by hydrodynamics.radiation.method on line 10"}},
        // Values: the whole token must be a number, integer or boolean (read
        // before as a leading part or as the default)
        {"value_decimal_comma", body + "  waves:\n    type: regular\n    height: 2,5\n", {".yaml:7:", "\"height: 2,5\"", "the value \"2,5\" is not a finite number"}},
        {"value_unit_suffix", StrictYaml("    direction: 30 deg\n"), {".yaml:9:", "\"30 deg\" is not a finite number"}},
        {"value_text", StrictYaml("", "  divergence:\n    max_position: large\n"), {".yaml:10:", "\"large\" is not a finite number"}},
        {"value_partition_first", StrictYaml("    partitions:\n      - hs: 1.5m\n"), {".yaml:10:", "\"1.5m\" is not a finite number"}},
        {"value_partition_key", StrictYaml("    partitions:\n      - spectrum: jonswap\n        tp: 9..0\n"), {".yaml:11:", "\"9..0\" is not a finite number"}},
        {"value_linspace", body + "  waves:\n    type: regular\n    height: 2.0\n    period:\n      linspace: { start: 6, stop: 9, num: 4.5 }\n", {".yaml:9:", "\"4.5\" is not an integer"}},
        {"value_seed_fraction", StrictYaml("    seed: 4.2\n"), {".yaml:9:", "\"4.2\" is not an integer"}},
        {"value_seed_text", StrictYaml("    seed: random\n"), {".yaml:9:", "\"random\" is not an integer"}},
        {"value_n_omega", StrictYaml("    discretization:\n      n_omega: 512x\n"), {".yaml:10:", "\"512x\" is not an integer"}},
        {"value_int_range", StrictYaml("    seed: 99999999999\n"), {".yaml:9:", "is not an integer"}},
        {"value_bool", StrictYaml("", "  divergence:\n    enabled: ture\n"), {".yaml:10:", "\"ture\" is not true or false"}},
        {"value_moordyn_bool", StrictYaml("", "  moordyn:\n    enabled: on\n"), {".yaml:10:", "\"on\" is not true or false"}},
        {"value_nl_bool", StrictYaml("", "  nonlinear_hydrostatics: tru\n"), {".yaml:9:", "\"tru\" is not true or false"}},
    };
    for (const auto& c : cases) {
        const std::string message = ExpectParseError(c.yaml, std::string("strict_") + c.name, {});
        for (const auto& s : c.expected) {
            Check(message.find(s) != std::string::npos,
                  std::string(c.name) + ": error message \"" + message + "\" does not contain \"" + s + "\"");
        }
    }
    std::cout << "  PASSED: test_strict_unknown_keys (" << cases.size() << " rejected inputs)\n";
    return true;
}

/// Valid syntax that strict reading must keep: comments on headers, a global
/// key after a section, case-insensitive wave keys, a document marker, and the
/// wave sub-blocks with every key.
static bool test_strict_valid_forms() {
    auto parse = [](const std::string& yaml, const std::string& suffix) {
        auto path = WriteTempYaml(yaml, suffix);
        auto data = ReadHydroYAML(path);
        CleanupFile(path);
        return data;
    };

    auto data = parse("---\n"
                      "hydrodynamics:   # root comment\n"
                      "  bodies:  # bodies\n"
                      "    - name: body1\n"
                      "      h5_file: wec.h5\n"
                      "  waves:   # regular sea\n"
                      "    Type: regular\n"
                      "    H: 2.0\n"
                      "    period: 8.0   # s\n"
                      "    direction: 30\n"
                      "  radiation_method: state_space\n",
                      "strict_valid_comments");
    Check(data.waves.type == "regular" && std::abs(data.waves.height - 2.0) < kTol, "commented header keeps waves");
    Check(std::abs(data.waves.direction - 30.0) < kTol, "direction read");
    Check(data.radiation_method == "state_space", "global key after a section is read");
    Check(data.bodies.size() == 1 && data.bodies[0].name == "body1", "body kept before a global key");

    data = parse("hydrodynamics:\n"
                 "  bodies:\n"
                 "    - name: body1\n"
                 "      h5_file: wec.h5\n"
                 "  waves:\n"
                 "    type: irregular\n"
                 "    spectrum: jonswap\n"
                 "    seed: 7\n"
                 "    spreading:\n"
                 "      type: cos2s\n"
                 "      s: 9\n"
                 "    discretization:\n"
                 "      n_omega: 64\n"
                 "      n_theta: 9\n"
                 "    partitions:\n"
                 "      - spectrum: jonswap\n"
                 "        hs: 1.5\n"
                 "        tp: 9.0\n"
                 "        gamma: 2.0\n"
                 "        direction: 10\n"
                 "        spreading:\n"
                 "          type: cos2s\n"
                 "          s: 12\n"
                 "      - spectrum: pm\n"
                 "        hs: 0.5\n"
                 "        tp: 5.0\n"
                 "  radiation:\n"
                 "    method: state_space\n"
                 "    state_space:\n"
                 "      max_order: 6\n"
                 "  moordyn:\n"
                 "    enabled: false\n"
                 "  divergence:\n"
                 "    max_force: 1e9\n",
                 "strict_valid_blocks");
    Check(data.waves.partitions.size() == 2, "two partitions");
    Check(std::abs(data.waves.partitions[0].Hs - 1.5) < kTol && std::abs(data.waves.partitions[1].Tp - 5.0) < kTol,
          "partition Hs/Tp");
    Check(std::abs(data.waves.partitions[0].spreading.s - 12.0) < kTol, "partition spreading s");
    Check(std::abs(data.waves.spreading.s - 9.0) < kTol && data.waves.discretization.n_theta == 9,
          "spreading and discretization");
    Check(data.waves.seed == 7 && data.ss_max_order == 6, "seed and state-space order");
    Check(std::abs(data.divergence.max_force - 1e9) < 1.0, "divergence max_force");

    // A global key may follow any section; the open body, partition, period
    // block and block list are completed first. nonlinear_hydrostatics after the
    // bodies still maps each body without its own hydrostatics to nonlinear.
    data = parse("\xEF\xBB\xBFhydrodynamics:\n"
                 "  bodies:\n"
                 "    - name: legacy\n"
                 "      h5_file: wec.h5\n"
                 "      mesh_file: hull.obj\n"
                 "      linear_damping:\n"
                 "        - 1\n        - 2\n        - 3\n        - 4\n        - 5\n        - 6\n"
                 "  nonlinear_hydrostatics: true\n"
                 "  waves:\n"
                 "    type: regular\n"
                 "    height: 1.0\n"
                 "    period:\n"
                 "      values:\n"
                 "        - 6.0\n"
                 "        - 7.0\n"
                 "  radiation_method: state_space\n",
                 "strict_valid_globals_after_sections");
    Check(data.bodies.size() == 1 && data.bodies[0].name == "legacy", "body completed before a global key");
    Check(std::abs(data.bodies[0].linear_damping[5] - 6.0) < kTol, "block-list damping completed before a global key");
    Check(data.bodies[0].hydrostatics.model == HydrostaticsModel::kNonlinear, "global nonlinear_hydrostatics after bodies");
    Check(data.waves.period_values.size() == 2 && std::abs(data.waves.period_values[1] - 7.0) < kTol,
          "period block completed before a global key");
    Check(data.radiation_method == "state_space", "global radiation_method after a period block");

    data = parse("hydrodynamics:\n"
                 "  bodies:\n"
                 "    - name: body1\n"
                 "      h5_file: wec.h5\n"
                 "  waves:\n"
                 "    type: irregular\n"
                 "    partitions:\n"
                 "      - spreading:\n"
                 "          type: cos2s\n"
                 "          s: 9\n"
                 "        spectrum: jonswap\n"
                 "        hs: 1.0\n"
                 "        tp: 8.0\n"
                 "      - spectrum: pm\n"
                 "        hs: 0.5\n"
                 "        tp: 5.0\n"
                 "  radiation_method: rirf_convolution\n",
                 "strict_valid_partition_first_spreading");
    Check(data.waves.partitions.size() == 2, "both partitions kept before a global key");
    Check(std::abs(data.waves.partitions[0].spreading.s - 9.0) < kTol && std::abs(data.waves.partitions[0].Tp - 8.0) < kTol,
          "partition starting with '- spreading:'");
    Check(data.radiation_method == "rirf_convolution", "global key after an open partition");

    // Complete value tokens in every accepted form; an empty value keeps the default.
    data = parse("hydrodynamics:\n"
                 "  bodies:\n"
                 "    - name: body1\n"
                 "      h5_file: wec.h5\n"
                 "  nonlinear_hydrostatics: YES\n"
                 "  waves:\n"
                 "    type: irregular\n"
                 "    height: \"2.5\"   # quoted\n"
                 "    period: +8.\n"
                 "    direction: -.5e1\n"
                 "    gamma:\n"
                 "    seed: -3\n"
                 "    discretization:\n"
                 "      n_omega:  64  \n"
                 "  moordyn:\n"
                 "    enabled: 0\n"
                 "  divergence:\n"
                 "    enabled: False\n"
                 "    max_force: 1E10\n",
                 "strict_valid_values");
    Check(std::abs(data.waves.height - 2.5) < kTol && std::abs(data.waves.period - 8.0) < kTol,
          "quoted value and trailing decimal point");
    Check(std::abs(data.waves.direction + 5.0) < kTol, "signed exponent form");
    Check(std::abs(data.waves.gamma - 3.3) < kTol, "empty value keeps the default");
    Check(data.waves.seed == -3 && data.waves.discretization.n_omega == 64, "integers with spaces and a sign");
    Check(data.nonlinear_hydrostatics && !data.moordyn_enabled && !data.divergence.enabled,
          "booleans YES, 0 and False");
    Check(std::abs(data.divergence.max_force - 1e10) < 1.0, "exponent with capital E");

    std::cout << "  PASSED: test_strict_valid_forms\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 11d: Configuration contract (v1.2.0). H1: every number is one complete,
// finite token. H2: every significant line is read by one handler or rejected.
// H3: semantic rules that hold however the settings were produced.
// ─────────────────────────────────────────────────────────────────────────────

/// A valid regular-wave file without a period, which the caller supplies.
static std::string StrictYamlNoPeriod(const std::string& waves) {
    return "hydrodynamics:\n"
           "  bodies:\n"
           "    - name: body1\n"
           "      h5_file: wec.h5\n"
           "  waves:\n"
           "    type: regular\n"
           "    height: 2.0\n" +
           waves;
}

/// A valid irregular sea with every numeric form; "@" marks where the
/// value under test goes.
static std::string ContractYaml(const std::string& waves_line, const std::string& tail = "") {
    return "hydrodynamics:\n"
           "  bodies:\n"
           "    - name: body1\n"
           "      h5_file: wec.h5\n"
           "  waves:\n"
           "    type: irregular\n"
           "    height: 2.0\n"
           "    period: 8.0\n" +
           waves_line + tail;
}

static bool test_contract_numbers() {
    // One placement per section and per inline form.
    const std::vector<std::pair<const char*, std::string>> places = {
        {"waves_height", "hydrodynamics:\n  bodies:\n    - name: body1\n      h5_file: wec.h5\n  waves:\n"
                         "    type: regular\n    height: @\n    period: 8.0\n"},
        {"waves_ramp_duration", ContractYaml("    ramp_duration: @\n")},
        {"waves_seed", ContractYaml("    seed: @\n")},
        {"spreading_s", ContractYaml("    spreading:\n      type: cos2s\n      s: @\n")},
        {"discretization_n_omega", ContractYaml("    discretization:\n      n_omega: @\n")},
        {"partition_first_line", ContractYaml("    partitions:\n      - hs: @\n        tp: 8.0\n")},
        {"partition_key", ContractYaml("    partitions:\n      - spectrum: jonswap\n        tp: @\n")},
        {"partition_spreading",
         ContractYaml("    partitions:\n      - spectrum: jonswap\n        spreading:\n          s: @\n")},
        {"period_inline_values", "hydrodynamics:\n  bodies:\n    - name: body1\n      h5_file: wec.h5\n  waves:\n"
                                 "    type: regular\n    height: 2.0\n    period: {values: [6, @]}\n"},
        {"period_list", "hydrodynamics:\n  bodies:\n    - name: body1\n      h5_file: wec.h5\n  waves:\n"
                        "    type: regular\n    height: 2.0\n    period: [6, @]\n"},
        {"period_block_values", "hydrodynamics:\n  bodies:\n    - name: body1\n      h5_file: wec.h5\n  waves:\n"
                                "    type: regular\n    height: 2.0\n    period:\n      values: [6, @]\n"},
        {"period_linspace", "hydrodynamics:\n  bodies:\n    - name: body1\n      h5_file: wec.h5\n  waves:\n"
                            "    type: regular\n    height: 2.0\n    period:\n      linspace: { start: 6, stop: @, num: 4 }\n"},
        {"period_range", "hydrodynamics:\n  bodies:\n    - name: body1\n      h5_file: wec.h5\n  waves:\n"
                         "    type: regular\n    height: 2.0\n    period:\n      range: { start: 0, stop: @, step: 1 }\n"},
        {"body_damping", "hydrodynamics:\n  bodies:\n    - name: body1\n      h5_file: wec.h5\n"
                         "      linear_damping: [0, 0, @, 0, 0, 0]\n"},
        {"excitation_truncation", ContractYaml("", "  excitation:\n    truncation_time: @\n")},
        {"radiation_truncation", ContractYaml("", "  radiation:\n    truncation_time: @\n")},
        {"radiation_frequency_tolerance", ContractYaml("", "  radiation:\n    frequency_tolerance: @\n")},
        {"smoothing_window", ContractYaml("", "  radiation:\n    smoothing:\n      window_length: @\n")},
        {"taper_start", ContractYaml("", "  radiation:\n    taper:\n      start_percent: @\n")},
        {"state_space_order", ContractYaml("", "  radiation:\n    state_space:\n      max_order: @\n")},
        {"state_space_r2", ContractYaml("", "  radiation:\n    state_space:\n      r2_threshold: @\n")},
        {"moordyn_radius", ContractYaml("", "  moordyn:\n    visualization_line_radius: @\n")},
        {"divergence_max_force", ContractYaml("", "  divergence:\n    max_force: @\n")},
    };
    int cases = 0;
    for (const auto& [name, yaml] : places) {
        for (const std::string bad : {"inf", "-inf", "nan", "0x10", ".inf", "1e999", "1e-400"}) {
            std::string text = yaml;
            text.replace(text.find('@'), 1, bad);
            const std::string message =
                ExpectParseError(text, std::string("contract_number_") + name + "_" + std::to_string(cases), {});
            Check(message.find(".yaml:") != std::string::npos && message.find(bad) != std::string::npos,
                  std::string(name) + " " + bad + ": message \"" + message + "\" lacks the location or the value");
            Check(message.find("finite number") != std::string::npos || message.find("integer") != std::string::npos,
                  std::string(name) + " " + bad + ": message \"" + message + "\"");
            ++cases;
        }
    }
    std::cout << "  PASSED: test_contract_numbers (" << cases << " rejected values)\n";
    return true;
}

static bool test_contract_structure() {
    const std::string body_with_hydrostatics = "hydrodynamics:\n  bodies:\n    - name: body1\n      h5_file: wec.h5\n"
                                               "      hydrostatics:\n        model: linear\n";
    struct Case {
        const char* name;
        std::string yaml;
        std::vector<std::string> expected;
    };
    std::vector<Case> cases = {
        // The reproduced dropped key, and the same misplaced line under every section.
        {"dropped_radiation_key", body_with_hydrostatics + "  radiation:\n        metod: state_space\n", {".yaml:8:", "metod"}},
        {"dropped_excitation_key", body_with_hydrostatics + "  excitation:\n        metod: irf\n", {".yaml:8:", "metod"}},
        {"dropped_waves_key", body_with_hydrostatics + "  waves:\n    type: still\n        metod: x\n", {".yaml:9:", "metod"}},
        {"dropped_moordyn_key", body_with_hydrostatics + "  moordyn:\n        metod: x\n", {".yaml:8:", "metod"}},
        {"dropped_divergence_key", body_with_hydrostatics + "  divergence:\n        metod: x\n", {".yaml:8:", "metod"}},
        {"moordyn_deep_key", StrictYaml("", "  moordyn:\n      enabled: true\n"), {".yaml:10:", "enabled"}},
        {"divergence_deep_key", StrictYaml("", "  divergence:\n      max_force: 1e9\n"), {".yaml:10:", "max_force"}},
        // Inline forms: exact keys, entries with a colon, terminated lists.
        {"period_not_values", StrictYamlNoPeriod("    period: {not_values: [8, 9]}\n"), {".yaml:8:", "{values: [a, b, ...]}"}},
        {"period_values_token", StrictYamlNoPeriod("    period: {values: [6, x, 8]}\n"), {".yaml:8:", "\"x\""}},
        {"period_values_unterminated", StrictYamlNoPeriod("    period: {values: [6, 8}\n"), {".yaml:8:"}},
        {"linspace_token_without_colon", StrictYamlNoPeriod("    period:\n      linspace: { start: 6, stop: 9, 4 }\n"), {".yaml:9:", "not 'key: value'"}},
        // The line of the period: block (8), not the last line of the file.
        {"period_block_empty_line", StrictYamlNoPeriod("    period:\n  moordyn:\n    enabled: false\n"), {".yaml:8:", "invalid or empty specification"}},
        // The line of the values: list (10), not the line after it.
        {"period_block_values_after_range_line",
         StrictYamlNoPeriod("    period:\n      range: { start: 6, stop: 8, step: 1 }\n      values:\n        - 6\n        - 7\n"),
         {".yaml:10:", "multiple forms"}},
        {"moordyn_bodies_unterminated", StrictYaml("", "  moordyn:\n    bodies: [body1, body2\n"), {".yaml:10:", "unterminated"}},
        {"moordyn_bodies_empty_entry", StrictYaml("", "  moordyn:\n    bodies: [body1, , body2]\n"), {".yaml:10:", "entry 2 is empty"}},
    };
    // A sub-block key placed under each scalar radiation key.
    for (const std::string scalar : {"method: rirf_convolution", "truncation_time: 0", "frequency_tolerance: 0.01",
                                     "smoothing: sg"}) {
        for (const auto& [block, key] : std::vector<std::pair<std::string, std::string>>{
                 {"smoothing", "window_length: 9"}, {"taper", "start_percent: 0.5"},
                 {"diagnostics", "export_csv: true"}, {"state_space", "max_order: 6"}}) {
            const std::string yaml = StrictYaml("", "  radiation:\n    " + block + ":\n      " +
                                                        key.substr(0, key.find(':')) + ": " +
                                                        key.substr(key.find(':') + 2) + "\n    " + scalar +
                                                        "\n      " + key + "\n");
            cases.push_back({"subblock_under_scalar", yaml, {".yaml:13:"}});
        }
    }
    for (const auto& c : cases) {
        const std::string message = ExpectParseError(c.yaml, std::string("contract_structure_") + c.name, {});
        for (const auto& s : c.expected) {
            Check(message.find(s) != std::string::npos,
                  std::string(c.name) + ": error message \"" + message + "\" does not contain \"" + s + "\"");
        }
    }

    // Positive controls: the same forms written correctly.
    auto parse = [](const std::string& yaml, const std::string& suffix) {
        auto path = WriteTempYaml(yaml, suffix);
        auto data = ReadHydroYAML(path);
        CleanupFile(path);
        return data;
    };
    auto data = parse(body_with_hydrostatics + "  radiation:\n    method: state_space\n    smoothing:\n"
                      "      type: none\n    frequency_tolerance: 0.02\n    taper:\n      start_percent: 0.8\n"
                      "  moordyn:\n    enabled: false\n    bodies: [body1]\n  divergence:\n    max_force: 1e9\n",
                      "contract_structure_valid");
    Check(data.radiation_method == "state_space" && data.radiation_kernel_processing.smoothing_type == "none",
          "radiation keys after a body hydrostatics block");
    Check(std::abs(data.radiation_frequency_tolerance - 0.02) < kTol &&
              std::abs(data.radiation_kernel_processing.taper_start_fraction - 0.8) < kTol,
          "radiation scalar key between sub-blocks");
    Check(data.moordyn_body_names == std::vector<std::string>{"body1"}, "moordyn.bodies inline list");
    data = parse(StrictYamlNoPeriod("    period: {values: [6, 7.5]}\n"), "contract_structure_period_values");
    Check(data.waves.period_values == std::vector<double>{6.0, 7.5}, "period inline values");
    std::cout << "  PASSED: test_contract_structure (" << cases.size() << " rejected inputs)\n";
    return true;
}

static bool test_contract_semantics() {
    struct Case {
        const char* name;
        std::string yaml;
        std::vector<std::string> expected;
    };
    const std::vector<Case> cases = {
        {"moordyn_enabled_without_file", StrictYaml("", "  moordyn:\n    enabled: true\n"), {".yaml:10: ", "moordyn.input_file names no file (not set)"}},
        {"moordyn_enabled_empty_file", StrictYaml("", "  moordyn:\n    enabled: true\n    input_file:\n"), {".yaml:10: ", "moordyn.input_file names no file"}},
        {"radiation_method_unknown", StrictYaml("", "  radiation:\n    method: rirf\n"), {"radiation.method 'rirf' is not supported"}},
        {"excitation_method_unknown", StrictYaml("", "  excitation:\n    method: frequency\n"), {"excitation.method 'frequency' is not supported"}},
        {"smoothing_type_unknown", StrictYaml("", "  radiation:\n    smoothing:\n      type: savgol\n"), {"smoothing.type 'savgol' is not supported"}},
        {"smoothing_scalar_unknown", StrictYaml("", "  radiation:\n    smoothing: None\n"), {"smoothing.type 'None' is not supported"}},
    };
    for (const auto& c : cases) {
        const std::string message = ExpectParseError(c.yaml, std::string("contract_semantics_") + c.name, {});
        for (const auto& s : c.expected) {
            Check(message.find(s) != std::string::npos,
                  std::string(c.name) + ": error message \"" + message + "\" does not contain \"" + s + "\"");
        }
    }
    // Recognised names in every accepted spelling.
    for (const std::string m : {"auto", "IRF", "irf_convolution", "frequency_domain", "fd", " Frequency_Domain "}) {
        auto path = WriteTempYaml(StrictYaml("", "  excitation:\n    method: " + m + "\n"), "contract_semantics_exc");
        ReadHydroYAML(path);
        CleanupFile(path);
    }
    for (const std::string m : {"rirf_convolution", "state_space", "CONSTANT_COEFFICIENTS"}) {
        auto path = WriteTempYaml(StrictYaml("", "  radiation:\n    method: " + m + "\n"), "contract_semantics_rad");
        ReadHydroYAML(path);
        CleanupFile(path);
    }
    // excitation.phase_convention_check: error (default), warn or off.
    for (const std::string m : {"error", "warn", "off", "Warn"}) {
        auto path = WriteTempYaml(StrictYaml("", "  excitation:\n    phase_convention_check: " + m + "\n"),
                                  "contract_semantics_phase");
        Check(ReadHydroYAML(path).excitation_phase_check == m, "phase_convention_check " + m + " is kept as written");
        CleanupFile(path);
    }
    {
        auto path = WriteTempYaml(StrictYaml("", ""), "contract_semantics_phase_default");
        Check(ReadHydroYAML(path).excitation_phase_check.empty(), "phase_convention_check omitted -> empty");
        CleanupFile(path);
    }
    ExpectParseError(StrictYaml("", "  excitation:\n    phase_convention_check: ignore\n"),
                     "contract_semantics_phase_bad",
                     {"excitation.phase_convention_check", "ignore", "error, warn, off"});
    // Settings changed after parsing (a campaign cell) are checked again.
    YAMLHydroData data;
    data.waves.height = std::nan("");
    bool threw = false;
    try {
        ValidateHydroConfig(data);
    } catch (const std::invalid_argument& e) {
        threw = std::string(e.what()).find("waves.height is not finite") != std::string::npos;
    }
    Check(threw, "ValidateHydroConfig rejects a non-finite height set after parsing");
    data = YAMLHydroData();
    ValidateHydroConfig(data);  // defaults are valid
    std::cout << "  PASSED: test_contract_semantics (" << cases.size() << " rejected inputs)\n";
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Test 12: Every shipped hydro YAML still parses
// ─────────────────────────────────────────────────────────────────────────────
static bool test_parse_all_shipped_yamls() {
#ifdef SEASTACK_TEST_DATA_DIR
    const std::filesystem::path data_dir(SEASTACK_TEST_DATA_DIR);
    Check(std::filesystem::is_directory(data_dir), "data dir exists: " + data_dir.string());
    int count = 0;
    for (const auto& entry : std::filesystem::recursive_directory_iterator(data_dir)) {
        const std::string name = entry.path().filename().string();
        const std::string suffix = ".hydro.yaml";
        if (!entry.is_regular_file() || name.size() < suffix.size() ||
            name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0) {
            continue;
        }
        try {
            ReadHydroYAML(entry.path().string());
        } catch (const std::exception& e) {
            throw std::runtime_error("failed to parse " + entry.path().string() + ": " + e.what());
        }
        ++count;
    }
    Check(count > 0, "found shipped hydro YAMLs");
    std::cout << "  PASSED: test_parse_all_shipped_yamls (" << count << " files)\n";
#else
    std::cout << "  SKIPPED: test_parse_all_shipped_yamls (SEASTACK_TEST_DATA_DIR not defined)\n";
#endif
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// Main
// ─────────────────────────────────────────────────────────────────────────────
int main() {
    std::cout << "test_yaml_parser:\n";
    int passed = 0;
    int failed = 0;

    auto run = [&](bool (*fn)(), const char* name) {
        try {
            if (fn()) { ++passed; } else { ++failed; std::cerr << "  FAILED: " << name << "\n"; }
        } catch (const std::exception& e) {
            ++failed;
            std::cerr << "  FAILED: " << name << " (exception: " << e.what() << ")\n";
        }
    };

    run(test_minimal_regular,       "test_minimal_regular");
    run(test_irregular_jonswap,     "test_irregular_jonswap");
    run(test_body_linear_damping,    "test_body_linear_damping");
    run(test_body_quadratic_damping, "test_body_quadratic_damping");
    run(test_radiation_state_space,  "test_radiation_state_space");
    run(test_radiation_constant_coefficients, "test_radiation_constant_coefficients");
    run(test_moordyn_section,       "test_moordyn_section");
    run(test_moordyn_visualization_radii, "test_moordyn_visualization_radii");
    run(test_empty_file_error,      "test_empty_file_error");
    run(test_missing_waves_defaults,"test_missing_waves_defaults");
    run(test_multi_body,            "test_multi_body");
    run(test_damping_inline_and_block_identical, "test_damping_inline_and_block_identical");
    run(test_damping_crlf,          "test_damping_crlf");
    run(test_damping_block_multi_body, "test_damping_block_multi_body");
    run(test_damping_errors,        "test_damping_errors");
    run(test_moordyn_bodies_block,  "test_moordyn_bodies_block");
    run(test_period_list_forms,     "test_period_list_forms");
    run(test_unsupported_list_items_error, "test_unsupported_list_items_error");
    run(test_hydrostatics_inline_and_model_check, "test_hydrostatics_inline_and_model_check");
    run(test_wetted_surface_keys,   "test_wetted_surface_keys");
    run(test_wetted_surface_waves,  "test_wetted_surface_waves");
    run(test_v111_setting_validation, "test_v111_setting_validation");
    run(test_strict_unknown_keys,   "test_strict_unknown_keys");
    run(test_strict_valid_forms,    "test_strict_valid_forms");
    run(test_contract_numbers,      "test_contract_numbers");
    run(test_contract_structure,    "test_contract_structure");
    run(test_contract_semantics,    "test_contract_semantics");
    run(test_parse_all_shipped_yamls, "test_parse_all_shipped_yamls");

    std::cout << "\nResults: " << passed << " passed, " << failed << " failed.\n";
    return (failed > 0) ? 1 : 0;
}
