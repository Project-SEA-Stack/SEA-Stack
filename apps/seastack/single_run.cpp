/*********************************************************************
 * @file  single_run.cpp
 * @brief Implementation of RunSingleCase() — single sea-state runner.
 *
 * Executes one SEA-Stack simulation from a fully resolved config
 * (model, simulation, hydro data, output settings) and returns
 * structured results (wall time, sim time, divergence, PTO metrics).
 *
 * The simulation logic here was extracted from RunFromYAML (the CLI
 * runner).  Helper functions HCParser and InitializeChronoSystem are
 * file-local copies that both translation units may share during the
 * transition period. The time step and end time come from
 * ResolveSimulationTiming (simulation_timing.h) only.
 *********************************************************************/

#include "single_run.h"
#include "simulation_timing.h"

#include <seastack/config.h>
#include <seastack/version.h>
#include <seastack/infra/logging.h>
#include <seastack/adapters/chrono/setup_from_yaml.h>
#include <seastack/hydro/config/yaml_parser.h>
#include <seastack/adapters/chrono/hydro_system.h>
#include <seastack/adapters/chrono/simulation_export.h>
#include <seastack/adapters/chrono/solver_defaults.h>
#include <seastack/adapters/chrono/runtime_controls.h>
#include <seastack/adapters/chrono/viz_extractor.h>
#include <seastack/hydro/waves/wave_base.h>
#include <seastack/hydro/waves/linear_directional_wave_field.h>
#include <seastack/hydro/waves/component_sampler.h>
#include <seastack/hydro/waves/sea_state_change.h>
#include <seastack/core/math_constants.h>

#ifdef SEASTACK_HAVE_EXTERNAL
#include "external_controller.h"
#include "external_pto_yaml.h"
#endif

#include <chrono_parsers/yaml/ChParserMbsYAML.h>
#include <chrono/physics/ChSystem.h>
#include <chrono/physics/ChBody.h>
#include <chrono/core/ChRealtimeStep.h>
#include <chrono/core/ChDataPath.h>
#include <chrono/assets/ChColor.h>
#include <chrono/assets/ChVisualMaterial.h>
#include <chrono/assets/ChVisualShapeModelFile.h>
#include <chrono/assets/ChVisualShapeTriangleMesh.h>
#include <chrono/core/ChFrame.h>
#include <chrono/core/ChMatrix33.h>
#include <chrono/geometry/ChTriangleMeshConnected.h>
#include <chrono/physics/ChLinkLock.h>
#include <chrono/physics/ChLinkTSDA.h>
#include <chrono/physics/ChLinkMate.h>
#include <chrono/timestepper/ChAssemblyAnalysis.h>
#include <yaml-cpp/yaml.h>

#include "gui/guihelper.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <sstream>
#include <chrono>
#include <iomanip>
#include <cmath>
#include <limits>
#include <thread>

#ifdef SEASTACK_HAVE_HYDRO_IO
#include <H5Cpp.h>
#endif

#ifdef _WIN32
#include <windows.h>
#endif

using seastack::hydro::YAMLHydroData;
using seastack::hydro::WaveMode;
using seastack::hydro::WaveBase;
using seastack::hydro::LinearDirectionalWaveField;
using seastack::hydro::ReadHydroYAML;
using seastack::chrono::HydroSystem;
using seastack::chrono::SetupHydroFromYAML;

namespace seastack::app {

// ---------------------------------------------------------------------------
// File-local helpers (moved from run_from_yaml.cpp)
// ---------------------------------------------------------------------------

/// Full file read for SimulationExporter::Options::model_yaml (PTO damping recovery, /inputs provenance).
static std::string ReadEntireFileUtf8(const std::string& path) {
    std::ifstream in(path, std::ios::in | std::ios::binary);
    if (!in.is_open()) {
        return {};
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

/// Wave height, period and seed for /inputs/simulation/waves, from the parsed
/// settings of the sea at t = 0. A value that does not apply or is not known is
/// left unset, and its status says why; nothing is reported as zero.
static void FillWaveSummary(const seastack::hydro::WaveSettings& ws,
                            seastack::chrono::SimulationExporter::Options& opts) {
    std::string type = ws.type;
    std::transform(type.begin(), type.end(), type.begin(), ::tolower);
    if (type.empty() || type == "still" || type == "no_wave" || type == "still_ci") {
        return;  // still water: no height, period, seed or direction
    }
    // Propagation direction [deg]: of the regular wave, of the single spectrum,
    // and of every component of an imported elevation record.
    opts.scenario_direction_deg = ws.direction;
    // An eta file defines the sea whatever the wave type (CreateWaveFromSettings).
    if (!ws.eta_file.empty()) {
        opts.scenario_height_period_status =
            "not_applicable: sea defined by the imported elevation record " + ws.eta_file;
        opts.scenario_seed_status = "not_applicable: an imported elevation record has no random phases";
        return;
    }
    if (type == "regular") {
        if (ws.height > 0.0) opts.scenario_H = ws.height;
        if (ws.period > 0.0) opts.scenario_T = ws.period;
        return;
    }
    if (type != "irregular") {
        return;
    }
    if (!ws.partitions.empty()) {
        opts.scenario_height_period_status = "not_applicable: sea defined by " +
                                             std::to_string(ws.partitions.size()) +
                                             " spectral partitions (see hydro_yaml)";
        opts.scenario_direction_deg = std::numeric_limits<double>::quiet_NaN();
        opts.scenario_direction_status = "not_applicable: each spectral partition has its own mean "
                                         "direction (see hydro_yaml)";
    } else {
        if (ws.height > 0.0) opts.scenario_Hs = ws.height;
        if (ws.period > 0.0) opts.scenario_Tp = ws.period;
    }
    // The seed the wave model uses (an unset seed falls back to a fixed default).
    opts.scenario_seed = seastack::chrono::SeaStateDefinitionFromYAML(ws).seed;
    opts.scenario_seed_source = ws.seed > 0 ? "input" : "default";
}

// Thin subclass of ChParserMbsYAML that exposes the protected
// m_script_directory member so relative mesh paths resolve correctly.
namespace {
class HCParser : public ::chrono::parsers::ChParserMbsYAML {
  public:
    HCParser() : ChParserMbsYAML() {}
    void SetScriptDir(const std::string& dir) { m_script_directory = dir; }
};

// Fill in the SEA-Stack default solver settings (seastack/adapters/chrono/solver_defaults.h)
// for the keys a simulation file leaves out; Chrono's YAML parser would otherwise use
// Barzilai-Borwein, EULER_IMPLICIT_LINEARIZED, full Newton or no step-size control. A missing integrator block is
// added only when the file gives a time step, which Chrono needs in that block.
void ApplyDefaultSolverKeys(YAML::Node sim_node, bool time_step_given) {
    using S = seastack::chrono::DefaultSolverSettings;
    if (!sim_node["solver"]) {
        YAML::Node solver;
        solver["type"] = "SPARSE_LU";
        sim_node["solver"] = solver;
        seastack::infra::debug::LogDebug("simulation.solver not given: using the default (SPARSE_LU)");
    }
    YAML::Node integrator = sim_node["integrator"];
    if (!integrator) {
        if (time_step_given) {
            YAML::Node block;
            block["type"] = "HHT";
            block["rel_tolerance"] = S::kRelTolerance;
            block["abs_tolerance_states"] = S::kAbsToleranceStates;
            block["abs_tolerance_multipliers"] = S::kAbsToleranceMultipliers;
            block["max_iterations"] = S::kMaxIterations;
            block["use_stepsize_control"] = S::kStepSizeControl;
            block["use_modified_newton"] = S::kModifiedNewton;
            sim_node["integrator"] = block;
            seastack::infra::debug::LogDebug(
                "simulation.integrator not given: using the default (HHT, modified Newton)");
        }
        return;
    }
    if (integrator.IsMap() && integrator["type"]) {
        std::string type = integrator["type"].as<std::string>();
        std::transform(type.begin(), type.end(), type.begin(), [](unsigned char c) { return std::toupper(c); });
        if (type == "HHT") {
            if (!integrator["use_modified_newton"]) {
                integrator["use_modified_newton"] = S::kModifiedNewton;
                seastack::infra::debug::LogDebug(
                    "simulation.integrator.use_modified_newton not given: using the default (true)");
            }
            if (!integrator["use_stepsize_control"]) {
                integrator["use_stepsize_control"] = S::kStepSizeControl;
                seastack::infra::debug::LogDebug(
                    "simulation.integrator.use_stepsize_control not given: using the default (true)");
            }
        }
    }
}

static std::shared_ptr<::chrono::ChBody> FindBodyByName(::chrono::ChSystem& system,
                                                        const std::string& name) {
    for (const auto& b : system.GetBodies()) {
        if (b && b->GetName() == name) {
            return b;
        }
    }
    return nullptr;
}

// YAML MBS LOCK / REVOLUTE frames for trimaran rigid do not match demo_trimaran_rigid.cpp
// (revolute needs QuatFromAngleY(pi/2); tip mate needs arm quaternion on both frames).
// When all four expected links exist, replace them with ChLinkLockRevolute + ChLinkMateGeneric.
static void RetargetTrimaranRigidArmJointsIfPresent(::chrono::ChSystem& system) {
    using ::chrono::ChFramed;
    using ::chrono::ChLinkLockRevolute;
    using ::chrono::ChLinkMateGeneric;
    using ::chrono::ChMatrix33;
    using ::chrono::ChQuaternion;
    using ::chrono::ChVector3d;
    using ::chrono::QuatFromAngleY;

    auto center = FindBodyByName(system, "body1");
    auto stbd_hull = FindBodyByName(system, "body2");
    auto port_hull = FindBodyByName(system, "body3");
    auto arm_stbd = FindBodyByName(system, "arm_stbd");
    auto arm_port = FindBodyByName(system, "arm_port");
    if (!center || !stbd_hull || !port_hull || !arm_stbd || !arm_port) {
        return;
    }

    const std::unordered_set<std::string> kExpected = {
        "center_arm_stbd_revolute", "center_arm_port_revolute", "arm_stbd_tip_lock",
        "arm_port_tip_lock"};
    std::vector<std::shared_ptr<::chrono::ChLinkBase>> to_remove;
    to_remove.reserve(kExpected.size());
    for (const auto& lk : system.GetLinks()) {
        if (lk && kExpected.count(lk->GetName())) {
            to_remove.push_back(lk);
        }
    }
    if (to_remove.size() != kExpected.size()) {
        return;
    }

    for (const auto& lk : to_remove) {
        system.RemoveLink(lk);
    }

    // Same geometry as demos/trimaran/trimaran_hulls.h + demo_trimaran_rigid.cpp AddRigidCrossArms.
    constexpr double kCenterHalfBeam = 6.0;
    constexpr double kOutriggerY = 15.0;
    constexpr double kOutriggerHalfBeam = 2.0;
    constexpr double kCenterFreeboard = 3.5;
    constexpr double kOutriggerFreeboard = 1.5;

    const double pi = 4.0 * std::atan(1.0);
    const ChQuaternion rev_rot = QuatFromAngleY(pi / 2.0);

    struct ArmSpec {
        const char* revolute_name;
        const char* weld_name;
        std::shared_ptr<::chrono::ChBody> arm;
        std::shared_ptr<::chrono::ChBody> outrigger;
        ChVector3d pt_root;
        ChVector3d pt_tip;
    };
    const ArmSpec arms[2] = {
        {"center_arm_stbd_revolute", "arm_stbd_tip_lock", arm_stbd, stbd_hull,
         ChVector3d(0, -kCenterHalfBeam, kCenterFreeboard),
         ChVector3d(0, -(kOutriggerY - kOutriggerHalfBeam), kOutriggerFreeboard)},
        {"center_arm_port_revolute", "arm_port_tip_lock", arm_port, port_hull,
         ChVector3d(0, kCenterHalfBeam, kCenterFreeboard),
         ChVector3d(0, (kOutriggerY - kOutriggerHalfBeam), kOutriggerFreeboard)},
    };

    for (const ArmSpec& a : arms) {
        const ChVector3d arm_vec = a.pt_tip - a.pt_root;
        ChMatrix33<> mrot;
        mrot.SetFromAxisX(arm_vec, ChVector3d(0, 0, 1));
        const ChQuaternion qa = mrot.GetQuaternion();

        auto revolute = ::chrono_types::make_shared<ChLinkLockRevolute>();
        revolute->SetName(a.revolute_name);
        revolute->Initialize(center, a.arm, ChFramed(a.pt_root, rev_rot));
        system.AddLink(revolute);

        auto tip_weld = ::chrono_types::make_shared<ChLinkMateGeneric>();
        tip_weld->SetName(a.weld_name);
        tip_weld->Initialize(a.arm, a.outrigger, false, ChFramed(a.pt_tip, qa),
                             ChFramed(a.pt_tip, qa));
        tip_weld->SetConstrainedCoords(true, true, true, true, true, true);
        system.AddLink(tip_weld);
    }

    seastack::infra::debug::LogDebug(
        "Retargeted trimaran rigid arm joints to match demo_trimaran_rigid.cpp frames.");
}

}  // namespace

/// Builds the Chrono system and resolves the run's time step and end time
/// from the same parsed simulation document (`timing`).
static std::shared_ptr<::chrono::ChSystem> InitializeChronoSystem(
        const std::string& model_file, const std::string& sim_file, SimulationTiming& timing) {
    seastack::infra::debug::LogDebug("Initializing Chrono system from YAML inputs...");

    try {
        seastack::infra::debug::LogDebug("Creating Chrono YAML parser");
        HCParser parser;

        // Chrono joins its script directory with model-relative asset paths; an empty
        // parent (a bare model filename) would resolve them from the filesystem root.
        std::filesystem::path model_dir =
            std::filesystem::absolute(std::filesystem::path(model_file)).lexically_normal().parent_path();
        parser.SetScriptDir(model_dir.generic_string());
        seastack::infra::debug::LogDebug(std::string("Script directory set to: ") + model_dir.generic_string());

        seastack::infra::debug::LogDebug(std::string("Loading simulation file: ") + sim_file);
        auto sim_yaml = YAML::LoadFile(sim_file);
        // Timing first: a malformed end_time or time_step is reported with its
        // file and line before Chrono reads the document.
        timing = ResolveSimulationTiming(sim_yaml, sim_file);
        parser.LoadSimData(sim_yaml);

        auto sim_node = sim_yaml["simulation"];
        if (sim_node && sim_node["contact_method"]) {
            ApplyDefaultSolverKeys(sim_node, timing.time_step_explicit);
            if (sim_node["time_step"] && sim_node["integrator"] && !sim_node["integrator"]["time_step"])
                sim_node["integrator"]["time_step"] = sim_node["time_step"];
            parser.LoadSolverData(sim_node);
        }

        seastack::infra::debug::LogDebug("Creating system");
        auto system = parser.CreateSystem();
        ApplyDefaultTimeStep(timing, system->GetStep());

        seastack::infra::debug::LogDebug(std::string("Loading model file: ") + model_file);
        auto model_yaml = YAML::LoadFile(model_file);
        parser.LoadModelData(model_yaml);

        seastack::infra::debug::LogDebug("Analyzing mesh files referenced in YAML model");
        seastack::infra::debug::LogDebug(std::string("Model directory: ") + model_dir.generic_string());

        seastack::infra::debug::LogDebug("Populating system");
        parser.Populate(*system);
        seastack::infra::debug::LogDebug("System populated successfully");

        RetargetTrimaranRigidArmJointsIfPresent(*system);

        // Apply per-body visualization from model YAML (match Chrono bodies by name).
        // Chrono 10 MBS YAML loads model_file via ChBodyGeometry as ChVisualShapeTriangleMesh at identity
        // frame; it does not read shape_location. Older paths used ChVisualShapeModelFile. Apply YAML
        // shape_location and/or diffuse color here so hull meshes align with CoG like the C++ demos.
        try {
            auto model_node = model_yaml["model"];
            if (model_node && model_node["bodies"]) {
                std::unordered_map<std::string, YAML::Node> vis_by_name;
                for (const auto& entry : model_node["bodies"]) {
                    if (!entry["name"]) {
                        continue;
                    }
                    const std::string nm = entry["name"].as<std::string>();
                    vis_by_name.emplace(nm, entry["visualization"]);
                }

                auto resolve_mesh_path = [&](const std::string& path_str) -> std::string {
                    std::filesystem::path p(path_str);
                    if (p.is_relative()) {
                        p = model_dir / p;
                    }
                    std::error_code ec;
                    std::filesystem::path c = std::filesystem::weakly_canonical(p, ec);
                    if (!ec) {
                        return c.generic_string();
                    }
                    return p.lexically_normal().generic_string();
                };

                for (const auto& body : system->GetBodies()) {
                    if (!body) {
                        continue;
                    }
                    auto vit = vis_by_name.find(body->GetName());
                    if (vit == vis_by_name.end()) {
                        continue;
                    }
                    const YAML::Node& vis_node = vit->second;
                    if (!vis_node) {
                        continue;
                    }
                    const bool has_color =
                        static_cast<bool>(vis_node["color"]) && vis_node["color"].IsSequence() &&
                        vis_node["color"].size() >= 3;
                    const bool has_shape_location =
                        static_cast<bool>(vis_node["shape_location"]) &&
                        vis_node["shape_location"].IsSequence() &&
                        vis_node["shape_location"].size() >= 3;
                    // Optional scalar opacity in [0,1]; <1 makes a mesh visual
                    // translucent (e.g. a see-through hull). Applies to mesh
                    // shapes (model_file / triangle mesh) only; Chrono primitive
                    // shapes under visualization.shapes: are left alone.
                    // ApplyMaterialToAllVisualShapes skips materials with
                    // opacity < 1 so the VSG painted-metal pass does not
                    // overwrite them.
                    const bool has_opacity = static_cast<bool>(vis_node["opacity"]);
                    float opacity = 1.f;
                    if (has_opacity) {
                        opacity = vis_node["opacity"].as<float>();
                        if (opacity < 0.f) opacity = 0.f;
                        if (opacity > 1.f) opacity = 1.f;
                    }
                    if (!has_color && !has_shape_location && !has_opacity) {
                        continue;
                    }
                    float r = 1.f;
                    float g = 1.f;
                    float b = 1.f;
                    if (has_color) {
                        auto c = vis_node["color"];
                        r = c[0].as<float>();
                        g = c[1].as<float>();
                        b = c[2].as<float>();
                    }
                    ::chrono::ChVector3d shape_pos(0, 0, 0);
                    if (has_shape_location) {
                        auto sl = vis_node["shape_location"];
                        shape_pos.x() = sl[0].as<double>();
                        shape_pos.y() = sl[1].as<double>();
                        shape_pos.z() = sl[2].as<double>();
                    }
                    auto vis = body->GetVisualModel();
                    if (!vis) {
                        continue;
                    }
                    // Apply YAML color and/or opacity to a rebuilt mesh shape. When an
                    // opacity is given we attach an explicit ChVisualMaterial so the VSG
                    // renderer alpha-blends the mesh (a plain SetColor keeps opacity 1).
                    const auto apply_appearance =
                        [&](const std::shared_ptr<::chrono::ChVisualShapeTriangleMesh>& tri) {
                            if (has_opacity) {
                                // Fill a complete PBR material: Chrono VSG enables alpha
                                // blending when opacity < 1, and a default-constructed
                                // material (roughness/metallic = 0) can crash the Vulkan
                                // pipeline once the viewer starts stepping/rendering.
                                auto mat = ::chrono_types::make_shared<::chrono::ChVisualMaterial>();
                                mat->SetDiffuseColor(has_color ? ::chrono::ChColor(r, g, b)
                                                               : ::chrono::ChColor(0.7f, 0.7f, 0.75f));
                                mat->SetSpecularColor(::chrono::ChColor(0.25f, 0.25f, 0.25f));
                                mat->SetSpecularExponent(64.0f);
                                mat->SetRoughness(0.45f);
                                mat->SetMetallic(0.05f);
                                mat->SetOpacity(opacity);
                                tri->GetMaterials().clear();
                                tri->AddMaterial(mat);
                            } else if (has_color) {
                                tri->SetColor(::chrono::ChColor(r, g, b));
                            }
                        };
                    for (unsigned si = 0; si < vis->GetNumShapes(); ++si) {
                        auto shape = body->GetVisualShape(si);
                        auto existing_tri =
                            std::dynamic_pointer_cast<::chrono::ChVisualShapeTriangleMesh>(shape);
                        if (existing_tri && existing_tri->GetMesh()) {
                            auto mesh = existing_tri->GetMesh();
                            auto tri_shape =
                                ::chrono_types::make_shared<::chrono::ChVisualShapeTriangleMesh>(mesh,
                                                                                                 false);
                            if (has_color || has_opacity) {
                                apply_appearance(tri_shape);
                            } else {
                                for (unsigned mi = 0; mi < existing_tri->GetNumMaterials(); ++mi) {
                                    tri_shape->SetMaterial(mi, existing_tri->GetMaterial(mi));
                                }
                            }
                            body->GetVisualModel()->Clear();
                            body->AddVisualShape(tri_shape, ::chrono::ChFrame<>(shape_pos));
                            break;
                        }
                        auto mf = std::dynamic_pointer_cast<::chrono::ChVisualShapeModelFile>(shape);
                        if (!mf) {
                            continue;
                        }
                        std::string obj_path = resolve_mesh_path(mf->GetFilename());
                        auto trimesh =
                            ::chrono::ChTriangleMeshConnected::CreateFromWavefrontFile(obj_path, true, false);
                        if (!trimesh) {
                            seastack::infra::debug::LogDebug(
                                std::string("CreateFromWavefrontFile failed for body ") + body->GetName() +
                                ": " + obj_path);
                            continue;
                        }
                        auto tri_shape =
                            ::chrono_types::make_shared<::chrono::ChVisualShapeTriangleMesh>(trimesh, false);
                        apply_appearance(tri_shape);
                        body->GetVisualModel()->Clear();
                        body->AddVisualShape(tri_shape, ::chrono::ChFrame<>(shape_pos));
                        break;
                    }
                }
            }
        } catch (const std::exception& e) {
            seastack::infra::debug::LogDebug(std::string("Body visualization YAML application failed: ") +
                                             e.what());
        } catch (...) {
            seastack::infra::debug::LogDebug("Body visualization YAML application failed (unknown error)");
        }

        return system;
    } catch (const std::exception& e) {
        seastack::infra::cli::LogError(std::string("Failed to initialize Chrono system: ") + e.what());
        return nullptr;
    }
}

// ==========================================================================
// RunSingleCase — core single-case simulation entry point
// ==========================================================================

SingleRunResult RunSingleCase(const SingleRunConfig& config) {
    SingleRunResult result;
    result.cell_index = config.cell_index;  // every return path carries the cell's identity
    try {
        std::string persisted_hdf5_path;
        std::string artifact_note_text;
        auto wall_start = std::chrono::steady_clock::now();
        bool nogui = config.nogui;

        const bool show_system_banner = !config.concise_cli || config.debug_mode;
        const auto startup_line = [&](const std::string& msg) {
            seastack::infra::debug::LogDebug(msg);
        };

        // Profiling accumulators
        std::chrono::steady_clock::time_point t;
        double prof_setup_seconds = 0.0;
        double prof_loop_seconds = 0.0;
        double prof_export_seconds = 0.0;
        double prof_other_seconds = 0.0;

        // -----------------------------------------------------------------
        // 1. Initialize Chrono System
        // -----------------------------------------------------------------
        startup_line("[startup] Initializing solver...");
        SimulationTiming timing;
        auto system = InitializeChronoSystem(config.model_file, config.simulation_file, timing);
        if (!system) {
            seastack::infra::cli::LogError("[solver] Chrono system initialization failed. "
                "This is fatal — the physics engine could not be created from the model/simulation YAML files.");
            seastack::infra::cli::LogError("  - Verify model and simulation YAML files are valid.");
            seastack::infra::cli::LogError("  - Run with --debug for detailed initialization logs.");
            result.error_message = "Chrono system initialization failed.";
            return result;
        }
        startup_line("[startup] Solver initialized");

        if (config.debug_mode && !system->GetLinks().empty()) {
            const auto asm_exit =
                system->DoAssembly(::chrono::AssemblyAnalysis::POSITION |
                                   ::chrono::AssemblyAnalysis::VELOCITY);
            if (asm_exit == ::chrono::AssemblyAnalysis::ExitFlag::NOT_CONVERGED) {
                seastack::infra::cli::LogWarning(
                    "DoAssembly(POSITION|VELOCITY) did not converge. "
                    "Joint frames or initial coordinates may be inconsistent.");
            }
        }

        // -----------------------------------------------------------------
        // 2. Setup hydrodynamic forces and display wave info
        // -----------------------------------------------------------------
        std::unique_ptr<HydroSystem> hydro_forces;
        YAMLHydroData hydro_data;
        const double loop_dt = timing.time_step;
        if (!timing.time_step_explicit) {
            seastack::infra::cli::LogWarning("simulation.time_step is not set in " + config.simulation_file +
                                             "; using the Chrono system's initial step of " +
                                             seastack::infra::FormatNumber(loop_dt, 6) + " s");
        }
        // Duration [s] of the run in its current mode: explicit, the headless
        // default, or 0 for a GUI run without end_time (it runs until stopped).
        // Evaluated where it is used, because a GUI run can fall back to headless.
        auto run_duration = [&]() {
            return timing.end_time_explicit ? timing.end_time : (nogui ? kDefaultHeadlessEndTime : 0.0);
        };
        if (!config.concise_cli) {
            // The run's timing, from its single resolution above.
            const std::string step_text = seastack::infra::FormatNumber(loop_dt, 6) + " s" +
                                          (timing.time_step_explicit ? "" : " (default)");
            seastack::infra::cli::LogInfo(
                timing.end_time_explicit || nogui
                    ? "Time: 0-" + seastack::infra::FormatNumber(run_duration(), 3) + " s, dt = " + step_text +
                          (timing.end_time_explicit ? "" : " (default end time)")
                    : "Time: dt = " + step_text + " (no end_time: runs until stopped)");
        }

#ifdef SEASTACK_HAVE_EXTERNAL
        // Rope laws first: the controller reads the rope's initial rest length,
        // and an external PTO on the same TSDA would replace the rope law.
        if (!config.ropes_file.empty()) {
            try {
                seastack::app::ApplyRopes(*system, seastack::app::LoadRopesFile(config.ropes_file));
            } catch (const std::exception& e) {
                seastack::infra::cli::LogError(e.what());
                result.error_message = e.what();
                return result;
            }
        }

        // Keep every attachment alive for the whole run (RAII owns the child
        // process + Chrono force functor). One attachment per external PTO link.
        std::vector<seastack::app::ExternalPtoAttachment> external_pto_attachments;
        if (config.has_external_pto) {
            try {
                if (!config.external_ptos.empty()) {
                    for (const auto& ep_cfg : config.external_ptos) {
                        external_pto_attachments.push_back(
                            seastack::app::ExternalPtoAttachment::Attach(
                                *system, ep_cfg, loop_dt, config.model_file));
                    }
                } else {
                    external_pto_attachments.push_back(
                        seastack::app::ExternalPtoAttachment::Attach(
                            *system, config.external_pto, loop_dt,
                            config.model_file));
                }
            } catch (const std::exception& e) {
                seastack::infra::cli::LogError(
                    std::string("external_pto attach failed: ") + e.what());
                result.error_message = e.what();
                return result;
            }
        }

        // One controller per case; it may run alongside external PTOs.
        std::unique_ptr<seastack::app::ExternalController> controller;
        if (!config.controller_file.empty()) {
            try {
                controller = std::make_unique<seastack::app::ExternalController>(
                    *system, seastack::app::LoadControllerFile(config.controller_file), loop_dt);
            } catch (const std::exception& e) {
                seastack::infra::cli::LogError(e.what());
                result.error_message = e.what();
                return result;
            }
        }
#else
        if (!config.controller_file.empty() || !config.ropes_file.empty()) {
            result.error_message =
                "controller_file and ropes_file need a build with -DSEASTACK_ENABLE_EXTERNAL=ON";
            seastack::infra::cli::LogError(result.error_message);
            return result;
        }
#endif

        std::string hydro_file_path;  // non-empty only when source is a file
        std::string hydro_yaml_text;  // text of hydro_file_path, read when the settings were parsed
        bool hydro_data_ready = false;

        if (auto* path_ptr = std::get_if<std::string>(&config.hydro_source)) {
            hydro_file_path = *path_ptr;
            if (!hydro_file_path.empty()) {
                hydro_yaml_text = ReadEntireFileUtf8(hydro_file_path);
                hydro_data = ReadHydroYAML(hydro_file_path);
                hydro_data_ready = true;
            }
        } else if (auto* data_ptr = std::get_if<YAMLHydroData>(&config.hydro_source)) {
            hydro_data = *data_ptr;
            hydro_file_path = config.hydro_yaml_path;
            hydro_yaml_text = !config.hydro_yaml_text.empty()   ? config.hydro_yaml_text
                              : !hydro_file_path.empty() ? ReadEntireFileUtf8(hydro_file_path)
                                                         : std::string();
            hydro_data_ready = true;
        }

        if (hydro_data_ready) {
            seastack::infra::debug::LogDebug(std::string("Parsed ") + std::to_string(hydro_data.bodies.size()) + " body(ies)");

            try {
                seastack::infra::debug::LogDebug("Finding Chrono bodies in system...");
                std::vector<std::shared_ptr<::chrono::ChBody>> bodies;
                for (auto& body : system->GetBodies()) {
                    bodies.push_back(body);
                }
                seastack::infra::debug::LogDebug(std::string("Found ") + std::to_string(bodies.size()) + " Chrono body(ies)");

                seastack::infra::debug::LogDebug("Initializing HydroSystem...");
                hydro_forces = SetupHydroFromYAML(hydro_data, bodies, loop_dt, run_duration(), 0.0);
                seastack::infra::debug::LogDebug("Hydrodynamic forces initialized successfully");

                // Diagnostics CSV output directory (precedence: explicit diagnostics dir,
                // HDF5 output dir, parent of hydro_yaml_path, parent of hydro file path).
                try {
                    std::filesystem::path diag_dir;
                    if (!config.diagnostics_output_directory.empty()) {
                        diag_dir = std::filesystem::path(config.diagnostics_output_directory);
                    } else if (!config.output_directory.empty()) {
                        diag_dir = std::filesystem::path(config.output_directory);
                    } else if (!config.hydro_yaml_path.empty()) {
                        diag_dir = std::filesystem::path(config.hydro_yaml_path).parent_path();
                    } else if (!hydro_file_path.empty()) {
                        diag_dir = std::filesystem::path(hydro_file_path).parent_path();
                    }
                    if (hydro_forces && !diag_dir.empty()) {
                        hydro_forces->SetDiagnosticsOutputDirectory(diag_dir.string());
                    }
                } catch (...) {}

                if (hydro_forces && config.profile_mode) {
                    hydro_forces->SetProfilingEnabled(true);
                }

                // Build now so invalid configurations stop the run cleanly instead
                // of throwing from inside the Chrono force callback.
                if (hydro_forces) {
                    try {
                        hydro_forces->BuildModel();
                    } catch (const std::exception& e) {
                        throw std::runtime_error(std::string("Invalid hydrodynamic configuration: ") + e.what());
                    } catch (...) {
                        seastack::infra::cli::LogError(
                            "Invalid hydrodynamic configuration: unexpected exception while "
                            "building the hydro model.");
                        result.error_message = "Unexpected exception while building the hydro model.";
                        return result;
                    }
                }

                // Wave CLI widgets are verbose; show only with --debug
                if (config.debug_mode) {
                    if (!hydro_data.waves.partitions.empty() ||
                        (hydro_data.waves.spreading.type != "none" && !hydro_data.waves.spreading.type.empty())) {
                        std::vector<seastack::infra::cli::WavePartitionSummary> summaries;
                        if (!hydro_data.waves.partitions.empty()) {
                            for (const auto& p : hydro_data.waves.partitions) {
                                summaries.push_back({p.spectrum_type, p.Hs, p.Tp,
                                                     p.mean_direction_deg,
                                                     p.spreading.type, p.spreading.s});
                            }
                        } else {
                            summaries.push_back({hydro_data.waves.spectrum,
                                                 hydro_data.waves.height,
                                                 hydro_data.waves.period,
                                                 hydro_data.waves.direction,
                                                 hydro_data.waves.spreading.type,
                                                 hydro_data.waves.spreading.s});
                        }
                        int n_omega = hydro_data.waves.discretization.n_omega > 0
                                    ? hydro_data.waves.discretization.n_omega
                                    : (hydro_data.waves.nfrequencies > 0
                                           ? hydro_data.waves.nfrequencies
                                           : seastack::hydro::kDefaultWaveSpectralNOmega);
                        int n_theta = hydro_data.waves.discretization.n_theta > 0
                                    ? hydro_data.waves.discretization.n_theta : 1;
                        int n_comp = 0;
                        if (hydro_forces && hydro_forces->GetWave()) {
                            const auto* wc = hydro_forces->GetWave()->GetWaveComponents();
                            if (wc) n_comp = static_cast<int>(wc->size());
                        }
                        seastack::infra::cli::ShowDirectionalWaveModel(
                            hydro_data.waves.type, summaries, n_comp, n_omega, n_theta);
                    } else {
                        seastack::infra::cli::ShowWaveModel(hydro_data.waves.type,
                                               hydro_data.waves.height,
                                               hydro_data.waves.period,
                                               hydro_data.waves.direction,
                                               hydro_data.waves.phase);
                    }
                }

            }
#if defined(SEASTACK_HAVE_HYDRO_IO)
            catch (const H5::Exception& e) {
                std::string detail = e.getFuncName() + std::string(" — ") + e.getDetailMsg();
                throw std::runtime_error("Failed to set up hydrodynamic forces: " + detail);
            }
#endif
            catch (const std::exception& e) {
                throw std::runtime_error("Failed to set up hydrodynamic forces (" +
                    (hydro_file_path.empty() ? "in-memory configuration" : hydro_file_path) + "): " + e.what());
            }
        } else {
            // No hydro source provided at all
            seastack::infra::debug::LogDebug("No hydro data provided, running without hydrodynamic forces");
            if (config.debug_mode) {
                seastack::infra::cli::ShowSummaryLine("🌊", "Type", "None (still water)", seastack::infra::LogColor::White);
            }
        }

        // -----------------------------------------------------------------
        // 3. Setup visualization
        // -----------------------------------------------------------------
        startup_line("[startup] Visualization init...");

        std::shared_ptr<seastack::viz::UI> pui;
        bool gui_init_ok = false;
        if (config.ui_override) {
            nogui = false;
            pui = config.ui_override;
            pui->Init(system.get(), "SEA-Stack test");
            gui_init_ok = true;
        } else {
            try {
                seastack::viz::ViewerBackend backend = seastack::viz::ViewerBackend::kSeastack;
                if (!seastack::viz::ParseViewerBackend(config.viewer, &backend)) {
                    seastack::infra::cli::LogWarning("[viz] Unknown viewer '" + config.viewer + "'; using seastack.");
                }
                pui = seastack::viz::CreateUI(!nogui, backend);
            } catch (...) {
                seastack::infra::cli::LogWarning("[viz] CreateUI failed: " +
                                                 seastack::viz::CurrentExceptionMessage());
            }
        }

        if (pui && !nogui && !config.ui_override) {
            // Start-up viewer options from simulation.visualization (all optional):
            //   theme: dark | light       initial theme (switchable in the GUI)
            //   body_colors: model | palette   model (default) keeps colours set in the
            //                                  model YAML; palette repaints every body
            //   mooring_tension_range: [min, max]   fixed tension colour range [N]
            // The Chrono key enable_shadows is ignored: Chrono VSG shadows crash
            // when SEA-Stack adds its water and mooring meshes after Initialize().
            seastack::viz::ViewerOptions viewer_options;
            try {
                const YAML::Node sim_yaml = YAML::LoadFile(config.simulation_file);
                if (sim_yaml["simulation"] && sim_yaml["simulation"]["visualization"]) {
                    const YAML::Node vis = sim_yaml["simulation"]["visualization"];
                    if (vis["theme"]) {
                        const std::string theme = vis["theme"].as<std::string>();
                        if (seastack::viz::ParseVisualTheme(theme, &viewer_options.theme)) {
                            viewer_options.theme_from_model = true;
                        } else {
                            seastack::infra::cli::LogWarning("Unknown visualization.theme '" + theme +
                                                             "' (expected dark or light); using dark");
                        }
                    }
                    if (vis["body_colors"]) {
                        const std::string colors = vis["body_colors"].as<std::string>();
                        viewer_options.use_model_colors = (colors == "model");
                        if (colors != "model" && colors != "palette") {
                            seastack::infra::cli::LogWarning("Unknown visualization.body_colors '" + colors +
                                                             "' (expected model or palette); using model");
                        }
                    }
                    if (vis["mooring_tension_range"]) {
                        const YAML::Node range = vis["mooring_tension_range"];
                        const bool valid = range.IsSequence() && range.size() == 2 &&
                                           range[1].as<double>() > range[0].as<double>() &&
                                           range[0].as<double>() >= 0.0;
                        if (valid) {
                            viewer_options.has_mooring_tension_range = true;
                            viewer_options.mooring_tension_min = range[0].as<float>();
                            viewer_options.mooring_tension_max = range[1].as<float>();
                        } else {
                            seastack::infra::cli::LogWarning(
                                "visualization.mooring_tension_range must be [min, max] in N with "
                                "0 <= min < max; using auto range");
                        }
                    }
                }
            } catch (const std::exception& e) {
                seastack::infra::cli::LogWarning(std::string("Ignoring invalid visualization options: ") + e.what());
            }
            pui->SetViewerOptions(viewer_options);

            try {
                pui->Init(system.get(), "SEA-Stack YAML");
                gui_init_ok = true;
            } catch (...) {
                seastack::infra::cli::LogWarning("[viz] GUI initialization failed: " +
                                                 seastack::viz::CurrentExceptionMessage());
                pui.reset();
            }
        }

        if (!pui) {
            if (!nogui) {
                seastack::infra::cli::LogWarning(
                    "[viz] Visualization unavailable — falling back to headless mode. "
                    "The simulation will continue without a GUI window.");
                seastack::infra::cli::LogWarning(
                    "[viz] To suppress this warning, run with --nogui.");
                nogui = true;
            }
            pui = seastack::viz::CreateUI(false);
            pui->Init(system.get(), "SEA-Stack");
        }

        seastack::viz::UI& ui = *pui;

        if (gui_init_ok) {
            // The GUI frames the model automatically. An explicit camera in
            // simulation.visualization.camera (location and target [m], world
            // frame, Chrono YAML keys) overrides that default.
            try {
                const YAML::Node sim_yaml = YAML::LoadFile(config.simulation_file);
                YAML::Node camera;
                if (sim_yaml["simulation"] && sim_yaml["simulation"]["visualization"]) {
                    camera = sim_yaml["simulation"]["visualization"]["camera"];
                }
                if (camera && camera["location"] && camera["target"]) {
                    const auto loc = camera["location"].as<std::vector<double>>();
                    const auto tgt = camera["target"].as<std::vector<double>>();
                    if (loc.size() == 3 && tgt.size() == 3) {
                        ui.SetCamera(loc[0], loc[1], loc[2], tgt[0], tgt[1], tgt[2]);
                    } else {
                        seastack::infra::cli::LogWarning(
                            "visualization.camera location/target must have 3 components; using automatic framing");
                    }
                }
            } catch (const std::exception& e) {
                seastack::infra::cli::LogWarning(std::string("Camera setup failed: ") + e.what());
            }

            try {
                if (hydro_forces) {
                    auto wave_ptr = hydro_forces->GetWave();
                    if (wave_ptr) {
                        ui.SetWaveModel(wave_ptr);
                    }
                }
            } catch (const std::exception& e) {
                seastack::infra::cli::LogWarning(std::string("Wave visualization setup failed: ") + e.what());
            }

#ifdef SEASTACK_HAVE_MOORDYN
            if (hydro_forces && hydro_data.moordyn_enabled && !hydro_data.moordyn_input_file.empty()) {
                ui.SetMooringLineProvider([&hydro_forces]() {
                    return hydro_forces->GetMooringLineStates();
                });
                ui.SetMooringVisualizationRadii(hydro_data.moordyn_visualization_line_radius,
                                                 hydro_data.moordyn_visualization_endpoint_radius,
                                                 hydro_data.moordyn_visualization_node_marker_radius);
            }
#endif
            if (hydro_forces) {
                ui.SetHydroForces(hydro_forces.get());
            }
        }

        if (gui_init_ok) {
            startup_line("[startup] Visualization: GUI ready");
        } else {
            startup_line("[startup] Visualization: headless mode");
        }

        // -----------------------------------------------------------------
        // 4. System Readiness Summary (verbose layout only with --debug)
        // -----------------------------------------------------------------
        if (config.debug_mode) {
            seastack::infra::cli::ShowSectionSeparator();

            seastack::infra::cli::LogSuccess("✅ Chrono system initialized — ready to begin simulation loop");
            seastack::infra::cli::ShowEmptyLine();

            std::vector<std::string> system_info_lines;
            system_info_lines.push_back(seastack::infra::cli::CreateAlignedLine("🔗", "Bodies", std::to_string(system->GetBodies().size())));
            system_info_lines.push_back(seastack::infra::cli::CreateAlignedLine("⚙️", "Constraints", std::to_string(system->GetLinks().size())));
            system_info_lines.push_back(seastack::infra::cli::CreateAlignedLine("⏱️", "Time Step", seastack::infra::FormatNumber(loop_dt, 4) + " s"));

            int num_bodies = system->GetBodies().size();
            int approx_dof = num_bodies * 6;
            system_info_lines.push_back(seastack::infra::cli::CreateAlignedLine("🎯", "Est. Degrees of Freedom", std::to_string(approx_dof)));

            seastack::infra::cli::ShowSectionBox("System Configuration", system_info_lines);
        }

        if (config.debug_mode) {
            seastack::infra::cli::ShowEmptyLine();
            std::vector<std::string> solver_info_lines;

            auto solver = system->GetSolver();
            if (solver) {
                solver_info_lines.push_back(seastack::infra::cli::CreateAlignedLine("🔧", "Solver Type", "ChSolver (default)"));
                solver_info_lines.push_back(seastack::infra::cli::CreateAlignedLine("🎯", "Max Iterations", "150 (default)"));
                solver_info_lines.push_back(seastack::infra::cli::CreateAlignedLine("📐", "Tolerance", "1e-10 (default)"));
                try {
                    solver_info_lines.push_back(seastack::infra::cli::CreateAlignedLine("🔍", "Solver State", "Active"));
                } catch (...) {
                    solver_info_lines.push_back(seastack::infra::cli::CreateAlignedLine("🔍", "Solver State", "Unknown"));
                }
            } else {
                solver_info_lines.push_back(seastack::infra::cli::CreateAlignedLine("⚠️", "Solver", "No solver detected"));
            }

            solver_info_lines.push_back(seastack::infra::cli::CreateAlignedLine("📊", "System DOF", "Computing..."));

            seastack::infra::cli::ShowSectionBox("Solver Configuration", solver_info_lines);
        }

        // -----------------------------------------------------------------
        // 5. HDF5 exporter (always created for PTO metrics; uses a temp
        //    directory when per-cell output is not requested)
        // -----------------------------------------------------------------
        std::unique_ptr<seastack::chrono::SimulationExporter> exporter;
        bool export_detailed_hydro = false;
        std::filesystem::path resolved_output_dir;
        bool using_temp_exporter = false;
        {
            try {
                if (!config.output_directory.empty()) {
                    resolved_output_dir = std::filesystem::path(config.output_directory);
                } else {
                    resolved_output_dir = std::filesystem::temp_directory_path() /
                        ("seastack_metrics_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
                    using_temp_exporter = true;
                }
                std::error_code ec;
                std::filesystem::create_directories(resolved_output_dir, ec);
                if (!using_temp_exporter) {
                    startup_line(std::string("[startup] Output directory: ") + resolved_output_dir.string());
                }

                std::string wave_type = hydro_data.waves.type.empty() ? std::string("still") : hydro_data.waves.type;
                std::filesystem::path output_h5 = resolved_output_dir / (std::string("results.") + wave_type + ".h5");

                seastack::chrono::SimulationExporter::Options exp_opts;
                exp_opts.output_path = output_h5.generic_string();
                exp_opts.input_model_file = config.model_file;
                exp_opts.input_simulation_file = config.simulation_file;
                if (!hydro_file_path.empty()) {
                    exp_opts.input_hydro_file = hydro_file_path;
                }
                exp_opts.output_directory = resolved_output_dir.generic_string();
                exp_opts.scenario_type = wave_type;
                exp_opts.export_config = config.export_config;
                exp_opts.log_final_output_path = false;

                if (!using_temp_exporter) {
                    persisted_hdf5_path = output_h5.generic_string();
                } else {
                    artifact_note_text =
                        "No persistent HDF5 (add output directory in setup to save results).";
                }

                // CLI --output-level overrides YAML
                if (!config.cli_output_level.empty()) {
                    if (config.cli_output_level == "compact")       exp_opts.export_config.level = seastack::chrono::ExportLevel::kCompact;
                    else if (config.cli_output_level == "detailed") exp_opts.export_config.level = seastack::chrono::ExportLevel::kDetailed;
                    else                                            exp_opts.export_config.level = seastack::chrono::ExportLevel::kStandard;
                }
                {
                    std::string model_text = ReadEntireFileUtf8(config.model_file);
                    if (!model_text.empty()) {
                        exp_opts.model_yaml = std::move(model_text);
                    } else if (!config.model_file.empty()) {
                        seastack::infra::cli::LogWarning(
                            std::string("[startup] Could not read model file for exporter (damping recovery / provenance): ")
                            + config.model_file);
                    }
                }
                // Hydro and setup YAML (provenance). A campaign cell runs the template
                // with its wave settings replaced; the text is then labelled as a
                // template, and /inputs/simulation/waves records the simulated sea.
                if (hydro_data_ready && !hydro_file_path.empty()) {
                    if (!hydro_yaml_text.empty()) {
                        exp_opts.hydro_yaml = hydro_yaml_text;
                        if (std::holds_alternative<YAMLHydroData>(config.hydro_source)) {
                            exp_opts.hydro_yaml_role =
                                "template: the campaign cell replaced waves.height, waves.period, "
                                "waves.direction and waves.seed in these settings; "
                                "/inputs/simulation/waves records the simulated sea";
                        }
                    } else {
                        seastack::infra::cli::LogWarning(
                            "[startup] Could not read hydro file for provenance: " + hydro_file_path);
                    }
                }
                if (!config.setup_file.empty()) {
                    exp_opts.setup_yaml_text = ReadEntireFileUtf8(config.setup_file);
                    exp_opts.setup_yaml_path = config.setup_file;
                }
                if (hydro_data_ready) {
                    FillWaveSummary(hydro_data.waves, exp_opts);
                }
                exp_opts.time_step_source = timing.time_step_explicit
                                                ? "simulation file"
                                                : "default: initial step of the Chrono system "
                                                  "(simulation.time_step not set)";
                exp_opts.duration_source = timing.end_time_explicit ? "simulation file"
                                           : nogui ? "default: headless end time (simulation.end_time not set)"
                                                   : "not set: GUI run until stopped (simulation.end_time "
                                                     "not set); duration is 0";
                exporter = std::make_unique<seastack::chrono::SimulationExporter>(exp_opts);

                if (exp_opts.export_config.level == seastack::chrono::ExportLevel::kDetailed && hydro_forces) {
                    std::vector<std::string> names;
                    for (const auto& body : hydro_forces->GetBodies()) {
                        names.push_back(body->GetName());
                    }
                    exporter->SetHydroBodyNames(std::move(names));
                    hydro_forces->SetPerComponentCaptureEnabled(true);
                    export_detailed_hydro = true;
                }

                const double duration_hint = run_duration();
                exporter->WriteSimulationInfo(system.get(), std::string(""), std::filesystem::path(config.model_file).filename().generic_string(), loop_dt, duration_hint);
                exporter->WriteModel(system.get());
                {
                    int est_steps = 0;
                    if (duration_hint > 0.0 && loop_dt > 0.0) {
                        int dec = std::max(1, exp_opts.export_config.decimation);
                        est_steps = static_cast<int>(duration_hint / (loop_dt * dec));
                    }
                    exporter->BeginResults(system.get(), est_steps);
                }

                if (hydro_forces) {
                    auto wave_ptr = hydro_forces->GetWave();
                    if (wave_ptr && wave_ptr->GetWaveMode() == WaveMode::kIrregular) {
                        try {
                            auto ldwf = std::dynamic_pointer_cast<LinearDirectionalWaveField>(wave_ptr);
                            if (ldwf) {
                                std::vector<double> f = ldwf->GetFrequenciesHz();
                                std::vector<double> S = ldwf->GetSpectralDensityEstimate();
                                auto [tvec, eta] = ldwf->ComputeElevationTimeSeries(0.0, duration_hint, loop_dt);
                                exporter->WriteIrregularInputs(f, S, tvec, eta);
                            }
                        }
#if defined(SEASTACK_HAVE_HYDRO_IO)
                        catch (const H5::Exception& e) {
                            seastack::infra::cli::LogWarning("Wave spectrum and input elevation not written (HDF5: " +
                                                             e.getDetailMsg() + "); the results are unaffected.");
                        }
#endif
                        catch (const std::exception& e) {
                            seastack::infra::cli::LogWarning(std::string("Wave spectrum and input elevation not "
                                                                         "written (") +
                                                             e.what() + "); the results are unaffected.");
                        }
                    }
                }

                // Visual scene and wave components for `run_seastack --replay`.
                // Optional: a failure here drops only the replay data.
                try {
                    const auto wave_ptr = hydro_forces ? hydro_forces->GetWave() : nullptr;
                    const auto* comps = wave_ptr ? wave_ptr->GetWaveComponents() : nullptr;
                    if (comps != nullptr && !comps->empty()) {
                        std::vector<double> om, kk, am, ph, dir;
                        for (const auto& c : *comps) {
                            om.push_back(c.omega);
                            kk.push_back(c.k);
                            am.push_back(c.amplitude);
                            ph.push_back(c.phase);
                            dir.push_back(c.direction);
                        }
                        exporter->WriteWaveComponents(om, kk, am, ph, dir);
                    }
                    const double gravity = wave_ptr ? wave_ptr->GetGravity()
                                                    : system->GetGravitationalAcceleration().Length();
                    exporter->WriteVisualization(system.get(), wave_ptr ? wave_ptr->GetRampDuration() : 0.0,
                                                 wave_ptr ? wave_ptr->GetWaterDepth() : 0.0, gravity,
                                                 gui_init_ok);
                    if (config.test_fail_visual_recording) {
                        throw std::runtime_error("injected visual recording failure");
                    }
                    exporter->RecordVisualizationForces(
                        seastack::chrono::MakeHydroForceProvider(hydro_forces.get()));
                }
#if defined(SEASTACK_HAVE_HYDRO_IO)
                catch (const H5::Exception& e) {
                    seastack::infra::cli::LogWarning("Replay data not written (HDF5: " + e.getFuncName() +
                                                     " - " + e.getDetailMsg() + "); the results are unaffected.");
                    exporter->DiscardVisualization();
                }
#endif
                catch (...) {
                    seastack::infra::cli::LogWarning("Replay data not written (" +
                                                     seastack::viz::CurrentExceptionMessage() +
                                                     "); the results are unaffected.");
                    exporter->DiscardVisualization();
                }
            }
#if defined(SEASTACK_HAVE_HYDRO_IO)
            catch (const H5::Exception& e) {
                std::string detail = e.getFuncName() + std::string(" — ") + e.getDetailMsg();
                throw std::runtime_error("Could not initialize results in " + resolved_output_dir.string() + ": " + detail);
            }
#endif
            catch (const std::exception& e) {
#ifdef SEASTACK_HAVE_HYDRO_IO
                throw std::runtime_error("Could not initialize results in " + resolved_output_dir.string() + ": " + e.what());
#else
                seastack::infra::cli::LogWarning(std::string("HDF5 exporter disabled: ") + e.what());
                exporter.reset();
#endif
            }
        }

        // -----------------------------------------------------------------
        // 5b. Runtime controls: TSDA/RSDA parameters changed from the GUI or
        //     a schedule file, applied at step boundaries and logged.
        // -----------------------------------------------------------------
        seastack::chrono::RuntimeControls runtime_controls(system.get());
#ifdef SEASTACK_HAVE_EXTERNAL
        for (const auto& link : system->GetLinks()) {
            auto* tsda = dynamic_cast<::chrono::ChLinkTSDA*>(link.get());
            if (tsda && std::dynamic_pointer_cast<seastack::app::TensionOnlyRopeForce>(tsda->GetForceFunctor())) {
                const std::string prefix = "tsda." + tsda->GetName() + ".";
                runtime_controls.SetOwner(prefix + "spring_coefficient", "tension-only rope (ropes file)");
                runtime_controls.SetOwner(prefix + "damping_coefficient", "tension-only rope (ropes file)");
            }
        }
        if (controller) {
            for (const auto& channel : controller->actuator_names()) {
                runtime_controls.SetOwner(channel, "controller");
            }
        }
#endif
        // Applied sea changes go to /events/waves (replay redraws them).
        seastack::chrono::SimulationExporter* const wave_log = exporter.get();
        // Live wave height. The wave's amplitude envelope e(t) scales every
        // component in all excitation paths (FD, IRF, NLFK) and the drawn sea.
        // A change ramps in over two dominant wave periods (10 s if unknown) so
        // the excitation does not jump.
        if (hydro_forces && hydro_forces->GetWave() &&
            hydro_forces->GetWave()->GetWaveMode() != WaveMode::kNoWave) {
            const std::shared_ptr<WaveBase> wave = hydro_forces->GetWave();
            const auto& ws = hydro_data.waves;
            seastack::chrono::RuntimeParameter p;
            p.element = "waves";
            p.min_value = 0.0;
            if (ws.partitions.empty() && ws.eta_file.empty() && ws.height > 0.0) {
                // One sea state: H (regular) or Hs (spectral), both proportional to e.
                const bool regular = wave->GetWaveMode() == WaveMode::kRegular;
                p.id = "waves.height";
                p.field = "height";
                p.label = regular ? "H" : "Hs";
                p.units = "m";
                p.default_value = ws.height;
                p.source = "hydro YAML";
            } else {
                // Several partitions or an imported record: no single height to show.
                p.id = "waves.height_scale";
                p.field = "height_scale";
                p.label = "Scale";
                p.units = "-";
                p.default_value = 1.0;
                p.source = "1 = sea state of the hydro YAML";
            }
            p.value = p.default_value;
            const double reference = p.default_value;
            const double period = wave->GetCharacteristicPeriod();
            const double transition = period > 0.0 ? 2.0 * period : 10.0;
            const std::shared_ptr<seastack::hydro::AmplitudeEnvelope> envelope = wave->GetAmplitudeEnvelope();
            const std::string id = p.id;
            runtime_controls.AddParameter(p, [envelope, reference, transition, wave_log, id](double value,
                                                                                              double time) {
                const double end = envelope->RampTo(time, value / reference, transition);
                if (wave_log) {
                    seastack::chrono::WaveChangeRecord change;
                    change.start_time_s = time;
                    change.duration_s = transition;
                    change.kind = "height";
                    change.parameter = id;
                    change.value = value;
                    change.envelope_target = value / reference;
                    wave_log->AddWaveChange(std::move(change));
                }
                return end;
            });
        }
        // Live wave period and direction (one regular or spectral sea state).
        // A change samples the sea again with the new value and crossfades to
        // it over two dominant periods (the longer of the old and new one),
        // keeping each component's phase at the origin when the component
        // count is unchanged (see CrossfadeTo). It is refused while a
        // crossfade runs, or when the BEM data does not cover the new sea
        // (CheckSeaStateChange). Eta-file seas and partitions have no single
        // period or direction to change.
        if (hydro_forces) {
            const auto field = std::dynamic_pointer_cast<LinearDirectionalWaveField>(hydro_forces->GetWave());
            const auto& ws = hydro_data.waves;
            if (field && ws.partitions.empty() && ws.eta_file.empty() && ws.period > 0.0) {
                const bool regular = field->GetWaveMode() == WaveMode::kRegular;
                auto sea = std::make_shared<seastack::hydro::SeaStateDefinition>(
                    seastack::chrono::SeaStateDefinitionFromYAML(ws));
                const seastack::hydro::SeaStateChangeLimits limits = hydro_forces->GetSeaStateChangeLimits();
                // `sea` with its period [s] or direction [deg] set to `value`.
                auto modified = [sea, regular](const std::string& what, double value) {
                    seastack::hydro::SeaStateDefinition def = *sea;
                    if (what == "period") {
                        if (regular) {
                            def.omega = seastack::kTwoPi / value;
                        } else {
                            def.partitions[0].spectrum.Tp = value;
                        }
                    } else if (regular) {
                        def.direction_deg = value;
                    } else {
                        def.partitions[0].spreading.mean_direction_deg = value;
                    }
                    return def;
                };
                // True if `value` is the period [s] or direction [deg] now in effect.
                auto unchanged = [sea, regular](const std::string& what, double value) {
                    double current = 0.0;
                    if (what == "period") {
                        current = regular ? seastack::kTwoPi / sea->omega : sea->partitions[0].spectrum.Tp;
                    } else {
                        current = regular ? sea->direction_deg : sea->partitions[0].spreading.mean_direction_deg;
                    }
                    return std::abs(value - current) <= 1e-12 * std::max(1.0, std::abs(current));
                };
                auto check = [field, modified, unchanged, limits](const std::string& what, double value,
                                                                  double time) -> std::string {
                    if (what == "period" && !(value > 0.0)) {
                        return "the period must be > 0";
                    }
                    if (unchanged(what, value)) {
                        return "";  // nothing to change, nothing to check
                    }
                    if (field->IsCrossfading(time)) {
                        return "the last period or direction change is still fading in";
                    }
                    std::vector<seastack::hydro::WaveComponent> proposed;
                    try {
                        proposed = seastack::hydro::ComponentSampler::Build(modified(what, value));
                    } catch (const std::exception& e) {
                        return e.what();
                    }
                    const auto kind = (what == "period") ? seastack::hydro::SeaStateChangeKind::kPeriod
                                                         : seastack::hydro::SeaStateChangeKind::kDirection;
                    return seastack::hydro::CheckSeaStateChange(kind, proposed, limits);
                };
                auto apply = [field, modified, unchanged, sea, wave_log](const std::string& what, double value,
                                                                         double time) {
                    if (unchanged(what, value)) {
                        return time;  // no new component set: the sea and its cost stay as they are
                    }
                    const seastack::hydro::SeaStateDefinition def = modified(what, value);
                    auto components = seastack::hydro::ComponentSampler::Build(def);
                    double new_period = 0.0;
                    double max_amplitude = -1.0;
                    for (const auto& c : components) {
                        if (c.amplitude > max_amplitude && c.omega > 0.0) {
                            max_amplitude = c.amplitude;
                            new_period = seastack::kTwoPi / c.omega;
                        }
                    }
                    const double period = std::max(field->GetCharacteristicPeriod(), new_period);
                    *sea = def;
                    const size_t n_new = components.size();
                    const double duration = period > 0.0 ? 2.0 * period : 10.0;
                    const double end = field->CrossfadeTo(std::move(components), time, duration);
                    if (wave_log) {
                        seastack::chrono::WaveChangeRecord change;
                        change.start_time_s = time;
                        change.duration_s = duration;
                        change.kind = what;
                        change.parameter = "waves." + what;
                        change.value = value;
                        const auto& all = *field->GetWaveComponents();
                        for (size_t i = all.size() - n_new; i < all.size(); ++i) {
                            change.omega_rad_s.push_back(all[i].omega);
                            change.k_rad_m.push_back(all[i].k);
                            change.amplitude_m.push_back(all[i].amplitude);
                            change.phase_rad.push_back(all[i].phase);
                            change.direction_rad.push_back(all[i].direction);
                        }
                        wave_log->AddWaveChange(std::move(change));
                    }
                    return end;
                };
                for (const std::string what : {"period", "direction"}) {
                    seastack::chrono::RuntimeParameter q;
                    q.element = "waves";
                    q.id = "waves." + what;
                    q.field = what;
                    if (what == "period") {
                        q.label = regular ? "T" : "Tp";
                        q.units = "s";
                        q.default_value = ws.period;
                        q.min_value = 0.0;
                    } else {
                        q.label = "Direction";
                        q.units = "deg";
                        q.default_value = ws.direction;
                        q.min_value = -std::numeric_limits<double>::infinity();
                    }
                    q.value = q.default_value;
                    q.source = "hydro YAML";
                    runtime_controls.AddParameter(
                        q, [apply, what](double value, double time) { return apply(what, value, time); },
                        [check, what](double value, double time) { return check(what, value, time); });
                }
            }
        }
        if (exporter) {
            seastack::chrono::SimulationExporter* exp = exporter.get();
            runtime_controls.SetChangeCallback([exp](const seastack::chrono::RuntimeParameter& p) {
                exp->UpdateLinkParameter(p.link_name, p.field, p.value);
            });
        }
        if (!config.schedule_file.empty()) {
            try {
                const auto schedule = seastack::chrono::ReadRuntimeSchedule(config.schedule_file);
                runtime_controls.LoadSchedule(schedule, system->GetChTime(), loop_dt);
                seastack::infra::cli::LogInfo("Schedule: " + std::to_string(schedule.commands.size()) +
                                              " parameter change(s) from " + config.schedule_file);
            } catch (const std::exception& e) {
                seastack::infra::cli::LogError(e.what());
                result.error_message = e.what();
                return result;
            }
        }
        // Where the GUI writes the schedule of its edits (next to the results).
        std::string schedule_export_path;
        if (!persisted_hdf5_path.empty()) {
            std::filesystem::path p(persisted_hdf5_path);
            schedule_export_path = (p.parent_path() / (p.stem().string() + ".schedule.yaml")).generic_string();
        }
        if (gui_init_ok) {
            ui.SetRuntimeControls(&runtime_controls, schedule_export_path, loop_dt);
        }

        // -----------------------------------------------------------------
        // 6. Run simulation
        // -----------------------------------------------------------------
        // Display elevation at the origin (wave-field ramp, envelope and
        // crossfade weights), kept for /events/waves.
        const std::shared_ptr<WaveBase> incident_wave = hydro_forces ? hydro_forces->GetWave() : nullptr;
        auto record_incident_elevation = [&exporter, &system, &incident_wave]() {
            if (exporter && incident_wave && exporter->LastStepWasRecorded()) {
                const double t = system->GetChTime();
                exporter->RecordIncidentElevation(incident_wave->GetExcitationRampForVisualization(t) *
                                                  incident_wave->GetElevation(Eigen::Vector3d::Zero(), t));
            }
        };

        startup_line("[startup] Entering simulation loop");
        bool first_step = true;
        int step_count = 0;
        double initial_time = system->GetChTime();
        double previous_time = initial_time;
        bool diverged = false;
        // Set when a step throws (solver error, external module failure);
        // the run then stops early and must not report success.
        std::string step_error;

        std::shared_ptr<::chrono::ChBody> first_body = nullptr;
        if (!system->GetBodies().empty()) {
            first_body = system->GetBodies()[0];
        }

        // GUI: stop at an explicit end_time only (0 = none). Headless: explicit or default.
        const double yaml_end_time = timing.end_time_explicit ? timing.end_time : 0.0;

        // run_seastack steps via DoStepDynamics directly (not
        // ChParserMbsYAML::Advance), so the YAML enforce_realtime flag has no
        // effect. The GUI always starts at 1x (real time) and the speed is set
        // at runtime from the toolbar. Headless runs always run as fast as
        // possible.

        // Diagnostic dump: compare system state to compiled regression tests.
        if (config.debug_mode) {
            std::ostringstream diag;
            diag << "[pre-step diag] Timestepper type id = "
                 << static_cast<int>(system->GetTimestepper()->GetType())
                 << ", Solver type id = " << static_cast<int>(system->GetSolver()->GetType()) << "\n";
            for (const auto& b : system->GetBodies()) {
                auto p = b->GetPos();
                diag << "  body '" << b->GetName()
                     << "' fixed=" << b->IsFixed()
                     << " mass=" << b->GetMass()
                     << " pos=(" << p.x() << "," << p.y() << "," << p.z() << ")"
                     << " offset_w=" << b->GetOffset_w() << "\n";
            }
            seastack::infra::debug::LogDebug(diag.str());
        }

        // Wall-time breakdown (SIM-161): total elapsed = setup + active + paused
        // (+ export). Active is the time spent stepping; GUI pauses, waiting
        // before Play and idling after end_time count as paused.
        const auto loop_start = std::chrono::steady_clock::now();
        double active_wall_s = 0.0;

        if (nogui) {
            // Nothing draws the Chrono system in a headless run, and the replay
            // scene above already holds the description of every spring and
            // cable. Without this, Chrono rebuilds each spring coil every step.
            const int links_without_shapes = seastack::chrono::RemoveLinkVisualShapes(*system);
            if (links_without_shapes > 0) {
                seastack::infra::debug::LogDebug("Headless run: removed the visual shapes of " +
                                                 std::to_string(links_without_shapes) + " link(s)");
            }

            const double end_time_bound = timing.HeadlessEndTime();
            if (!timing.end_time_explicit) {
                seastack::infra::cli::LogInfo("simulation.end_time is not set in " + config.simulation_file +
                                              "; the headless run stops at the default " +
                                              seastack::infra::FormatNumber(kDefaultHeadlessEndTime, 1) + " s");
            }
            const double remaining_time = std::max(0.0, end_time_bound - initial_time);
            const size_t total_steps_est = static_cast<size_t>(std::max(1.0, std::ceil(remaining_time / std::max(1e-12, loop_dt))));
            size_t last_progress_step = 0;

            seastack::infra::cli::ShowProgress(0, total_steps_est,
                std::string("t=") + seastack::infra::FormatNumber(initial_time, 2) + " / " +
                seastack::infra::FormatNumber(end_time_bound, 2));

            while (system->GetChTime() < end_time_bound) {
                double current_time = system->GetChTime();
                try {
                    if (config.profile_mode) { t = std::chrono::steady_clock::now(); }
                    runtime_controls.ApplyDue(step_count, system->GetChTime());
#ifdef SEASTACK_HAVE_EXTERNAL
                    if (controller) {
                        controller->BeforeStep(system->GetChTime());
                    }
#endif
                    system->DoStepDynamics(loop_dt);
                    if (config.profile_mode) { prof_loop_seconds += std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::steady_clock::now() - t).count(); }
                    step_count++;
                    if (exporter) {
                        if (config.profile_mode) { t = std::chrono::steady_clock::now(); }
                        exporter->RecordStep(system.get());
                        record_incident_elevation();
#ifdef SEASTACK_HAVE_MOORDYN
                        if (hydro_forces) {
                            exporter->RecordMooringLines(hydro_forces->GetMooringLineStates());
                        }
#endif
                        if (export_detailed_hydro) {
                            exporter->RecordHydroForces(hydro_forces->GetLastComponentForces());
                        }
                        if (config.profile_mode) { prof_export_seconds += std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::steady_clock::now() - t).count(); }
                    }
                    if (step_count == 1 || step_count - static_cast<int>(last_progress_step) >= 25) {
                        const size_t current_steps = static_cast<size_t>(std::min<double>(total_steps_est, std::ceil((system->GetChTime() - initial_time) / std::max(1e-12, loop_dt))));
                        std::string msg = std::string("t=") + seastack::infra::FormatNumber(system->GetChTime(), 2) + " / " +
                                          seastack::infra::FormatNumber(end_time_bound, 2);
                        seastack::infra::cli::ShowProgress(current_steps, total_steps_est, msg);
                        last_progress_step = static_cast<size_t>(step_count);
                    }
                    previous_time = current_time;

                    if (hydro_forces && hydro_forces->HasDiverged()) {
                        seastack::infra::cli::StopProgress();
                        seastack::infra::cli::LogError("Simulation diverged — terminating. See above for details.");
                        diverged = true;
                        break;
                    }
                } catch (const std::exception& e) {
                    seastack::infra::cli::StopProgress();
                    seastack::infra::cli::LogError(std::string("🔥 Exception during DoStepDynamics at step ") + std::to_string(step_count) + ": " + e.what());
                    seastack::infra::cli::LogError(std::string("Simulation time: ") + seastack::infra::FormatNumber(current_time, 6) + " s");
                    seastack::infra::cli::LogError(std::string("Step size: ") + seastack::infra::FormatNumber(loop_dt, 6) + " s");
                    step_error = e.what();
                    break;
                } catch (...) {
                    seastack::infra::cli::StopProgress();
                    seastack::infra::cli::LogError(std::string("🔥 Unknown exception during DoStepDynamics at step ") + std::to_string(step_count));
                    seastack::infra::cli::LogError(std::string("Simulation time: ") + seastack::infra::FormatNumber(current_time, 6) + " s");
                    step_error = "unknown exception during DoStepDynamics";
                    break;
                }
            }
            // Finalize progress line
            if (system->GetChTime() >= end_time_bound - 1e-9) {
                const std::string fin_msg =
                    std::string("t=") + seastack::infra::FormatNumber(system->GetChTime(), 2) + " / " +
                    seastack::infra::FormatNumber(end_time_bound, 2);
                seastack::infra::cli::ShowProgress(total_steps_est, total_steps_est, fin_msg);
            } else {
                seastack::infra::cli::StopProgress();
            }
            active_wall_s =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - loop_start).count();
        } else {
            // GUI-driven loop
            startup_line("Tip: if the GUI becomes unresponsive, try --nogui for headless mode.");

            // Playback pacing. The pacer only decides how many fixed-dt steps
            // to take per rendered frame; it never changes loop_dt, so results
            // are identical at every playback speed.
            using SteadyClock = std::chrono::steady_clock;
            const auto pacing_epoch = SteadyClock::now();
            auto wall_seconds = [&pacing_epoch]() {
                return std::chrono::duration<double>(SteadyClock::now() - pacing_epoch).count();
            };
            constexpr double kGuiFrameWallBudget = 1.0 / 30.0;  // max stepping time per frame [s]
            constexpr double kGuiRunningFrameRate = 60.0;       // frame cap while paced [Hz]
            constexpr double kGuiPausedFrameRate = 30.0;        // frame cap while paused [Hz]
#ifdef _WIN32
            // Default Windows timer resolution (~15.6 ms) makes 60 Hz frame
            // pacing visibly uneven; request 1 ms while the GUI loop runs.
            timeBeginPeriod(1);
#endif
            ui.playbackSpeed = 1.0;
            seastack::viz::SimulationPacer pacer;
            seastack::viz::RunClock run_clock;
            double paced_speed = ui.playbackSpeed;
            bool was_stepping = false;
            ui.runStatus.end_time = yaml_end_time;
            ui.runStatus.time_step = loop_dt;
            ui.runStatus.sim_time = system->GetChTime();

            // Start of the previous frame, used to accumulate active wall time
            // over whole frames (stepping + rendering + pacing wait).
            double prev_frame_wall = wall_seconds();
            double prev_frame_sim = system->GetChTime();

            bool announced_end_time = false;
            // Drawing a frame must not lose the run: a viewer error ends the
            // loop as closing the window would, and the results are still written.
            std::string viewer_error;
            auto gui_running = [&]() {
                try {
                    return ui.IsRunning(loop_dt);
                } catch (...) {
                    viewer_error = seastack::viz::CurrentExceptionMessage();
                }
                return false;
            };
            while (gui_running()) {
                const double frame_wall_start = wall_seconds();
                if (was_stepping) {
                    run_clock.AddActiveInterval(prev_frame_wall, frame_wall_start,
                                                system->GetChTime() - prev_frame_sim);
                    ui.runStatus.active_wall_time = run_clock.ActiveWallTime();
                    ui.runStatus.achieved_speed = run_clock.AchievedSpeed();
                    ui.runStatus.has_achieved_speed = run_clock.HasAchievedSpeed();
                }
                prev_frame_wall = frame_wall_start;
                prev_frame_sim = system->GetChTime();

                if (yaml_end_time > 0.0 && system->GetChTime() >= yaml_end_time) {
                    // Keep the window open at end_time; do not quit (that looks like a crash).
                    if (ui.simulationStarted) {
                        ui.simulationStarted = false;
                    }
                    ui.runStatus.finished = true;
                    if (!announced_end_time) {
                        seastack::infra::cli::LogInfo(
                            std::string("Reached configured end_time: ") +
                            seastack::infra::FormatNumber(yaml_end_time, 3) +
                            " s. Paused — close the window when finished.");
                        announced_end_time = true;
                    }
                }

                // Re-anchor pacing when stepping starts or the speed changes,
                // so paused time or an old speed never causes a catch-up burst.
                if (ui.simulationStarted && (!was_stepping || ui.playbackSpeed != paced_speed)) {
                    pacer.SetSpeed(ui.playbackSpeed);
                    pacer.Reset(system->GetChTime(), frame_wall_start);
                    run_clock.ResetSpeedWindow();
                    paced_speed = ui.playbackSpeed;
                }
                was_stepping = ui.simulationStarted;

                if (!ui.simulationStarted) {
                    ui.runStatus.steps_last_frame = 0;
                    ui.runStatus.falling_behind = false;
                }

                if (ui.simulationStarted) {
                double current_time = system->GetChTime();

                if (config.trace_mode) {
                    std::string step_info = "⏱️ t = " + seastack::infra::FormatNumber(current_time, 3) + " s";
                    if (first_body) {
                        auto pos = first_body->GetPos();
                        auto vel = first_body->GetPosDt();
                        step_info += " | Body0: pos=(" + seastack::infra::FormatNumber(pos.x(), 2) + "," +
                                   seastack::infra::FormatNumber(pos.y(), 2) + "," + seastack::infra::FormatNumber(pos.z(), 2) + ")";
                        step_info += " vel=(" + seastack::infra::FormatNumber(vel.x(), 2) + "," +
                                   seastack::infra::FormatNumber(vel.y(), 2) + "," + seastack::infra::FormatNumber(vel.z(), 2) + ")";
                    }
                    seastack::infra::debug::LogDebug(step_info);
                } else if (config.debug_mode && step_count % 25 == 0) {
                    seastack::infra::debug::LogDebug(std::string("⏱️ t = ") + seastack::infra::FormatNumber(current_time, 3) + " s (step " + std::to_string(step_count) + ")");
                } else if (step_count % 50 == 0) {
                    seastack::infra::debug::LogDebug(std::string("⏱️ t = ") + seastack::infra::FormatNumber(current_time, 3) + " s (step " + std::to_string(step_count) + ")");
                }

                try {
                    // Steps due to keep simulated time on track at the requested
                    // speed (unlimited: as many as fit in the frame's wall budget).
                    // Stepping is always capped by the wall budget so the window
                    // keeps redrawing; if the cap is hit, re-anchor and report
                    // that the requested speed cannot be sustained.
                    const int steps_due = pacer.StepsDue(current_time, frame_wall_start, loop_dt);
                    int steps_taken = 0;
                    bool budget_exhausted = false;

                    if (config.profile_mode) { t = std::chrono::steady_clock::now(); }
                    while (steps_taken < steps_due) {
                        if (yaml_end_time > 0.0 && system->GetChTime() >= yaml_end_time) {
                            break;
                        }
                        if (steps_taken > 0 && wall_seconds() - frame_wall_start >= kGuiFrameWallBudget) {
                            budget_exhausted = true;
                            break;
                        }
                        runtime_controls.ApplyDue(step_count, system->GetChTime());
#ifdef SEASTACK_HAVE_EXTERNAL
                        if (controller) {
                            controller->BeforeStep(system->GetChTime());
                        }
#endif
                        system->DoStepDynamics(loop_dt);
                        step_count++;
                        steps_taken++;
                        ui.AfterStep(system->GetChTime());
                        if (exporter) {
                            exporter->RecordStep(system.get());
                            record_incident_elevation();
#ifdef SEASTACK_HAVE_MOORDYN
                            if (hydro_forces) {
                                exporter->RecordMooringLines(hydro_forces->GetMooringLineStates());
                            }
#endif
                            if (export_detailed_hydro) {
                                exporter->RecordHydroForces(hydro_forces->GetLastComponentForces());
                            }
                        }
                        if (hydro_forces && hydro_forces->HasDiverged()) {
                            break;
                        }
                    }
                    if (config.profile_mode) { prof_loop_seconds += std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::steady_clock::now() - t).count(); }

                    const bool falling_behind = budget_exhausted && !pacer.IsUnlimited();
                    if (falling_behind) {
                        pacer.Reset(system->GetChTime(), wall_seconds());
                    }
                    ui.runStatus.steps_last_frame = steps_taken;
                    ui.runStatus.falling_behind = falling_behind;

                    if (first_step && steps_taken > 0) {
                        double new_time = system->GetChTime();
                        if (std::abs(new_time - current_time) < 1e-12) {
                            seastack::infra::cli::LogWarning("⚠️ Simulation did not progress — check constraints, initial state, or instability");
                            seastack::infra::cli::LogWarning(std::string("Time before step: ") + seastack::infra::FormatNumber(current_time, 6) + " s");
                            seastack::infra::cli::LogWarning(std::string("Time after step:  ") + seastack::infra::FormatNumber(new_time, 6) + " s");
                            seastack::infra::cli::LogWarning(std::string("Time difference:  ") + seastack::infra::FormatNumber(new_time - current_time, 10) + " s");
                            if (config.debug_mode) {
                                seastack::infra::debug::LogDebug("🔍 Checking system state for stall...");
                                seastack::infra::debug::LogDebug(std::string("Bodies count: ") + std::to_string(system->GetBodies().size()));
                                seastack::infra::debug::LogDebug(std::string("Constraints count: ") + std::to_string(system->GetLinks().size()));
                                if (first_body) {
                                    auto pos = first_body->GetPos();
                                    auto vel = first_body->GetPosDt();
                                    seastack::infra::debug::LogDebug(std::string("First body position: (") +
                                              seastack::infra::FormatNumber(pos.x(), 6) + ", " +
                                              seastack::infra::FormatNumber(pos.y(), 6) + ", " +
                                              seastack::infra::FormatNumber(pos.z(), 6) + ")");
                                    seastack::infra::debug::LogDebug(std::string("First body velocity: (") +
                                              seastack::infra::FormatNumber(vel.x(), 6) + ", " +
                                              seastack::infra::FormatNumber(vel.y(), 6) + ", " +
                                              seastack::infra::FormatNumber(vel.z(), 6) + ")");
                                }
                            }
                        } else {
                            if (config.debug_mode) {
                                seastack::infra::debug::LogDebug(std::string("✅ Simulation progressing normally (Δt = ") +
                                          seastack::infra::FormatNumber(new_time - current_time, 6) + " s)");
                            }
                        }

                        first_step = false;
                    }

                    if (config.debug_mode && step_count % 25 == 0) {
                        if (config.trace_mode) {
                            seastack::infra::debug::LogDebug(std::string("🔍 Step ") + std::to_string(step_count) + " solver info: [convergence data not available]");
                        }
                    }

                    previous_time = current_time;

                    if (hydro_forces && hydro_forces->HasDiverged()) {
                        seastack::infra::cli::LogError("Simulation diverged — terminating. See above for details.");
                        diverged = true;
                        break;
                    }

                } catch (const std::exception& e) {
                    seastack::infra::cli::LogError(std::string("🔥 Exception during DoStepDynamics at step ") + std::to_string(step_count) + ": " + e.what());
                    seastack::infra::cli::LogError(std::string("Simulation time: ") + seastack::infra::FormatNumber(current_time, 6) + " s");
                    seastack::infra::cli::LogError(std::string("Step size: ") + seastack::infra::FormatNumber(loop_dt, 6) + " s");

                    if (config.debug_mode && first_body) {
                        auto pos = first_body->GetPos();
                        auto vel = first_body->GetPosDt();
                        seastack::infra::cli::LogError("First body state at failure:");
                        seastack::infra::cli::LogError(std::string("  Position: (") + seastack::infra::FormatNumber(pos.x(), 6) + ", " +
                                    seastack::infra::FormatNumber(pos.y(), 6) + ", " + seastack::infra::FormatNumber(pos.z(), 6) + ")");
                        seastack::infra::cli::LogError(std::string("  Velocity: (") + seastack::infra::FormatNumber(vel.x(), 6) + ", " +
                                    seastack::infra::FormatNumber(vel.y(), 6) + ", " + seastack::infra::FormatNumber(vel.z(), 6) + ")");
                    }

                    seastack::infra::cli::LogWarning("This may indicate numerical instability, constraint conflicts, or configuration issues");
                    step_error = e.what();
                    break;
                } catch (...) {
                    seastack::infra::cli::LogError(std::string("🔥 Unknown exception during DoStepDynamics at step ") + std::to_string(step_count));
                    seastack::infra::cli::LogError(std::string("Simulation time: ") + seastack::infra::FormatNumber(current_time, 6) + " s");
                    seastack::infra::cli::LogError("This indicates a serious system error");
                    step_error = "unknown exception during DoStepDynamics";
                    break;
                }
            }

            ui.runStatus.sim_time = system->GetChTime();

            // Frame limiter: when paced or paused there is no need to render
            // faster than the display can show; in unlimited mode the wall
            // budget already bounds the frame time.
            const bool unlimited = ui.simulationStarted && pacer.IsUnlimited();
            if (!unlimited) {
                const double frame_rate = (ui.simulationStarted || ui.animatingWithoutStepping)
                                              ? kGuiRunningFrameRate
                                              : kGuiPausedFrameRate;
                const double remaining = 1.0 / frame_rate - (wall_seconds() - frame_wall_start);
                if (remaining > 0.0) {
                    std::this_thread::sleep_for(std::chrono::duration<double>(remaining));
                }
            }

            // Slow motion (a step lasts longer than a frame): the time to draw
            // next lies between the last two steps, one step behind the pacer
            // target. The GUI interpolates there; visual only.
            const bool slow_motion = ui.simulationStarted && !pacer.IsUnlimited() && pacer.IsAnchored() &&
                                     loop_dt > ui.playbackSpeed / kGuiRunningFrameRate;
            ui.runStatus.display_time = slow_motion ? pacer.TargetSimTime(wall_seconds()) - loop_dt
                                                    : std::numeric_limits<double>::quiet_NaN();
            }
            active_wall_s = run_clock.ActiveWallTime();
#ifdef _WIN32
            timeEndPeriod(1);
#endif
            if (!viewer_error.empty()) {
                seastack::infra::cli::LogError("Viewer error at t = " +
                                               seastack::infra::FormatNumber(system->GetChTime(), 3) +
                                               " s: " + viewer_error +
                                               ". The run stopped; results up to this time are written.");
                if (step_error.empty()) {
                    step_error = "viewer error: " + viewer_error;
                }
            }
        }

        auto wall_end = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(wall_end - wall_start);
        const double wall_s = std::chrono::duration_cast<std::chrono::duration<double>>(wall_end - wall_start).count();
        const double setup_wall_s = std::chrono::duration<double>(loop_start - wall_start).count();
        const double loop_wall_s = std::chrono::duration<double>(wall_end - loop_start).count();
        active_wall_s = std::min(active_wall_s, loop_wall_s);
        const double paused_wall_s = std::max(0.0, loop_wall_s - active_wall_s);

        if (runtime_controls.UnappliedScheduledCount() > 0) {
            seastack::infra::cli::LogWarning(
                "Schedule: " + std::to_string(runtime_controls.UnappliedScheduledCount()) +
                " parameter change(s) not applied (scheduled after the run ended)");
        }
        if (runtime_controls.HasGuiEvents() && !schedule_export_path.empty()) {
            try {
                seastack::chrono::WriteRuntimeSchedule(
                    schedule_export_path, runtime_controls.events(), loop_dt,
                    "Parameter changes from the GUI run that wrote " +
                        std::filesystem::path(persisted_hdf5_path).filename().string());
                seastack::infra::cli::LogInfo("Schedule of GUI parameter changes: " + schedule_export_path);
            } catch (const std::exception& e) {
                seastack::infra::cli::LogWarning(e.what());
            }
        }

        // Finalize HDF5 output with runtime metadata
        if (exporter) {
            {
                std::vector<long long> steps;
                std::vector<double> times, values, previous;
                std::vector<std::string> parameters, origins;
                for (const auto& e : runtime_controls.events()) {
                    steps.push_back(e.command.step);
                    times.push_back(e.command.time);
                    parameters.push_back(e.command.parameter);
                    values.push_back(e.command.value);
                    previous.push_back(e.previous_value);
                    origins.push_back(e.origin);
                }
                exporter->SetRuntimeEvents(steps, times, parameters, values, previous, origins);
            }
            exporter->SetRunMetadata(std::string(""), std::string(""), wall_s, step_count, loop_dt, system->GetChTime());
            exporter->SetRunTiming(setup_wall_s, active_wall_s, paused_wall_s, !nogui);
#ifdef SEASTACK_HAVE_HYDRO_IO
            try {
                exporter->Finalize();
            } catch (const H5::Exception& e) {
                throw std::runtime_error("Could not finalize results in " + resolved_output_dir.string() +
                                         ": " + e.getDetailMsg());
            }
#else
            exporter->Finalize();
#endif
        }

        result.primary_artifact_path = persisted_hdf5_path;
        result.artifact_note = artifact_note_text;

        // Optional profiling summary
        if (config.profile_mode) {
            double wall_seconds = std::chrono::duration_cast<std::chrono::duration<double>>(wall_end - wall_start).count();
            prof_other_seconds = std::max(0.0, wall_seconds - (prof_setup_seconds + prof_loop_seconds + prof_export_seconds));

            std::vector<std::string> prof_lines;
            auto pct = [&](double s){ return seastack::infra::FormatNumber(100.0 * (s / std::max(1e-12, wall_seconds)), 1) + "%"; };

            prof_lines.push_back(seastack::infra::cli::CreateAlignedLine("📦", "Setup", seastack::infra::FormatNumber(prof_setup_seconds, 3) + " s (" + pct(prof_setup_seconds) + ")"));
            prof_lines.push_back(seastack::infra::cli::CreateAlignedLine("⚙️", "Dynamics Loop", seastack::infra::FormatNumber(prof_loop_seconds, 3) + " s (" + pct(prof_loop_seconds) + ")"));

            if (hydro_forces) {
                auto hp = hydro_forces->GetProfileStats();
                // Everything in the loop that is not a hydrodynamic force component: the Chrono
                // step itself, PTO and controller callbacks, and progress output.
                double hydro_total = hp.hydrostatics_seconds + hp.radiation_seconds + hp.excitation_seconds +
                                     hp.mooring_seconds + hp.other_seconds;
                double chrono_solver = std::max(0.0, prof_loop_seconds - hydro_total);

                auto loop_pct = [&](double s){ return seastack::infra::FormatNumber(100.0 * (s / std::max(1e-12, prof_loop_seconds)), 1) + "%"; };
                prof_lines.push_back(seastack::infra::cli::CreateAlignedLine("   🔧", "Chrono Solver", seastack::infra::FormatNumber(chrono_solver, 4) + " s  (" + loop_pct(chrono_solver) + ")"));
                prof_lines.push_back(seastack::infra::cli::CreateAlignedLine("   ⚓", "Hydrostatics", seastack::infra::FormatNumber(hp.hydrostatics_seconds, 4) + " s  (" + loop_pct(hp.hydrostatics_seconds) + ")  [" + std::to_string(hp.hydrostatics_calls) + " calls]"));
                prof_lines.push_back(seastack::infra::cli::CreateAlignedLine("   💧", "Radiation Damping", seastack::infra::FormatNumber(hp.radiation_seconds, 4) + " s  (" + loop_pct(hp.radiation_seconds) + ")  [" + std::to_string(hp.radiation_calls) + " calls]"));
                prof_lines.push_back(seastack::infra::cli::CreateAlignedLine("   🌊", "Wave Forces", seastack::infra::FormatNumber(hp.excitation_seconds, 4) + " s  (" + loop_pct(hp.excitation_seconds) + ")  [" + std::to_string(hp.excitation_calls) + " calls]"));
                if (hp.mooring_calls > 0) {
                    prof_lines.push_back(seastack::infra::cli::CreateAlignedLine("   🔗", "Mooring", seastack::infra::FormatNumber(hp.mooring_seconds, 4) + " s  (" + loop_pct(hp.mooring_seconds) + ")  [" + std::to_string(hp.mooring_calls) + " calls]"));
                }
                if (hp.other_calls > 0) {
                    prof_lines.push_back(seastack::infra::cli::CreateAlignedLine("   ➕", "Damping + External", seastack::infra::FormatNumber(hp.other_seconds, 4) + " s  (" + loop_pct(hp.other_seconds) + ")  [" + std::to_string(hp.other_calls) + " calls]"));
                }
            }

            if (exporter) {
                prof_lines.push_back(seastack::infra::cli::CreateAlignedLine("💾", "Export", seastack::infra::FormatNumber(prof_export_seconds, 3) + " s (" + pct(prof_export_seconds) + ")"));
            }
            prof_lines.push_back(seastack::infra::cli::CreateAlignedLine("━━━", "━━━━━━━━━━━━━━━━━━━━━━", "━━━━━━━━━━━━━━━━━━━━"));
            prof_lines.push_back(seastack::infra::cli::CreateAlignedLine("📈", "Total Runtime", seastack::infra::FormatNumber(wall_seconds, 3) + " s (100%)"));
            seastack::infra::cli::ShowSectionBox("🔬 Performance Profiling", prof_lines);
        }

        seastack::infra::cli::DisplayWarnings();

        if (show_system_banner) {
            const double sim_elapsed = system->GetChTime() - initial_time;
            // Simulation speed uses compute time, so GUI pauses and setup do not dilute it.
            const double rtf = (active_wall_s > 1e-9) ? (sim_elapsed / active_wall_s) : -1.0;
            seastack::infra::cli::ShowSimulationResults(system->GetChTime(), step_count, wall_s, rtf,
                                                        result.primary_artifact_path, result.artifact_note,
                                                        config.cli_log_file_path, active_wall_s);
        }

        // Populate result
        result.exit_code = diverged ? 2 : (step_error.empty() ? 0 : 1);
        if (!step_error.empty()) {
            result.error_message = step_error;
        }
#ifdef SEASTACK_HAVE_EXTERNAL
        // External modules end their sessions here, so that a failed shutdown
        // exchange fails the run (the results above are already written).
        try {
            for (auto& attachment : external_pto_attachments) attachment.Shutdown();
            if (controller) controller->Shutdown();
        } catch (const std::exception& e) {
            seastack::infra::cli::LogError(std::string("External module ") + e.what());
            if (result.exit_code == 0) {
                result.exit_code = 1;
                result.error_message = std::string("External module ") + e.what();
            }
        }
#endif
        result.wall_time_s = wall_s;
        result.sim_time_final = system->GetChTime();
        result.diverged = diverged;

        // Extract per-PTO metrics from the exporter's running integrals
        if (exporter) {
            double sim_dur = system->GetChTime() - initial_time;
            auto pto_summaries = exporter->GetPtoSummary(sim_dur);
            for (const auto& ps : pto_summaries) {
                PtoMetrics pm;
                pm.name                   = ps.name;
                pm.final_absorbed_energy_J = ps.final_energy_J;
                pm.mean_absorbed_power_W   = ps.mean_power_W;
                result.pto_metrics.push_back(std::move(pm));
                result.total_energy_J     += ps.final_energy_J;
                result.total_mean_power_W += ps.mean_power_W;
            }
        }

        const bool campaign_cell = !config.cell_label.empty();
        if ((config.capture_pto_total_timeseries || campaign_cell) && exporter && result.exit_code == 0 && !diverged) {
            exporter->GetTotalPtoPowerSeries(result.pto_total_time_s, result.pto_total_power_W);
        }
        if (campaign_cell && result.exit_code == 0) {
            const int stride = std::max(1, config.export_config.decimation);
            const auto& times = result.pto_total_time_s;
            const auto& powers = result.pto_total_power_W;
            const double end_time = timing.HeadlessEndTime();
            const size_t samples = step_count > 0 ? 1 + (step_count - 1) / stride : 0;
            bool complete = std::isfinite(result.sim_time_final) && result.sim_time_final >= end_time &&
                            samples > 0 && times.size() == samples && powers.size() == samples &&
                            std::isfinite(result.total_mean_power_W) && std::isfinite(result.total_energy_J);
            double previous = initial_time;
            for (size_t i = 0; complete && i < samples; ++i) {
                const int steps = i == 0 ? 1 : stride;
                const double expected = previous + steps * loop_dt;
                const double tolerance = 8 * std::numeric_limits<double>::epsilon() *
                                         std::max(1.0, std::abs(expected)) * steps;
                complete = std::isfinite(times[i]) && std::abs(times[i] - expected) <= tolerance &&
                           std::isfinite(powers[i]);
                previous = times[i];
            }
            if (!complete) {
                result.exit_code = 1;
                result.error_message = "Incomplete simulation duration or PTO capture window, or non-finite metrics";
            }
            if (!config.capture_pto_total_timeseries) {
                result.pto_total_time_s.clear();
                result.pto_total_power_W.clear();
            }
        }

        // Clean up temp exporter directory (metrics already extracted above)
        if (using_temp_exporter && !resolved_output_dir.empty()) {
            exporter.reset();
            std::error_code ec;
            std::filesystem::remove_all(resolved_output_dir, ec);
        }

        return result;

    } catch (const std::exception& e) {
        seastack::infra::cli::LogError(std::string("Unhandled exception: ") + e.what());
        result.exit_code = 1;
        result.error_message = std::string("Unhandled exception: ") + e.what();
        return result;
    } catch (...) {
        seastack::infra::cli::LogError("Unknown fatal error during simulation.");
        result.exit_code = 1;
        result.error_message = "Unknown fatal error during simulation.";
        return result;
    }
}

}  // namespace seastack::app
