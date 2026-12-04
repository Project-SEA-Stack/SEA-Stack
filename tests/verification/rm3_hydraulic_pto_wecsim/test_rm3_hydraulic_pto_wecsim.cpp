// Verification of the RM3 hydraulic PTO (compressible-chamber bridge) against
// the WEC-Sim PTO-Sim case WEC-Sim_Applications PTO-Sim/RM3/RM3_cHydraulic_PTO.
//
// Two runs, both with the "matched" parameter set of
// demos/rm3/rm3_hydraulic_pto_wecsim_configs.h (the WEC-Sim device data; see
// data/verification/rm3_hydraulic_pto_wecsim/README.md for what it is and why
// it is not a library default):
//
//   open loop  The relative displacement and velocity logged by WEC-Sim
//              (irregular waves, step 0.01 s) are fed to RectifiedHydraulicPTO
//              through ComputeForce(), sample by sample. No multibody or
//              hydrodynamic model is involved. Same operations as mode "pto"
//              of demo_rm3_hydraulic_pto_wecsim_replay.
//   coupled    RM3 float and plate in heave with the PTO between them, regular
//              wave H 2.5 m, T 8 s, cosine ramp 100 s, 400 s, step 0.005 s.
//              Same model as demo_rm3_hydraulic_pto_wecsim_matched with
//              --config matched --wave regular --dt 0.005.
//
// The generator is the SEA-Stack PI torque controller in both runs (WEC-Sim
// models an electrical circuit with a controlled load resistance).
//
// Sign conventions: z up; relative displacement and velocity are float minus
// plate along the PTO line, the displacement from the initial position; the
// PTO force opposes positive relative velocity; absorbed power is -F * v.
//
// Output (whitespace-separated, one header line), in
// results/tests/verification/rm3_hydraulic_pto_wecsim/:
//   results_rm3_hydraulic_pto_wecsim.txt            coupled run
//   results_rm3_hydraulic_pto_wecsim_open_loop.txt  open-loop run
// compare_rm3_hydraulic_pto_wecsim.py compares both with the WEC-Sim reference.

#include "rm3_hydraulic_pto_wecsim_configs.h"

#include <seastack/adapters/chrono/helper.h>
#include <seastack/adapters/chrono/hydro_system.h>
#include <seastack/adapters/chrono/pto_chrono_adapter.h>
#include <seastack/control/pi_controller.h>
#include <seastack/hydro/waves/component_sampler.h>
#include <seastack/hydro/waves/linear_directional_wave_field.h>
#include <seastack/hydro/waves/ramp.h>
#include <seastack/hydro/waves/wave_component.h>
#include <seastack/pto/hydraulic/rectified_hydraulic_pto.h>

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChLinkLock.h>
#include <chrono/physics/ChLinkTSDA.h>
#include <chrono/physics/ChSystemNSC.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace chrono;
using namespace seastack::hydro;
using seastack::chrono::HydroSystem;

namespace {

constexpr double kGravity = 9.81;  // m/s^2

// Coupled run: the WEC-Sim reference run (regularCIC, simu.b2b = 1, dt 0.005 s).
constexpr double kWaveHeight = 2.5;      // m
constexpr double kWavePeriod = 8.0;      // s
constexpr double kRampDuration = 100.0;  // s, cosine ramp as WEC-Sim
constexpr double kDuration = 400.0;      // s
constexpr double kTimeStep = 0.005;      // s

// RM3 as in demo_rm3_hydraulic_pto_wecsim_matched.
constexpr double kFloatRestZ = -0.72;   // m, z of the float centre of gravity at rest
constexpr double kPlateRestZ = -21.29;  // m, z of the plate centre of gravity at rest
constexpr double kFloatMass = 725834.0;  // kg
constexpr double kPlateMass = 886691.0;  // kg

// The "matched" parameter set with its defaults. `torque_max` is the upper
// limit of the generator torque [N m]; the two harness programs differ in it.
rm3_hydraulic::PtoSettings MatchedSettings(double torque_max) {
    std::vector<std::string> words = {"test_rm3_hydraulic_pto_wecsim", "--config", "matched"};
    std::vector<char*> argv;
    for (auto& word : words) argv.push_back(word.data());
    rm3_hydraulic::Options options(static_cast<int>(argv.size()), argv.data());
    const rm3_hydraulic::PtoSettings settings = rm3_hydraulic::ReadPtoSettings(options, torque_max);
    options.RejectUnknown();
    std::cout << "PTO options in effect:\n";
    options.Print(std::cout);
    rm3_hydraulic::PrintDerived(settings);
    return settings;
}

struct Motion {
    std::vector<double> time;          // s
    std::vector<double> displacement;  // m
    std::vector<double> velocity;      // m/s
};

// Reads the first three columns (time, relative displacement, relative
// velocity) of a normalized verification file; '#' lines are its header.
Motion ReadMotion(const std::string& path) {
    std::ifstream in(path);
    if (!in.is_open()) throw std::runtime_error("cannot open reference input: " + path);
    Motion motion;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#' || line == "\r") continue;
        std::stringstream row(line);
        double t = 0.0, x = 0.0, v = 0.0;
        if (!(row >> t >> x >> v)) throw std::runtime_error("short row in reference input: " + path);
        motion.time.push_back(t);
        motion.displacement.push_back(x);
        motion.velocity.push_back(v);
    }
    if (motion.time.size() < 2) throw std::runtime_error("reference input has fewer than two rows: " + path);
    return motion;
}

FILE* OpenOutput(const std::string& path) {
    FILE* out = std::fopen(path.c_str(), "w");
    if (!out) throw std::runtime_error("cannot open output file: " + path);
    return out;
}

// Open loop: the WEC-Sim relative motion through the PTO. The generator
// torque limit is 1000 N m, as in demo_rm3_hydraulic_pto_wecsim_replay.
void RunOpenLoop(const std::string& input_path, const std::string& out_path) {
    std::cout << "\n--- Open loop: WEC-Sim relative motion through the PTO ---\n";
    const rm3_hydraulic::PtoSettings s = MatchedSettings(1000.0);
    const Motion motion = ReadMotion(input_path);
    std::cout << "Input: " << input_path << " (" << motion.time.size() << " samples)\n";

    auto controller = std::make_shared<seastack::control::PIController>(s.controller);
    seastack::pto::RectifiedHydraulicPTO pto(s.pto, controller);

    FILE* out = OpenOutput(out_path);
    std::fprintf(out, "Time(s) RelVel(m/s) PtoForce(N) HpPressure(Pa) LpPressure(Pa) "
                      "MakeUpVolume(m3) BlockedVolume(m3) ChamberFloorTime(s)\n");
    for (size_t k = 0; k < motion.time.size(); ++k) {
        const double force = pto.ComputeForce(motion.displacement[k], motion.velocity[k], motion.time[k]);
        const auto d = pto.GetDiagnostics();
        std::fprintf(out, "%.6f %.10e %.10e %.10e %.10e %.10e %.10e %.10e\n", motion.time[k], motion.velocity[k],
                     force, d.hp_pressure, d.lp_pressure, d.hp_makeup_volume + d.lp_makeup_volume, d.blocked_volume,
                     d.chamber_floor_time);
    }
    std::fclose(out);
    std::cout << "Results saved to " << out_path << "\n";
}

// Coupled: RM3 in a regular wave. No upper limit on the generator torque, as
// in demo_rm3_hydraulic_pto_wecsim_matched (the WEC-Sim controller has none).
// Returns false if the divergence guard stopped the run.
bool RunCoupled(const std::filesystem::path& data_root, const std::string& out_path) {
    std::cout << "\n--- Coupled: RM3, regular wave H " << kWaveHeight << " m, T " << kWavePeriod << " s, step "
              << kTimeStep << " s ---\n";
    const rm3_hydraulic::PtoSettings s = MatchedSettings(1.0e9);

    const auto rm3 = data_root / "demos" / "rm3";
    const std::string float_mesh = (rm3 / "geometry" / "float_cog.obj").lexically_normal().generic_string();
    const std::string plate_mesh = (rm3 / "geometry" / "plate_cog.obj").lexically_normal().generic_string();
    const std::string h5_file = (rm3 / "hydroData" / "rm3.h5").lexically_normal().generic_string();
    for (const auto& path : {float_mesh, plate_mesh, h5_file}) {
        if (!std::filesystem::exists(path)) throw std::runtime_error("input not found: " + path);
    }
    std::cout << "Hydrodynamic data: " << h5_file << "\n";

    ChSystemNSC system;
    system.SetGravitationalAcceleration(ChVector3d(0.0, 0.0, -kGravity));
    system.SetTimestepperType(ChTimestepper::Type::HHT);
    system.SetSolverType(ChSolver::Type::SPARSE_LU);

    auto float_body = chrono_types::make_shared<ChBodyEasyMesh>(float_mesh, 0, false, true, false);
    system.Add(float_body);
    float_body->SetName("body1");
    float_body->SetPos(ChVector3d(0, 0, kFloatRestZ));
    float_body->SetMass(kFloatMass);
    float_body->SetInertiaXX(ChVector3d(20907301.0, 21306090.66, 37085481.11));

    auto plate_body = chrono_types::make_shared<ChBodyEasyMesh>(plate_mesh, 0, false, true, false);
    system.Add(plate_body);
    plate_body->SetName("body2");
    plate_body->SetPos(ChVector3d(0, 0, kPlateRestZ));
    plate_body->SetMass(kPlateMass);
    plate_body->SetInertiaXX(ChVector3d(94419614.57, 94407091.24, 28542224.82));

    // Float slides on the plate along z.
    auto prismatic = chrono_types::make_shared<ChLinkLockPrismatic>();
    prismatic->Initialize(float_body, plate_body, false, ChFramed(ChVector3d(0, 0, kFloatRestZ)),
                          ChFramed(ChVector3d(0, 0, kPlateRestZ)));
    system.AddLink(prismatic);

    // Plate slides on the ground along z: the WEC-Sim model constrains the
    // plate with a "Translational" block, so both bodies move in heave only.
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetName("ground");
    ground->SetFixed(true);
    system.Add(ground);
    auto plate_guide = chrono_types::make_shared<ChLinkLockPrismatic>();
    plate_guide->Initialize(plate_body, ground, ChFramed(ChVector3d(0, 0, kPlateRestZ)));
    system.AddLink(plate_guide);

    // Hydraulic PTO between float and plate. The link displacement is float
    // minus plate from the initial position: positive shrinks chamber A.
    auto controller = std::make_shared<seastack::control::PIController>(s.controller);
    auto hydraulic_pto = std::make_shared<seastack::pto::RectifiedHydraulicPTO>(s.pto, controller);
    auto tsda = chrono_types::make_shared<ChLinkTSDA>();
    tsda->Initialize(float_body, plate_body, false, ChVector3d(0, 0, kFloatRestZ), ChVector3d(0, 0, kPlateRestZ));
    tsda->RegisterForceFunctor(std::make_shared<seastack::chrono::PTOForceFunctor>(hydraulic_pto));
    system.AddLink(tsda);

    // Regular wave, frequency-domain excitation, cosine ramp (WEC-Sim ramps
    // the excitation with 0.5 (1 - cos(pi t / T_r))).
    SeaStateDefinition sea_state;
    sea_state.type = "regular";
    sea_state.amplitude = 0.5 * kWaveHeight;
    sea_state.omega = 2.0 * seastack::kPi / kWavePeriod;
    auto waves = std::make_shared<LinearDirectionalWaveField>(ComponentSampler::Build(sea_state), 0.0);
    waves->SetRampDuration(kRampDuration);

    std::vector<std::shared_ptr<ChBody>> bodies = {float_body, plate_body};
    HydroSystem hydro_forces(bodies, h5_file);
    hydro_forces.SetExcitationMethod(ExcitationMethod::kFrequencyDomain);
    hydro_forces.SetExcitationRampShape(RampShape::kCosine);
    hydro_forces.AddWaves(waves);
    hydro_forces.BuildModel();

    FILE* out = OpenOutput(out_path);
    std::fprintf(out, "Time(s) FloatHeave(m) RelDisp(m) RelVel(m/s) PistonVel(m/s) PtoForce(N) HpPressure(Pa) "
                      "LpPressure(Pa) MakeUpVolume(m3) BlockedVolume(m3) ChamberFloorTime(s)\n");
    const long steps = std::lround(kDuration / kTimeStep);
    bool diverged = false;
    for (long i = 0; i < steps; ++i) {
        system.DoStepDynamics(kTimeStep);
        if (hydro_forces.HasDiverged()) {
            std::cerr << "Stopped at t=" << system.GetChTime() << " s: the divergence guard tripped.\n";
            diverged = true;
            break;
        }
        // PistonVel is the velocity the PTO force was evaluated with; the
        // absorbed power is -PtoForce * PistonVel.
        const auto d = hydraulic_pto->GetDiagnostics();
        std::fprintf(out, "%.6f %.10e %.10e %.10e %.10e %.10e %.10e %.10e %.10e %.10e %.10e\n", system.GetChTime(),
                     float_body->GetPos().z() - kFloatRestZ, tsda->GetLength() - tsda->GetRestLength(),
                     tsda->GetVelocity(), d.piston_velocity, d.cylinder_force, d.hp_pressure, d.lp_pressure,
                     d.hp_makeup_volume + d.lp_makeup_volume, d.blocked_volume, d.chamber_floor_time);
    }
    std::fclose(out);
    std::cout << "Final time: " << system.GetChTime() << " s\nResults saved to " << out_path << "\n";
    return !diverged;
}

}  // namespace

int main(int /*argc*/, char* /*argv*/[]) {
    std::cout << "=== RM3 HYDRAULIC PTO WEC-SIM VERIFICATION ===" << std::endl;
    std::cout << "Chrono version: " << CHRONO_VERSION << "\n";

    try {
        std::string data_dir;
        if (!seastack::chrono::SetInitialEnvironment(data_dir)) return 1;
        const std::filesystem::path data_root(seastack::chrono::GetDataDir());
        const std::string motion_file = (data_root / "verification" / "rm3_hydraulic_pto_wecsim" / "normalized" /
                                         "wecsim" / "open_loop_irregular.txt")
                                            .lexically_normal()
                                            .generic_string();

        const std::string out_dir = seastack::chrono::GetTestOutDir() + "/" + RESULTS_DIR_NAME;
        std::filesystem::create_directories(std::filesystem::path(out_dir));
        const std::string results = out_dir + "/" + RESULTS_FILE_NAME;

        RunOpenLoop(motion_file, results + "_open_loop.txt");
        if (!RunCoupled(data_root, results + ".txt")) return 2;
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FATAL: " << e.what() << std::endl;
        return 1;
    }
}
