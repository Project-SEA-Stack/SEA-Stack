/**
 * Internal method comparison: two named RM3 hydraulic PTO sets on RM3 in
 * irregular waves. Context only (INFO): no limits, no pass/fail comparison,
 * and neither set is compared with WEC-Sim here.
 *
 * Runs the same RM3 two-body system under JONSWAP Hs=2.5 m, Tp=8 s (the wave,
 * bodies, step and duration of compare_linear_vs_hydraulic_pto_rm3_irreg) with
 * the two sets of demos/rm3/rm3_hydraulic_pto_wecsim_configs.h:
 *
 *   A) "v1" (--config v1, V1Defaults()): ideal rectifier + ideal make-up
 *      (kIdealMakeUp) + accumulators that start empty, on the WEC-Sim-sized
 *      device. Not a closed circuit: oil is created or removed at the
 *      accumulator bounds, so its results are not physical once a bound is
 *      hit. It is the negative control of the WEC-Sim verification case.
 *   B) "realistic" (--config realistic, RealisticDefaults()): compressible
 *      chamber bridge + kConserveVolume + judgement hardware, with the
 *      generator torque T = kp * omega. A different, closed device; not
 *      validated, and not expected to match A or WEC-Sim.
 *
 * The sets are taken from the harness header, so they exist once and are not
 * the library defaults (the bare RectifiedHydraulicPTOParams{} is the ideal
 * rectifier with kConserveVolume and is not used here). The generator torque
 * limit of A is 1000 N m, as in the shipped demo and the replay harness.
 *
 * Results are written to CSV files for the Python analysis script.
 * Pass/fail: the executable passes if both simulations complete and the files
 * are written.
 */

#include <seastack/adapters/chrono/helper.h>
#include <seastack/adapters/chrono/hydro_system.h>
#include <seastack/adapters/chrono/pto_chrono_adapter.h>
#include <seastack/hydro/waves/wave_component.h>
#include <seastack/hydro/waves/component_sampler.h>
#include <seastack/hydro/waves/linear_directional_wave_field.h>
#include <seastack/pto/hydraulic/rectified_hydraulic_pto.h>
#include <seastack/control/pi_controller.h>

#include "rm3_hydraulic_pto_wecsim_configs.h"

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>
#include <chrono/timestepper/ChTimestepperImplicit.h>

#include <algorithm>
#include <chrono>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

using namespace chrono;
using namespace seastack::hydro;
using seastack::chrono::HydroSystem;

// One record per step: the common signals and the PTO diagnostics.
struct Record {
    double time;
    double rel_disp;
    double rel_vel;
    double pto_force;
    double pto_power;  // -F * v (positive = absorbed)
    seastack::pto::PTODiagnostics diag;
};

// Same wave realisation as compare_linear_vs_hydraulic_pto_rm3_irreg.
static std::shared_ptr<LinearDirectionalWaveField> build_waves() {
    SeaStateDefinition sea_state;
    sea_state.type = "irregular";
    SeaStatePartition partition;
    partition.spectrum.type  = "jonswap";
    partition.spectrum.Hs    = 2.5;
    partition.spectrum.Tp    = 8.0;
    partition.spectrum.gamma = 3.3;
    sea_state.partitions.push_back(partition);
    sea_state.n_omega = 200;
    sea_state.seed    = 42;
    auto components = ComponentSampler::Build(sea_state);
    auto waves = std::make_shared<LinearDirectionalWaveField>(
        std::move(components), sea_state.depth);
    waves->SetRampDuration(40.0);
    return waves;
}

// The parameter set `config` ("v1" or "realistic") of the harness header.
static rm3_hydraulic::PtoSettings read_set(const std::string& config, double torque_max_v1) {
    std::vector<std::string> words = {"test_compare_ideal_vs_realistic_hydraulic_pto_rm3_irreg",
                                      "--config", config};
    std::vector<char*> argv;
    for (auto& word : words) argv.push_back(word.data());
    rm3_hydraulic::Options options(static_cast<int>(argv.size()), argv.data());
    const rm3_hydraulic::PtoSettings settings = rm3_hydraulic::ReadPtoSettings(options, torque_max_v1);
    options.RejectUnknown();
    std::cout << "  PTO options in effect (" << config << "):\n";
    options.Print(std::cout);
    rm3_hydraulic::PrintDerived(settings);
    return settings;
}

static std::vector<Record> run_hydraulic_pto(
    const std::string& label, const rm3_hydraulic::PtoSettings& s,
    const std::string& float_mesh, const std::string& plate_mesh,
    const std::string& h5file, double duration) {

    std::cout << "  Running RectifiedHydraulicPTO (" << label << ")...\n";

    ChSystemNSC system;
    system.SetGravitationalAcceleration(ChVector3d(0.0, 0.0, -9.81));
    double timestep = 0.01;
    system.SetTimestepperType(ChTimestepper::Type::HHT);
    system.SetSolverType(ChSolver::Type::SPARSE_LU);

    if (auto integ = std::dynamic_pointer_cast<ChTimestepperImplicit>(system.GetTimestepper())) {
        integ->SetStepControl(false);
        integ->SetMaxIters(50);
    }

    auto float_body = chrono_types::make_shared<ChBodyEasyMesh>(
        float_mesh, 0, false, true, false);
    system.Add(float_body);
    float_body->SetName("body1");
    float_body->SetPos(ChVector3d(0, 0, -0.72));
    float_body->SetMass(725834);
    float_body->SetInertiaXX(ChVector3d(20907301.0, 21306090.66, 37085481.11));

    auto plate_body = chrono_types::make_shared<ChBodyEasyMesh>(
        plate_mesh, 0, false, true, false);
    system.Add(plate_body);
    plate_body->SetName("body2");
    plate_body->SetPos(ChVector3d(0, 0, -21.29));
    plate_body->SetMass(886691);
    plate_body->SetInertiaXX(ChVector3d(94419614.57, 94407091.24, 28542224.82));

    auto prismatic = chrono_types::make_shared<ChLinkLockPrismatic>();
    prismatic->Initialize(float_body, plate_body, false,
                          ChFramed(ChVector3d(0, 0, -0.72)),
                          ChFramed(ChVector3d(0, 0, -21.29)));
    system.AddLink(prismatic);

    // The bridge model, the limit policy and every device value come from the
    // named set; nothing is taken from the library defaults.
    auto controller = std::make_shared<seastack::control::PIController>(s.controller);
    auto pto_model = std::make_shared<seastack::pto::RectifiedHydraulicPTO>(s.pto, controller);

    auto tsda = chrono_types::make_shared<ChLinkTSDA>();
    tsda->Initialize(float_body, plate_body, false,
                     ChVector3d(0, 0, -0.72), ChVector3d(0, 0, -21.29));
    tsda->RegisterForceFunctor(
        std::make_shared<seastack::chrono::PTOForceFunctor>(pto_model));
    system.AddLink(tsda);

    auto waves = build_waves();
    std::vector<std::shared_ptr<ChBody>> bodies = {float_body, plate_body};
    HydroSystem hydro(bodies, h5file);
    hydro.AddWaves(waves);

    std::vector<Record> records;
    auto t0 = std::chrono::high_resolution_clock::now();

    while (system.GetChTime() <= duration) {
        system.DoStepDynamics(timestep);

        Record r{};
        r.time      = system.GetChTime();
        r.rel_disp  = tsda->GetLength() - tsda->GetRestLength();
        r.rel_vel   = tsda->GetVelocity();
        r.pto_force = tsda->GetForce();
        r.pto_power = -r.pto_force * r.rel_vel;
        r.diag      = pto_model->GetDiagnostics();
        records.push_back(r);
    }

    auto t1 = std::chrono::high_resolution_clock::now();
    const auto& d = records.back().diag;
    std::cout << "    " << label << " completed in "
              << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count()
              << " ms (" << records.size() << " steps); make-up HP " << d.hp_makeup_volume
              << " m^3, LP " << d.lp_makeup_volume << " m^3, energy " << d.makeup_energy
              << " J; blocked " << d.blocked_volume << " m^3\n";
    return records;
}

static void write_csv(const std::vector<Record>& records, const std::string& path) {
    std::ofstream f(path);
    f << "time,rel_disp,rel_vel,pto_force,pto_power,"
         "hp_pressure,lp_pressure,motor_speed,gen_torque,elec_power,"
         "hp_oil_volume,lp_oil_volume,hp_makeup_volume,lp_makeup_volume,makeup_energy,"
         "blocked_volume,chamber_floor_time\n";
    f << std::fixed;
    for (const auto& r : records) {
        const auto& d = r.diag;
        f << std::setprecision(6) << r.time << ","
          << std::setprecision(8) << r.rel_disp << ","
          << r.rel_vel << ","
          << r.pto_force << ","
          << r.pto_power << ","
          << d.hp_pressure << ","
          << d.lp_pressure << ","
          << d.motor_speed << ","
          << d.generator_torque << ","
          << d.electrical_power << ","
          << d.hp_oil_volume << ","
          << d.lp_oil_volume << ","
          << d.hp_makeup_volume << ","
          << d.lp_makeup_volume << ","
          << d.makeup_energy << ","
          << d.blocked_volume << ","
          << d.chamber_floor_time << "\n";
    }
}

int main(int argc, char* argv[]) {
    std::cout << "=== RM3 COMPARISON: ideal (v1) vs realistic RectifiedHydraulicPTO sets ===\n\n";

    std::string data_dir;
    if (!seastack::chrono::SetInitialEnvironment(data_dir)) return 1;

    std::filesystem::path DATADIR(seastack::chrono::GetDataDir());

    auto float_mesh = (DATADIR / "demos" / "rm3" / "geometry" / "float_cog.obj")
                          .lexically_normal().generic_string();
    auto plate_mesh = (DATADIR / "demos" / "rm3" / "geometry" / "plate_cog.obj")
                          .lexically_normal().generic_string();
    auto h5file = (DATADIR / "demos" / "rm3" / "hydroData" / "rm3.h5")
                      .lexically_normal().generic_string();

    for (const auto& [label, path] : std::vector<std::pair<std::string, std::string>>{
             {"float mesh", float_mesh}, {"plate mesh", plate_mesh}, {"h5 data", h5file}}) {
        if (!std::filesystem::exists(path)) {
            std::cerr << "ERROR: " << label << " not found: " << path << "\n";
            return 1;
        }
    }

    double duration = seastack::chrono::GetSimDuration(60.0, 120.0);

    try {
        const auto v1 = read_set("v1", 1000.0);
        const auto realistic = read_set("realistic", 1000.0);  // the realistic set has its own limit

        auto v1_records = run_hydraulic_pto("v1: ideal rectifier + make-up", v1, float_mesh, plate_mesh,
                                            h5file, duration);
        auto realistic_records = run_hydraulic_pto("realistic: chamber bridge + conserve", realistic,
                                                   float_mesh, plate_mesh, h5file, duration);

        std::string out_dir = seastack::chrono::GetTestOutDir() + "/" + RESULTS_DIR_NAME;
        std::filesystem::create_directories(out_dir);
        write_csv(v1_records, out_dir + "/ideal_v1.csv");
        write_csv(realistic_records, out_dir + "/realistic.csv");

        std::cout << "\nResults written to " << out_dir << "\n";
        std::cout << "  ideal_v1.csv\n";
        std::cout << "  realistic.csv\n";
    } catch (const std::exception& e) {
        std::cerr << "ERROR: " << e.what() << "\n";
        return 1;
    }

    return 0;
}
