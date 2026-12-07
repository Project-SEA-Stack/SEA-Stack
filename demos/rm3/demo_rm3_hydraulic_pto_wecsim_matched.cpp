// RM3 with the rectified hydraulic PTO, configured to match the WEC-Sim PTO-Sim
// case WEC-Sim_Applications PTO-Sim/RM3/RM3_cHydraulic_PTO where the SEA-Stack
// model has the corresponding parameter. Verification variant of
// demo_rm3_hydraulic_pto.cpp: no viewer, every setting on the command line, and
// a CSV with the PTO diagnostics, body motions and incident elevation.
//
// Matched to the WEC-Sim case by default:
//   piston area 0.0378 m^2; accumulators 8.5 m^3 of gas at 2784.7 / 1392.4 psi,
//   gamma 1.4; motor 120 cm^3/rev, efficiencies 0.85 / 0.90; shaft inertia and
//   damping 0.8; wave ramp 100 s (cosine), duration 400 s, step 0.01 s; plate
//   constrained to heave (WEC-Sim "Translational" constraint to the seabed frame).
//
// PTO parameter sets (--config, see rm3_hydraulic_pto_wecsim_configs.h):
//   v1         (default) the ideal-rectifier model with the values above, set
//              explicitly as ideal rectifier + ideal make-up (not the library
//              default, which is ideal rectifier + conserve volume). Against
//              the WEC-Sim case it has no cylinder chamber pressure states or oil
//              compressibility, ideal smoothed rectification instead of four
//              orifice check valves, and accumulators that start empty with
//              limits acting as an ideal make-up supply. Not a closed circuit
//              and not physical: the negative control.
//   matched    compressible chambers (35 m oil columns), orifice check valves and
//              accumulators with an oil reserve, as the WEC-Sim case.
//   realistic  the chamber model with the values of a buildable device.
// In every set the generator is a torque from the SEA-Stack PI controller, not
// the WEC-Sim electrical circuit with a controlled load resistance, and the
// multibody model is integrated by Chrono HHT instead of fixed-step Runge-Kutta.
//
// Options ("--name value"): see ReadOptions(). Wave types (--wave):
//   regular     one component, height --height [m], period --period [s]
//   pm          Pierson-Moskowitz, Hs --height, Tp --period, --n_omega, --seed
//   jonswap     as pm with --gamma_jonswap
//   components  component list from --components <csv> with header
//               "omega,amplitude,phase": eta(0,t) = sum a cos(-omega t + phase)
//
// --pto_force_file <csv> ("time,force") replaces the hydraulic PTO by a
// prescribed force history, e.g. the PTO force logged by WEC-Sim, to compare
// the body motions of the two codes independently of the PTO model.
//
// Sign conventions: z up; rel_disp and rel_vel are float minus plate along the
// PTO line; F_pto opposes positive rel_vel; absorbed power is -F_pto * rel_vel.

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

#include <chrono>
#include <thread>
#ifdef _OPENMP
#include <omp.h>
#endif
#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChLinkLock.h>
#include <chrono/physics/ChLinkTSDA.h>
#include <chrono/physics/ChSystemNSC.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace chrono;
using namespace seastack::hydro;
using seastack::chrono::HydroSystem;

namespace {

using rm3_hydraulic::Options;

constexpr double kGravity = 9.81;     // m/s^2

struct Settings {
    std::string data_dir;
    std::string h5_file;  // empty: SEA-Stack RM3 demo file
    std::string out_path;
    std::string wave_type;
    std::string components_path;
    std::string excitation;  // "fd", "irf" or "auto"
    std::string pto_force_path;  // non-empty: prescribed PTO force history
    double height = 0.0, period = 0.0, gamma_jonswap = 0.0;
    int n_omega = 0, seed = 0;
    double ramp = 0.0, duration = 0.0, dt = 0.0;
    bool plate_heave_only = true;
    double float_mass = 0.0, plate_mass = 0.0;
    std::string config;  // PTO parameter set
    // Placeholder: replaced as a whole by the named set in ReadOptions()
    // (rm3_hydraulic::ReadPtoSettings), bridge model and limit policy included.
    seastack::pto::RectifiedHydraulicPTOParams pto{};
    seastack::control::PIControllerParams controller{};
};

Settings ReadOptions(Options& o) {
    Settings s;
    s.data_dir = o.Text("data_dir", "");
    s.h5_file = o.Text("h5", "");
    s.out_path = o.Text("out", "rm3_hydraulic_pto_wecsim_matched.csv");
    s.wave_type = o.Text("wave", "regular");
    s.components_path = o.Text("components", "");
    s.excitation = o.Text("excitation", "fd");
    s.pto_force_path = o.Text("pto_force_file", "");
    s.height = o.Number("height", 2.5);                 // H or Hs [m]
    s.period = o.Number("period", 8.0);                 // T or Tp [s]
    s.gamma_jonswap = o.Number("gamma_jonswap", 3.3);
    s.n_omega = static_cast<int>(o.Number("n_omega", 500));
    s.seed = static_cast<int>(o.Number("seed", 1));
    s.ramp = o.Number("ramp", 100.0);                   // s
    s.duration = o.Number("duration", 400.0);           // s
    s.dt = o.Number("dt", 0.01);                        // s
    s.plate_heave_only = o.Number("plate_heave_only", 1.0) != 0.0;
    s.float_mass = o.Number("float_mass", 725834.0);    // kg, as demo_rm3_hydraulic_pto
    s.plate_mass = o.Number("plate_mass", 886691.0);    // kg, as demo_rm3_hydraulic_pto

    // PTO parameter set (--config v1 | matched | realistic) and its overrides.
    // No upper torque limit by default in the v1 and matched sets: the WEC-Sim
    // PID has no saturation. The shipped demo limits the generator torque to
    // 1000 N m, which is exceeded here once the HP - LP pressure difference
    // passes about 67 MPa. The realistic set has its own limit.
    const rm3_hydraulic::PtoSettings pto = rm3_hydraulic::ReadPtoSettings(o, 1.0e9);
    s.config = pto.config;
    s.pto = pto.pto;
    s.controller = pto.controller;
    return s;
}

// Reads "omega,amplitude,phase" rows (one header line) as deep-water components
// travelling along +x.
std::vector<WaveComponent> ReadComponents(const std::string& path) {
    std::ifstream in(path);
    if (!in.is_open()) throw std::runtime_error("cannot open wave component file: " + path);
    std::string line;
    std::getline(in, line);  // header
    std::vector<WaveComponent> components;
    while (std::getline(in, line)) {
        if (line.empty() || line == "\r") continue;
        std::stringstream row(line);
        std::string cell;
        double values[3] = {0.0, 0.0, 0.0};
        for (double& value : values) {
            if (!std::getline(row, cell, ',')) throw std::runtime_error("short row in " + path);
            value = std::stod(cell);
        }
        WaveComponent c;
        c.omega = values[0];
        c.k = values[0] * values[0] / kGravity;
        c.direction = 0.0;
        c.amplitude = values[1];
        c.phase = values[2];
        components.push_back(c);
    }
    if (components.empty()) throw std::runtime_error("no wave components in " + path);
    return components;
}

// PTO force prescribed as a function of time (linear interpolation of a
// "time,force" table, held at its end values outside the table). It drives the
// multibody and hydrodynamic model with the PTO force history of another code,
// so that the body motions can be compared with no PTO model involved. The
// force has the sign convention of IPTOModel (negative opposes extension).
class TabulatedForcePTO : public seastack::pto::IPTOModel {
  public:
    explicit TabulatedForcePTO(const std::string& path) {
        std::ifstream in(path);
        if (!in.is_open()) throw std::runtime_error("cannot open PTO force file: " + path);
        std::string line;
        std::getline(in, line);  // header
        while (std::getline(in, line)) {
            if (line.empty() || line == "\r") continue;
            const size_t comma = line.find(',');
            if (comma == std::string::npos) throw std::runtime_error("short row in " + path);
            time_.push_back(std::stod(line.substr(0, comma)));
            force_.push_back(std::stod(line.substr(comma + 1)));
        }
        if (time_.size() < 2) throw std::runtime_error("PTO force file needs at least two rows: " + path);
    }

    double ComputeForce(double /*displacement*/, double velocity, double time) override {
        last_velocity_ = velocity;
        if (time <= time_.front()) {
            last_force_ = force_.front();
        } else if (time >= time_.back()) {
            last_force_ = force_.back();
        } else {
            const size_t i = std::upper_bound(time_.begin(), time_.end(), time) - time_.begin();
            const double weight = (time - time_[i - 1]) / (time_[i] - time_[i - 1]);
            last_force_ = force_[i - 1] + weight * (force_[i] - force_[i - 1]);
        }
        return last_force_;
    }

    double last_force() const { return last_force_; }
    double last_velocity() const { return last_velocity_; }

  private:
    std::vector<double> time_, force_;
    double last_force_ = 0.0, last_velocity_ = 0.0;
};

std::vector<WaveComponent> BuildComponents(const Settings& s) {
    if (s.wave_type == "components") return ReadComponents(s.components_path);
    SeaStateDefinition sea_state;
    sea_state.seed = s.seed;
    if (s.wave_type == "regular") {
        sea_state.type = "regular";
        sea_state.amplitude = 0.5 * s.height;
        sea_state.omega = 2.0 * seastack::kPi / s.period;
    } else if (s.wave_type == "pm" || s.wave_type == "jonswap") {
        sea_state.type = "irregular";
        SeaStatePartition partition;
        partition.spectrum.type = (s.wave_type == "pm") ? "pierson_moskowitz" : "jonswap";
        partition.spectrum.Hs = s.height;
        partition.spectrum.Tp = s.period;
        partition.spectrum.gamma = s.gamma_jonswap;
        sea_state.partitions.push_back(partition);
        sea_state.n_omega = s.n_omega;
    } else {
        throw std::runtime_error("unknown wave type: " + s.wave_type);
    }
    return ComponentSampler::Build(sea_state);
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        Options options(argc, argv);
        const Settings s = ReadOptions(options);
        options.RejectUnknown();
        std::cout << "=== RM3 HYDRAULIC PTO, WEC-SIM MATCHED VARIANT ===\n";
        std::cout << "Chrono version: " << CHRONO_VERSION << "\nOptions in effect:\n";
        options.Print(std::cout);
        {
            rm3_hydraulic::PtoSettings echo;
            echo.pto = s.pto;
            echo.controller = s.controller;
            rm3_hydraulic::PrintDerived(echo);
        }

        if (!seastack::chrono::SetInitialEnvironment(s.data_dir)) return 1;
        const std::filesystem::path data_root(seastack::chrono::GetDataDir());
        const auto rm3 = data_root / "demos" / "rm3";
        const std::string float_mesh = (rm3 / "geometry" / "float_cog.obj").lexically_normal().generic_string();
        const std::string plate_mesh = (rm3 / "geometry" / "plate_cog.obj").lexically_normal().generic_string();
        const std::string h5_file =
            s.h5_file.empty() ? (rm3 / "hydroData" / "rm3.h5").lexically_normal().generic_string() : s.h5_file;
        std::cout << "Hydrodynamic data: " << h5_file << "\n";

        // ── Chrono system (as demo_rm3_hydraulic_pto) ──────────────────
        ChSystemNSC system;
        system.SetGravitationalAcceleration(ChVector3d(0.0, 0.0, -kGravity));
        system.SetTimestepperType(ChTimestepper::Type::HHT);
        system.SetSolverType(ChSolver::Type::SPARSE_LU);

        auto float_body = chrono_types::make_shared<ChBodyEasyMesh>(float_mesh, 0, false, true, false);
        system.Add(float_body);
        float_body->SetName("body1");
        float_body->SetPos(ChVector3d(0, 0, -0.72));
        float_body->SetMass(s.float_mass);
        float_body->SetInertiaXX(ChVector3d(20907301.0, 21306090.66, 37085481.11));

        auto plate_body = chrono_types::make_shared<ChBodyEasyMesh>(plate_mesh, 0, false, true, false);
        system.Add(plate_body);
        plate_body->SetName("body2");
        plate_body->SetPos(ChVector3d(0, 0, -21.29));
        plate_body->SetMass(s.plate_mass);
        plate_body->SetInertiaXX(ChVector3d(94419614.57, 94407091.24, 28542224.82));

        // Float slides on the plate along z (as demo_rm3_hydraulic_pto).
        auto prismatic = chrono_types::make_shared<ChLinkLockPrismatic>();
        prismatic->Initialize(float_body, plate_body, false, ChFramed(ChVector3d(0, 0, -0.72)),
                              ChFramed(ChVector3d(0, 0, -21.29)));
        system.AddLink(prismatic);

        // Plate slides on the ground along z: the WEC-Sim model constrains the
        // plate with a "Translational" block, so both bodies move in heave only.
        if (s.plate_heave_only) {
            auto ground = chrono_types::make_shared<ChBody>();
            ground->SetName("ground");
            ground->SetFixed(true);
            system.Add(ground);
            auto plate_guide = chrono_types::make_shared<ChLinkLockPrismatic>();
            plate_guide->Initialize(plate_body, ground, ChFramed(ChVector3d(0, 0, -21.29)));
            system.AddLink(plate_guide);
        }

        // ── Hydraulic PTO ──────────────────────────────────────────────
        auto controller = std::make_shared<seastack::control::PIController>(s.controller);
        auto hydraulic_pto = std::make_shared<seastack::pto::RectifiedHydraulicPTO>(s.pto, controller);
        // Optional: replace the hydraulic PTO by a prescribed force history.
        std::shared_ptr<TabulatedForcePTO> tabulated_pto;
        if (!s.pto_force_path.empty()) {
            tabulated_pto = std::make_shared<TabulatedForcePTO>(s.pto_force_path);
            std::cout << "PTO force prescribed from " << s.pto_force_path << " (hydraulic PTO not used)\n";
        }
        std::shared_ptr<seastack::pto::IPTOModel> pto_model = hydraulic_pto;
        if (tabulated_pto) pto_model = tabulated_pto;
        auto tsda = chrono_types::make_shared<ChLinkTSDA>();
        tsda->Initialize(float_body, plate_body, false, ChVector3d(0, 0, -0.72), ChVector3d(0, 0, -21.29));
        tsda->RegisterForceFunctor(std::make_shared<seastack::chrono::PTOForceFunctor>(pto_model));
        system.AddLink(tsda);

        // ── Waves and hydrodynamics ────────────────────────────────────
        auto components = BuildComponents(s);
        {
            // Zeroth moment of the component set: m0 = sum a^2 / 2, Hm0 = 4 sqrt(m0).
            double m0 = 0.0, omega_min = components.front().omega, omega_max = components.front().omega;
            for (const auto& c : components) {
                m0 += 0.5 * c.amplitude * c.amplitude;
                omega_min = std::min(omega_min, c.omega);
                omega_max = std::max(omega_max, c.omega);
            }
            std::printf("Wave components: %zu, omega %.6g to %.6g rad/s, m0 = %.8g m^2, 4 sqrt(m0) = %.6g m\n",
                        components.size(), omega_min, omega_max, m0, 4.0 * std::sqrt(m0));
        }
        auto waves = std::make_shared<LinearDirectionalWaveField>(std::move(components), 0.0);
        waves->SetRampDuration(s.ramp);

        std::vector<std::shared_ptr<ChBody>> bodies = {float_body, plate_body};
        HydroSystem hydro_forces(bodies, h5_file);
        if (s.excitation == "fd") {
            hydro_forces.SetExcitationMethod(ExcitationMethod::kFrequencyDomain);
        } else if (s.excitation == "irf") {
            hydro_forces.SetExcitationMethod(ExcitationMethod::kIrfConvolution);
        } else if (s.excitation != "auto") {
            throw std::runtime_error("unknown excitation method: " + s.excitation);
        }
        // WEC-Sim ramps the excitation with 0.5 (1 - cos(pi t / T_r)).
        hydro_forces.SetExcitationRampShape(RampShape::kCosine);
        hydro_forces.AddWaves(waves);
        hydro_forces.BuildModel();

        // ── Time stepping ──────────────────────────────────────────────
        FILE* out = std::fopen(s.out_path.c_str(), "w");
        if (!out) throw std::runtime_error("cannot open output file: " + s.out_path);
        std::fprintf(out, "time,float_heave,plate_heave,float_vz,plate_vz,float_surge,plate_surge,plate_pitch,"
                          "rel_disp,rel_vel,F_pto,P_hp,P_lp,V_hp_oil,V_lp_oil,motor_speed,T_motor,T_gen,"
                          "flow_rate,piston_velocity,ctrl_error,eta,ramp,%s\n",
                     rm3_hydraulic::ExtraHeader());
        const long steps = std::lround(s.duration / s.dt);
        const Eigen::Vector3d origin(0.0, 0.0, 0.0);
        bool diverged = false;
        // Timing (added for the speed comparison): integrate-only wall = sum of DoStepDynamics calls,
        // excluding the per-step diagnostics, CSV formatting/writing and the model set-up.
        double integrate_wall_s = 0.0;
        const auto loop_t0 = std::chrono::steady_clock::now();
        for (long i = 0; i < steps; ++i) {
            const auto step_t0 = std::chrono::steady_clock::now();
            system.DoStepDynamics(s.dt);
            integrate_wall_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - step_t0).count();
            if (hydro_forces.HasDiverged()) {
                std::cerr << "Stopped at t=" << system.GetChTime() << " s: the divergence guard tripped.\n";
                diverged = true;
                break;
            }
            const double t = system.GetChTime();
            auto d = hydraulic_pto->GetDiagnostics();
            if (tabulated_pto) {
                d = seastack::pto::PTODiagnostics{};
                d.cylinder_force = tabulated_pto->last_force();
                d.piston_velocity = tabulated_pto->last_velocity();
            }
            std::fprintf(out,
                         "%.6f,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,"
                         "%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g",
                         t, float_body->GetPos().z(), plate_body->GetPos().z(), float_body->GetPosDt().z(),
                         plate_body->GetPosDt().z(), float_body->GetPos().x(), plate_body->GetPos().x(),
                         plate_body->GetRot().GetCardanAnglesXYZ().y(), tsda->GetLength() - tsda->GetRestLength(),
                         tsda->GetVelocity(), d.cylinder_force, d.hp_pressure, d.lp_pressure, d.hp_oil_volume,
                         d.lp_oil_volume, d.motor_speed, d.motor_torque, d.generator_torque, d.flow_rate,
                         d.piston_velocity, controller->last_error(), waves->GetElevation(origin, t),
                         RampFactor(RampShape::kCosine, t, s.ramp));
            rm3_hydraulic::PrintExtra(out, d);
            std::fputc('\n', out);
        }
        const double loop_wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - loop_t0).count();
        std::fclose(out);
        int omp_threads = 0;
#ifdef _OPENMP
        omp_threads = omp_get_max_threads();
#endif
        std::printf("TIMING integrate_only_wall_s = %.4f (sum of DoStepDynamics over %ld steps; excludes set-up, diagnostics and CSV)\n"
                    "TIMING time_loop_wall_s = %.4f (integrate + diagnostics + CSV write)\n"
                    "TIMING threads: chrono = %u, collision = %u, eigen = %u, openmp_max = %d%s, hardware_concurrency = %u\n",
                    integrate_wall_s, steps, loop_wall_s, system.GetNumThreadsChrono(), system.GetNumThreadsCollision(),
                    system.GetNumThreadsEigen(), omp_threads,
                    omp_threads == 0 ? " (OpenMP not enabled in this translation unit)" : "", std::thread::hardware_concurrency());
        std::cout << (diverged ? "=== SIMULATION STOPPED BY THE DIVERGENCE GUARD ===\n" : "=== SIMULATION COMPLETE ===\n");
        std::cout << "Final time: " << system.GetChTime() << " s\nCSV saved to " << s.out_path << "\n";
        return diverged ? 2 : 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
