/**
 * Timing of the hydrodynamic force components on the demo BEM data, without
 * Chrono.
 *
 * Each case builds a HydroModel from a demo .h5 file with HydroModelBuilder,
 * as an application would, and calls HydroForces::Evaluate() with a
 * prescribed body motion. The time spent in each component type comes from
 * HydroForces' own profiling counters, so the figures are those of the
 * production components and nothing else.
 *
 *   bench_hydro_kernels [<demo_root>] [<case name filter>]
 *
 * <demo_root> is data/demos/run_seastack (default: from the source tree).
 * Output: one CSV row per case on standard output,
 *
 *   case,bodies,step_s,steps,hydrostatics_us,radiation_us,excitation_us
 *
 * in microseconds per Evaluate() call. Nonlinear Froude-Krylov is counted
 * under hydrostatics, as in the application's profile. Each case is timed in
 * several blocks after a warm-up that fills the radiation history; the
 * fastest block is reported, being the one least disturbed by other
 * processes.
 *
 * The prescribed motion is a sum of sinusoids in all six degrees of freedom
 * of every body. It is not a solution of the equations of motion; the cost
 * of these components does not depend on that.
 */

#include <seastack/core/system_state.h>
#include <seastack/core/types.h>
#include <seastack/hydro/hydro_model_builder.h>
#include <seastack/hydro/radiation_types.h>
#include <seastack/hydro/waves/wave_component.h>
#include <seastack/hydro_io/h5_reader.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#ifndef SEASTACK_SOURCE_DIR
#define SEASTACK_SOURCE_DIR "."
#endif

using namespace seastack::hydro;

namespace {

enum class Sea { kStill, kRegular, kIrregular, kSpreading };

struct Case {
    std::string name;
    std::string h5_file;      ///< relative to the demo root
    int num_bodies;
    double step;              ///< time step of the calls [s]
    Sea sea;
    bool smooth_kernel;       ///< Savitzky-Golay smoothing and taper of the radiation kernel
    double start_time;        ///< time of the first call [s]
    std::string mesh_file;    ///< closed mesh for nonlinear Froude-Krylov (body 1); empty = linear
};

constexpr double kRampDuration = 60.0;  // [s], as in the irregular-wave demos

/// The cases mirror the demo models. "steady" cases start long after the
/// excitation ramp; "ramp" cases start at t = 0 inside it.
std::vector<Case> Cases() {
    const std::string sphere = "iea_sphere/assets/hydroData/sphere.h5";
    const std::string rm3 = "rm3/assets/hydroData/rm3.h5";
    const std::string oswec = "oswec/assets/hydroData/oswec.h5";
    const std::string f3of = "f3of/assets/hydroData/f3of.h5";
    const std::string trimaran = "trimaran/assets/hydroData/trimaran.h5";
    const std::string five_sa = "5sa/assets/hydroData/5sa.h5";
    const std::string five_sa_dir = "5sa/assets/hydroData/5sa_directional.h5";
    const std::string wigley = "wigley/assets/hydroData/wigley_directional.h5";
    const std::string sphere_mesh = "iea_sphere/assets/geometry/sphere.obj";
    return {
        {"sphere_still", sphere, 1, 0.01, Sea::kStill, false, 0.0, ""},
        {"sphere_regular", sphere, 1, 0.01, Sea::kRegular, false, 1000.0, ""},
        {"sphere_irregular_steady", sphere, 1, 0.015, Sea::kIrregular, false, 1000.0, ""},
        {"sphere_nlfk_regular", sphere, 1, 0.01, Sea::kRegular, false, 1000.0, sphere_mesh},
        {"sphere_nlfk_irregular", sphere, 1, 0.01, Sea::kIrregular, false, 1000.0, sphere_mesh},
        {"rm3_still", rm3, 2, 0.01, Sea::kStill, false, 0.0, ""},
        {"rm3_regular", rm3, 2, 0.01, Sea::kRegular, true, 1000.0, ""},
        {"rm3_irregular_ramp", rm3, 2, 0.01, Sea::kIrregular, true, 0.0, ""},
        {"rm3_irregular_steady", rm3, 2, 0.01, Sea::kIrregular, true, 1000.0, ""},
        {"oswec_still", oswec, 2, 0.03, Sea::kStill, false, 0.0, ""},
        {"oswec_irregular_ramp", oswec, 2, 0.03, Sea::kIrregular, true, 0.0, ""},
        {"oswec_irregular_steady", oswec, 2, 0.03, Sea::kIrregular, true, 1000.0, ""},
        {"f3of_still", f3of, 3, 0.02, Sea::kStill, false, 0.0, ""},
        {"f3of_irregular_ramp", f3of, 3, 0.02, Sea::kIrregular, true, 0.0, ""},
        {"f3of_irregular_steady", f3of, 3, 0.02, Sea::kIrregular, true, 1000.0, ""},
        {"trimaran_spreading", trimaran, 3, 0.02, Sea::kSpreading, true, 1000.0, ""},
        {"5sa_regular", five_sa, 5, 0.01, Sea::kRegular, true, 1000.0, ""},
        {"5sa_irregular_steady", five_sa, 5, 0.01, Sea::kIrregular, true, 1000.0, ""},
        {"5sa_spreading", five_sa_dir, 5, 0.01, Sea::kSpreading, true, 1000.0, ""},
        {"wigley_spreading", wigley, 1, 0.01, Sea::kSpreading, true, 1000.0, ""},
    };
}

SeaStateDefinition MakeSeaState(Sea sea, double depth) {
    SeaStateDefinition def;
    def.depth = std::isfinite(depth) ? depth : 0.0;
    if (sea == Sea::kRegular) {
        def.type = "regular";
        def.amplitude = 1.0;                        // [m]
        def.omega = 2.0 * 3.14159265358979323846 / 8.0;  // T = 8 s
        return def;
    }
    def.type = "irregular";
    SeaStatePartition partition;
    partition.spectrum.type = "jonswap";
    partition.spectrum.Hs = 2.0;  // [m]
    partition.spectrum.Tp = 8.0;  // [s]
    if (sea == Sea::kSpreading) {
        partition.spreading.type = "cos2s";
        partition.spreading.s = 12.0;
        def.n_theta = 21;
    }
    def.partitions.push_back(partition);
    def.n_omega = 512;
    return def;
}

/// Prescribed motion of degree of freedom `dof` of body `body`: displacement
/// from the body's reference pose [m or rad] and its rate.
void Motion(int body, int dof, double t, double& displacement, double& velocity) {
    const double amplitude = (dof < 3) ? 0.3 : 0.03;
    const double w1 = 0.6 + 0.05 * dof + 0.03 * body;
    const double w2 = 1.3 + 0.07 * dof + 0.02 * body;
    const double phase = 0.4 * dof + 0.9 * body;
    displacement = amplitude * (std::sin(w1 * t + phase) + 0.4 * std::sin(w2 * t + 2.0 * phase));
    velocity = amplitude * (w1 * std::cos(w1 * t + phase) + 0.4 * w2 * std::cos(w2 * t + 2.0 * phase));
}

void FillState(const std::vector<Eigen::Vector3d>& reference_positions, double t, SystemState& state) {
    for (size_t b = 0; b < reference_positions.size(); ++b) {
        BodyState& body = state.bodies[b];
        for (int dof = 0; dof < 3; ++dof) {
            double displacement = 0.0;
            double velocity = 0.0;
            Motion(static_cast<int>(b), dof, t, displacement, velocity);
            body.position[dof] = reference_positions[b][dof] + displacement;
            body.linear_velocity[dof] = velocity;
            Motion(static_cast<int>(b), dof + 3, t, displacement, velocity);
            body.orientation_rpy[dof] = displacement;
            body.angular_velocity[dof] = velocity;
        }
    }
}

struct Timing {
    double hydrostatics_us = 0.0;
    double radiation_us = 0.0;
    double excitation_us = 0.0;
    int steps = 0;
};

Timing RunCase(const Case& c, const std::string& demo_root) {
    HydroData data = seastack::hydro_io::H5FileInfo(demo_root + "/" + c.h5_file, c.num_bodies).ReadH5Data();
    const double kernel_length = data.GetRIRFTimeVector()[data.GetRIRFTimeVector().size() - 1];
    std::vector<Eigen::Vector3d> reference_positions;
    for (int b = 0; b < c.num_bodies; ++b) reference_positions.push_back(data.GetCGVector(b).head<3>());

    HydroModelBuilder builder;
    const double depth = data.GetSimulationInfo().water_depth;
    builder.FromHydroData(std::move(data)).EnableRadiation();
    if (c.smooth_kernel) builder.WithRadiationOptions(RadiationKernelProcessing::DefaultSmoothing());
    if (c.sea != Sea::kStill) {
        builder.WithSeaState(MakeSeaState(c.sea, depth)).WithRampDuration(kRampDuration).EnableExcitation();
    }
    if (c.mesh_file.empty()) {
        builder.EnableHydrostatics();
    } else {
        std::vector<HydroModelBuilder::BodyHydrostaticsConfig> configs(c.num_bodies);
        configs[0].model = HydrostaticsModel::kNonlinear;
        configs[0].froude_krylov = FroudeKrylovModel::kNonlinear;
        configs[0].mesh_file = demo_root + "/" + c.mesh_file;
        builder.WithBodyHydrostatics(configs);
    }
    HydroModel model = builder.Build();
    HydroForces& forces = model.GetForces();

    SystemState state;
    state.bodies.resize(c.num_bodies);
    long long step = 0;
    auto advance = [&](int count) {
        for (int i = 0; i < count; ++i, ++step) {
            const double t = c.start_time + static_cast<double>(step) * c.step;
            FillState(reference_positions, t, state);
            forces.Evaluate(state, t);
        }
    };

    // Warm-up: until the velocity history covers the radiation kernel.
    advance(static_cast<int>(std::ceil(kernel_length / c.step)) + 20);

    const int block_steps = 400;
    const int num_blocks = 5;
    Timing best;
    best.hydrostatics_us = best.radiation_us = best.excitation_us = std::numeric_limits<double>::max();
    forces.SetProfilingEnabled(true);
    for (int block = 0; block < num_blocks; ++block) {
        forces.ResetProfileStats();
        advance(block_steps);
        const HydroForcesProfileStats stats = forces.GetProfileStats();
        best.hydrostatics_us = std::min(best.hydrostatics_us, 1e6 * stats.hydrostatics_seconds / block_steps);
        best.radiation_us = std::min(best.radiation_us, 1e6 * stats.radiation_seconds / block_steps);
        best.excitation_us = std::min(best.excitation_us, 1e6 * stats.excitation_seconds / block_steps);
    }
    best.steps = block_steps * num_blocks;
    return best;
}

}  // namespace

int main(int argc, char* argv[]) {
    const std::string demo_root =
        (argc > 1) ? argv[1] : std::string(SEASTACK_SOURCE_DIR) + "/data/demos/run_seastack";
    const std::string filter = (argc > 2) ? argv[2] : "";
    std::printf("case,bodies,step_s,steps,hydrostatics_us,radiation_us,excitation_us\n");
    int failures = 0;
    for (const Case& c : Cases()) {
        if (!filter.empty() && c.name.find(filter) == std::string::npos) continue;
        try {
            const Timing t = RunCase(c, demo_root);
            std::printf("%s,%d,%g,%d,%.3f,%.3f,%.3f\n", c.name.c_str(), c.num_bodies, c.step, t.steps,
                        t.hydrostatics_us, t.radiation_us, t.excitation_us);
            std::fflush(stdout);
        } catch (const std::exception& e) {
            std::cerr << "ERROR in case " << c.name << ": " << e.what() << "\n";
            ++failures;
        }
    }
    return failures == 0 ? 0 : 1;
}
