#include <seastack/adapters/chrono/helper.h>
#include <seastack/adapters/chrono/hydro_system.h>
#include <seastack/hydro/excitation_types.h>
#include <seastack/hydro/waves/wave_component.h>
#include <seastack/hydro/waves/component_sampler.h>
#include <seastack/hydro/waves/linear_directional_wave_field.h>
#include <seastack/infra/logging.h>
#include <seastack/adapters/chrono/solver_defaults.h>

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>
#include <chrono/timestepper/ChTimestepperImplicit.h>

#include <chrono>   // std::chrono::high_resolution_clock::now
#include <iomanip>  // std::setprecision
#include <vector>   // std::vector<double>

using namespace chrono;
using namespace seastack::hydro;
using seastack::chrono::HydroSystem;

int main(int argc, char* argv[]) {
    std::cout << "Chrono version: " << CHRONO_VERSION << "\n\n";

    // Initialize environment
    std::string data_dir;
    if (!seastack::chrono::SetInitialEnvironment(data_dir)) return 1;

    // Get model file names
    std::filesystem::path DATADIR(seastack::chrono::GetDataDir());

    std::filesystem::path body1_path = DATADIR / "demos" / "rm3" / "geometry" / "float_cog.obj";
    std::filesystem::path body2_path = DATADIR / "demos" / "rm3" / "geometry" / "plate_cog.obj";
    std::filesystem::path h5_path    = DATADIR / "demos" / "rm3" / "hydroData" / "rm3.h5";

    // Early sanity check
    if (!std::filesystem::exists(body1_path)) {
        std::cerr << "ERROR: float_cog mesh not found at " << body1_path << std::endl;
        return 1;
    }
    if (!std::filesystem::exists(body2_path)) {
        std::cerr << "ERROR: plate_cog mesh not found at " << body2_path << std::endl;
        return 1;
    }
    if (!std::filesystem::exists(h5_path)) {
        std::cerr << "ERROR: rm3.h5 not found at " << h5_path << std::endl;
        return 1;
    }

    auto body1_meshfile = body1_path.lexically_normal().generic_string();
    auto body2_meshfile = body2_path.lexically_normal().generic_string();
    auto h5fname        = h5_path.lexically_normal().generic_string();

    // system/solver settings
    ChSystemNSC system;

    system.SetGravitationalAcceleration(ChVector3d(0.0, 0.0, -9.81));
    double timestep = 0.01;
    seastack::chrono::SetDefaultSolverScheme(system);
    auto integrator = std::dynamic_pointer_cast<ChTimestepperImplicit>(system.GetTimestepper());
    if (!integrator) {
        std::cerr << "ERROR: the time stepper is not an implicit integrator" << std::endl;
        return 1;
    }
    // Absolute tolerance on the constraint reactions [N, N m] in the Newton
    // convergence test of the integrator. The waves travel along x, so the sway
    // force, roll moment and yaw moment in the prismatic joint are close to zero
    // (about 1e-3 N m in yaw, against 1e6 N m in pitch). With Chrono's default
    // of 1e-10, such a component has to converge to about 1e-10 when it passes
    // through zero, which an iterative solver such as GMRES (used here before SPARSE_LU) does not reach. The step is then
    // halved, and after enough halvings the run stops with "Reached minimum
    // allowable step size". The tolerance on the accelerations keeps Chrono's
    // default value.
    integrator->SetAbsTolerances(1e-10, 1e-2);
    // Newton iterations allowed in one attempt at a step.
    const unsigned max_iterations = static_cast<unsigned>(integrator->GetMaxIters());
    double simulationDuration = seastack::chrono::GetSimDuration(40.0, 200.0);

    // Output timeseries
    std::vector<double> time_vector;
    std::vector<double> float_heave_position;
    std::vector<double> float_drift_position;
    std::vector<double> plate_heave_position;

    // set up body from a mesh
    std::cout << "Attempting to open mesh file: " << body1_meshfile << std::endl;
    std::shared_ptr<ChBody> float_body1 = chrono_types::make_shared<ChBodyEasyMesh>(
        body1_meshfile,
        0,      // density
        false,  // do not evaluate mass automatically
        true,   // create visualization asset
        false   // collisions
    );

    // define the float's initial conditions
    system.Add(float_body1);
    float_body1->SetName("body1");
    float_body1->SetPos(ChVector3d(0, 0, -0.72));
    float_body1->SetMass(725834);
    float_body1->SetInertiaXX(ChVector3d(20907301.0, 21306090.66, 37085481.11));

    std::cout << "Attempting to open mesh file: " << body2_meshfile << std::endl;
    std::shared_ptr<ChBody> plate_body2 = chrono_types::make_shared<ChBodyEasyMesh>(
        body2_meshfile,
        0,      // density
        false,  // do not evaluate mass automatically
        true,   // create visualization asset
        false   // collisions
    );

    // define the plate's initial conditions
    system.Add(plate_body2);
    plate_body2->SetName("body2");
    plate_body2->SetPos(ChVector3d(0, 0, (-21.29)));
    plate_body2->SetMass(886691);
    plate_body2->SetInertiaXX(ChVector3d(94419614.57, 94407091.24, 28542224.82));

    // add prismatic joint between the two bodies
    auto prismatic = chrono_types::make_shared<ChLinkLockPrismatic>();
    prismatic->Initialize(float_body1, plate_body2, false, ChFramed(ChVector3d(0, 0, -0.72)),
                          ChFramed(ChVector3d(0, 0, -21.29)));
    system.AddLink(prismatic);

    auto prismatic_pto = chrono_types::make_shared<ChLinkTSDA>();
    prismatic_pto->Initialize(float_body1, plate_body2, false, ChVector3d(0, 0, -0.72), ChVector3d(0, 0, -21.29));
    prismatic_pto->SetDampingCoefficient(0.0);
    system.AddLink(prismatic_pto);

    // attach hydrodynamic forces to body
    std::vector<std::shared_ptr<ChBody>> bodies;
    bodies.push_back(float_body1);
    bodies.push_back(plate_body2);

    // define wave parameters
    seastack::hydro::SeaStateDefinition sea_state;
    sea_state.type = "regular";
    sea_state.amplitude = 1.0;
    sea_state.omega = 2.10;
    auto components = seastack::hydro::ComponentSampler::Build(sea_state);
    auto my_hydro_inputs = std::make_shared<seastack::hydro::LinearDirectionalWaveField>(
        std::move(components), sea_state.depth);

    HydroSystem hydro_forces(bodies, h5fname);
    hydro_forces.SetExcitationInterpolation(
        seastack::hydro::ExcitationInterpolation::kPolar);
    hydro_forces.AddWaves(my_hydro_inputs);

    // for profiling
    auto start = std::chrono::high_resolution_clock::now();

    // main simulation loop
    while (system.GetChTime() <= simulationDuration) {
        system.DoStepDynamics(timestep);

        // One attempt at a step takes at most max_iterations Newton iterations.
        // More in one call means that an attempt did not converge and the
        // integrator repeated it with a smaller step. This case should never
        // need that (see the tolerance above).
        if (integrator->GetNumStepIterations() > max_iterations) {
            std::cerr << "ERROR: the integrator cut its step at t = " << system.GetChTime() << " s ("
                      << integrator->GetNumStepIterations() << " Newton iterations in one call, at most "
                      << max_iterations << " per attempt)" << std::endl;
            return 1;
        }

        // append data to output vector
        time_vector.push_back(system.GetChTime());
        float_heave_position.push_back(float_body1->GetPos().z());
        float_drift_position.push_back(float_body1->GetPos().x());
        plate_heave_position.push_back(plate_body2->GetPos().z());
    }

    // for profiling
    auto end          = std::chrono::high_resolution_clock::now();
    unsigned duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    std::cout << "Simulation completed in " << duration << " ms" << std::endl;

    // Save results
    std::string out_dir = seastack::chrono::GetTestOutDir() + "/" + RESULTS_DIR_NAME;
    std::filesystem::create_directories(std::filesystem::path(out_dir));

    std::ofstream outputFile(out_dir + "/" + RESULTS_FILE_NAME + ".txt");
    if (outputFile.is_open()) {
        outputFile << std::left << std::setw(10) << "Time (s)" << std::right << std::setw(16) << "Float Heave (m)"
                   << std::right << std::setw(16) << "Plate Heave (m)" << std::right << std::setw(16)
                   << "Float Drift (x) (m)" << std::endl;
        for (size_t i = 0; i < time_vector.size(); ++i)
            outputFile << std::left << std::setw(10) << std::setprecision(2) << std::fixed << time_vector[i]
                       << std::right << std::setw(16) << std::setprecision(8) << std::fixed
                       << float_heave_position[i] << std::right << std::setw(16) << std::setprecision(8)
                       << std::fixed << plate_heave_position[i] << std::right << std::setw(16)
                       << std::setprecision(8) << std::fixed << float_drift_position[i] << std::endl;
        outputFile.close();
    } else {
        std::cout << "Error: Could not open output file for writing." << std::endl;
        return 1;
    }

    return 0;
}
