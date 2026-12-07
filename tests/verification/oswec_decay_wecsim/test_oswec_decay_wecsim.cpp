#include <seastack/adapters/chrono/helper.h>
#include <seastack/adapters/chrono/hydro_system.h>
#include <seastack/adapters/chrono/solver_defaults.h>

#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

using namespace chrono;
using namespace seastack::hydro;
using seastack::chrono::HydroSystem;

std::array<double, 3> cross(std::array<double, 3> v1, std::array<double, 3> v2) {
    return {v1[1] * v2[2] - v1[2] * v2[1],
            v1[2] * v2[0] - v1[0] * v2[2],
            v1[0] * v2[1] - v1[1] * v2[0]};
}

double dot(std::array<double, 3> v1, std::array<double, 3> v2) {
    return v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
}

std::array<double, 3> normalize(std::array<double, 3> v) {
    double norm = sqrt(dot(v, v));
    return {v[0] / norm, v[1] / norm, v[2] / norm};
}

std::array<double, 3> rotate_vector_3d(std::array<double, 3> vector,
                                       std::array<double, 3> axis,
                                       double angle_in_degrees) {
    double angle_in_radians = angle_in_degrees * CH_DEG_TO_RAD;
    axis = normalize(axis);
    std::array<double, 3> rotated;
    for (int i = 0; i < 3; i++) {
        rotated[i] = vector[i] * cos(angle_in_radians) +
                     cross(axis, vector)[i] * sin(angle_in_radians) +
                     axis[i] * dot(axis, vector) * (1 - cos(angle_in_radians));
    }
    return rotated;
}

std::array<double, 3> add_vectors(std::array<double, 3> v1, std::array<double, 3> v2) {
    return {v1[0] + v2[0], v1[1] + v2[1], v1[2] + v2[2]};
}

int main(int argc, char* argv[]) {
    std::cout << "=== OSWEC DECAY WECSIM VERIFICATION ===" << std::endl;
    std::cout << "Chrono version: " << CHRONO_VERSION << "\n\n";

    std::string data_dir;
    if (!seastack::chrono::SetInitialEnvironment(data_dir)) return 1;

    std::filesystem::path DATADIR(seastack::chrono::GetDataDir());

    auto body1_meshfname =
        (DATADIR / "demos" / "oswec" / "geometry" / "flap.obj").lexically_normal().generic_string();
    auto body2_meshfname =
        (DATADIR / "demos" / "oswec" / "geometry" / "base.obj").lexically_normal().generic_string();
    auto h5fname =
        (DATADIR / "demos" / "oswec" / "hydroData" / "oswec.h5").lexically_normal().generic_string();

    if (!std::filesystem::exists(body1_meshfname)) {
        std::cerr << "ERROR: flap mesh not found at " << body1_meshfname << std::endl;
        return 1;
    }
    if (!std::filesystem::exists(h5fname)) {
        std::cerr << "ERROR: oswec.h5 not found at " << h5fname << std::endl;
        return 1;
    }

    ChSystemNSC system;
    system.SetGravitationalAcceleration(ChVector3d(0.0, 0.0, -9.81));
    double timestep = 0.03;
    seastack::chrono::UseDefaultSolver(system);
    double simulationDuration = seastack::chrono::GetSimDuration(400.0, 800.0);

    std::vector<double> time_vector;
    std::vector<double> flap_rot;

    std::array<double, 3> origin_to_hinge = {0, 0, -8.9};
    std::array<double, 3> hinge_to_cg     = {0, 0, 5};
    std::array<double, 3> axis            = {0, 1, 0};
    double angle_in_degrees               = 10;

    std::array<double, 3> rotated_hinge_to_cg = rotate_vector_3d(hinge_to_cg, axis, angle_in_degrees);
    std::array<double, 3> new_cg = add_vectors(origin_to_hinge, rotated_hinge_to_cg);

    std::shared_ptr<ChBody> flap_body = chrono_types::make_shared<ChBodyEasyMesh>(
        body1_meshfname, 1000, false, true, false);

    system.Add(flap_body);
    flap_body->SetName("body1");
    auto ang_rad = CH_PI / 18.0;
    flap_body->SetPos(ChVector3d(new_cg[0], new_cg[1], new_cg[2]));
    flap_body->SetRot(QuatFromAngleY(ang_rad));
    flap_body->SetMass(127000.0);
    flap_body->SetInertiaXX(ChVector3d(1.85e6, 1.85e6, 1.85e6));

    std::shared_ptr<ChBody> base_body = chrono_types::make_shared<ChBodyEasyMesh>(
        body2_meshfname, 1000, false, true, false);

    system.Add(base_body);
    base_body->SetName("body2");
    base_body->SetPos(ChVector3d(0, 0, -10.15));
    base_body->SetMass(999);
    base_body->SetInertiaXX(ChVector3d(1, 1, 1));

    auto ground = chrono_types::make_shared<ChBody>();
    system.AddBody(ground);
    ground->SetPos(ChVector3d(0, 0, -10.15));
    ground->SetTag(-1);
    ground->SetFixed(true);
    ground->EnableCollision(false);

    auto anchor = chrono_types::make_shared<ChLinkMateGeneric>();
    anchor->Initialize(base_body, ground, false,
                       base_body->GetVisualModelFrame(),
                       base_body->GetVisualModelFrame());
    system.Add(anchor);
    anchor->SetConstrainedCoords(true, true, true, true, true, true);

    ChQuaternion<> revoluteRot = QuatFromAngleX(CH_PI / 2.0);
    auto revolute = chrono_types::make_shared<ChLinkLockRevolute>();
    revolute->Initialize(base_body, flap_body,
                         ChFramed(ChVector3d(0.0, 0.0, -8.9), revoluteRot));
    system.AddLink(revolute);

    auto no_waves = std::make_shared<NoWave>();

    std::vector<std::shared_ptr<ChBody>> bodies;
    bodies.push_back(flap_body);
    bodies.push_back(base_body);
    HydroSystem hydro_forces(bodies, h5fname, no_waves);

    auto start = std::chrono::high_resolution_clock::now();

    while (system.GetChTime() <= simulationDuration) {
        system.DoStepDynamics(timestep);
        time_vector.push_back(system.GetChTime());
        flap_rot.push_back(flap_body->GetRot().GetCardanAnglesXYZ().y());
    }

    auto end = std::chrono::high_resolution_clock::now();
    unsigned duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    std::cout << "Simulation completed in " << duration << " ms" << std::endl;

    std::string out_dir = seastack::chrono::GetTestOutDir() + "/" + RESULTS_DIR_NAME;
    std::filesystem::create_directories(std::filesystem::path(out_dir));

    std::ofstream outputFile(out_dir + "/" + RESULTS_FILE_NAME + ".txt");
    if (outputFile.is_open()) {
        outputFile << std::left << std::setw(10) << "Time (s)"
                   << std::right << std::setw(16) << "Pitch (rad)" << std::endl;
        for (size_t i = 0; i < time_vector.size(); ++i)
            outputFile << std::left << std::setw(10) << std::setprecision(2) << std::fixed
                       << time_vector[i]
                       << std::right << std::setw(16) << std::setprecision(6) << std::fixed
                       << flap_rot[i] << std::endl;
        outputFile.close();
    } else {
        std::cerr << "Error: Could not open output file for writing." << std::endl;
        return 1;
    }

    return 0;
}
