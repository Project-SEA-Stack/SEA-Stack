/*********************************************************************
 * @file  test_radiation_component.cpp
 * @brief RadiationComponent on the bundled BEM data against a direct sum.
 *
 * RadiationComponent::Compute() subtracts from the body forces
 *
 *   F_i(t) = sum_j sum_k K_ij(tau_k) w_k v_j(t - tau_k)
 *
 * with K the retardation kernel of the BEM file in dimensional units
 * (HydroData::GetRIRFVal, i.e. rho times the stored value), optionally
 * smoothed and tapered (ProcessRirfKernels), w_k the trapezoid weights of the
 * lag grid and v the body velocities in each body's heading frame.
 *
 * The time step is the lag spacing of the file, so every lagged velocity is
 * a stored sample and the reference sum needs no interpolation. Cases:
 *   - sphere (1 body), kernel as stored;
 *   - RM3 (2 bodies with body-to-body coupling), kernel as stored;
 *   - RM3, kernel smoothed and tapered;
 *   - RM3, kernel truncated at 8 s;
 *   - RM3 with the float yawed: velocities and forces rotate with the heading.
 *
 * Needs the bundled sphere.h5 and rm3.h5 (HydroIO); no Chrono.
 *********************************************************************/

#include <seastack/core/system_state.h>
#include <seastack/core/types.h>
#include <seastack/hydro/force_components/radiation_component.h>
#include <seastack/hydro/heading_frame.h>
#include <seastack/hydro/hydro_data.h>
#include <seastack/hydro/hydro_setup_helpers.h>
#include <seastack/hydro/radiation/radiation_rirf_processing.h>
#include <seastack/hydro/radiation_types.h>
#include <seastack/hydro_io/h5_reader.h>

#include <Eigen/Dense>
#include <unsupported/Eigen/CXX11/Tensor>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

using namespace seastack::hydro;

namespace {

int g_pass = 0;
int g_fail = 0;

void Check(bool condition, const std::string& label) {
    if (condition) {
        ++g_pass;
    } else {
        ++g_fail;
        std::cerr << "FAIL: " << label << "\n";
    }
}

/// World-frame velocity of body `body`, component `dof` (0-2 linear, 3-5 angular).
double WorldVelocity(int body, int dof, double t) {
    const double amplitude = (dof < 3) ? 0.4 : 0.05;
    return amplitude * (std::sin((0.6 + 0.07 * dof + 0.04 * body) * t + 0.5 * dof) +
                        0.3 * std::sin((1.7 + 0.05 * dof) * t + 1.1 * body));
}

struct CaseSetup {
    std::string label;
    std::string h5_file;
    int num_bodies = 1;
    RadiationKernelProcessing processing;  // default: kernel as stored
    double truncation_time = 0.0;          // [s], 0 = full kernel
    double yaw_body1 = 0.0;                // [rad]
};

/// Largest difference between the component and the direct sum over the
/// checked steps, relative to the largest force component.
double RunCase(const CaseSetup& setup) {
    const HydroData data = seastack::hydro_io::H5FileInfo(setup.h5_file, setup.num_bodies).ReadH5Data();
    const int n = kDofPerBody * setup.num_bodies;

    // Lag grid and weights, as HydroModelBuilder prepares them.
    const Eigen::VectorXd tau = TruncateRirfTimeVector(data.GetRIRFTimeVector(), setup.truncation_time);
    const Eigen::VectorXd width = ComputeRirfWidthVector(tau);
    const int steps = static_cast<int>(tau.size());
    const double dt = tau[1] - tau[0];

    // Reference kernel K(row, col, step) [dimensional].
    std::vector<Eigen::Tensor<double, 3>> kernel;
    auto stored = [&data](int body, int row_dof, int col, int step) {
        return data.GetRIRFVal(body, row_dof, col, step);
    };
    if (setup.processing.RequiresProcessing()) {
        kernel = ProcessRirfKernels(setup.num_bodies, steps, tau, stored, setup.processing);
    } else {
        kernel.assign(setup.num_bodies, Eigen::Tensor<double, 3>(kDofPerBody, n, steps));
        for (int b = 0; b < setup.num_bodies; ++b)
            for (int row_dof = 0; row_dof < kDofPerBody; ++row_dof)
                for (int col = 0; col < n; ++col)
                    for (int s = 0; s < steps; ++s) kernel[b](row_dof, col, s) = stored(b, row_dof, col, s);
    }

    RadiationComponent component(data, setup.num_bodies, steps, tau, width, setup.processing, "");

    SystemState state;
    state.bodies.resize(setup.num_bodies);
    state.bodies[0].orientation_rpy[2] = setup.yaw_body1;

    // heading_velocity[step][dof]: what the component should have recorded.
    std::vector<std::vector<double>> heading_velocity;
    const int total_steps = steps + 12;
    double worst = 0.0;
    for (int step = 0; step < total_steps; ++step) {
        const double t = step * dt;
        std::vector<double> recorded(n);
        for (int b = 0; b < setup.num_bodies; ++b) {
            BodyState& body = state.bodies[b];
            for (int d = 0; d < 3; ++d) {
                body.linear_velocity[d] = WorldVelocity(b, d, t);
                body.angular_velocity[d] = WorldVelocity(b, d + 3, t);
            }
            const Eigen::Matrix3d world_to_heading = HeadingToWorld(body).transpose();
            const Eigen::Vector3d linear = world_to_heading * body.linear_velocity;
            const Eigen::Vector3d angular = world_to_heading * body.angular_velocity;
            for (int d = 0; d < 3; ++d) {
                recorded[kDofPerBody * b + d] = linear[d];
                recorded[kDofPerBody * b + 3 + d] = angular[d];
            }
        }
        heading_velocity.push_back(recorded);

        BodyForces forces(setup.num_bodies);
        component.Compute(state, t, forces);

        // Check once the record covers the kernel (steady state).
        if (step < steps + 1 || (step != steps + 1 && step != total_steps - 1)) continue;
        Eigen::VectorXd expected = Eigen::VectorXd::Zero(n);
        for (int k = 0; k < steps; ++k) {
            const std::vector<double>& v = heading_velocity[step - k];
            for (int col = 0; col < n; ++col) {
                for (int row = 0; row < n; ++row) {
                    expected[row] += kernel[row / kDofPerBody](row % kDofPerBody, col, k) * width[k] * v[col];
                }
            }
        }
        // The component subtracts the radiation force, rotated to the world frame.
        double scale = 0.0;
        double difference = 0.0;
        for (int b = 0; b < setup.num_bodies; ++b) {
            const Eigen::Matrix3d heading_to_world = HeadingToWorld(state.bodies[b]);
            const Eigen::Vector3d force = -(heading_to_world * expected.segment<3>(kDofPerBody * b));
            const Eigen::Vector3d moment = -(heading_to_world * expected.segment<3>(kDofPerBody * b + 3));
            scale = std::max({scale, force.cwiseAbs().maxCoeff(), moment.cwiseAbs().maxCoeff()});
            difference = std::max({difference, (forces[b].force - force).cwiseAbs().maxCoeff(),
                                   (forces[b].moment - moment).cwiseAbs().maxCoeff()});
        }
        Check(scale > 1.0, setup.label + ": reference force is non-zero");
        worst = std::max(worst, difference / scale);
    }
    return worst;
}

}  // namespace

int main() {
    constexpr double kTolerance = 1.0e-11;  // relative; differences are rounding only

    CaseSetup sphere{"sphere, stored kernel", SEASTACK_TEST_SPHERE_H5_FILE, 1};
    Check(RunCase(sphere) < kTolerance, sphere.label);

    CaseSetup rm3{"rm3, stored kernel", SEASTACK_TEST_RM3_H5_FILE, 2};
    Check(RunCase(rm3) < kTolerance, rm3.label);

    CaseSetup smoothed = rm3;
    smoothed.label = "rm3, smoothed and tapered kernel";
    smoothed.processing = RadiationKernelProcessing::DefaultSmoothing();
    Check(RunCase(smoothed) < kTolerance, smoothed.label);

    CaseSetup truncated = rm3;
    truncated.label = "rm3, kernel truncated at 8 s";
    truncated.truncation_time = 8.0;
    Check(RunCase(truncated) < kTolerance, truncated.label);

    CaseSetup yawed = rm3;
    yawed.label = "rm3, float yawed 0.4 rad";
    yawed.yaw_body1 = 0.4;
    Check(RunCase(yawed) < kTolerance, yawed.label);

    std::cout << "Results: " << g_pass << " passed, " << g_fail << " failed\n";
    return g_fail == 0 ? 0 : 1;
}
