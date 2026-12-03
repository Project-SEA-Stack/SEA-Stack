/*********************************************************************
 * @file  radiation_component.cpp
 * @brief Implementation of radiation damping force component.
 *********************************************************************/

#include <seastack/hydro/force_components/radiation_component.h>
#include <seastack/core/force_component.h>
#include <seastack/hydro/heading_frame.h>
#include <seastack/hydro/hydro_data.h>

#include <Eigen/Dense>
#include <algorithm>
#include <stdexcept>

namespace seastack::hydro {

RadiationComponent::RadiationComponent(
    const HydroData& file_info,
    int num_bodies,
    int rirf_steps,
    const Eigen::VectorXd& rirf_time_vector,
    const Eigen::VectorXd& rirf_width_vector,
    const RadiationKernelProcessing& kernel_processing,
    const std::string& diagnostics_output_dir)
    : file_info_(file_info),
      num_bodies_(num_bodies),
      kernel_processing_(kernel_processing),
      diagnostics_output_dir_(diagnostics_output_dir),
      convolution_(std::make_unique<RadiationRirfConvolution>(
          num_bodies, rirf_steps, rirf_time_vector, rirf_width_vector)),
      rirf_time_vector_(rirf_time_vector),
      rirf_width_vector_(rirf_width_vector) {
    // Require at least one body for radiation damping computation.
    if (num_bodies_ <= 0) {
        throw std::invalid_argument(
            "RadiationComponent: num_bodies must be > 0 (got " + std::to_string(num_bodies_) + ")");
    }

    // Validate RIRF time series data from HDF5.
    if (rirf_steps <= 0) {
        throw std::invalid_argument(
            "RadiationComponent: rirf_steps must be > 0 (got " + std::to_string(rirf_steps) +
            "). Check that HDF5 file contains valid RIRF data.");
    }

    // Validate RIRF time and width vectors match the expected size.
    if (static_cast<int>(rirf_time_vector_.size()) != rirf_steps) {
        throw std::invalid_argument(
            "RadiationComponent: rirf_time_vector size mismatch (expected " +
            std::to_string(rirf_steps) + ", got " + std::to_string(rirf_time_vector_.size()) + ")");
    }
    if (static_cast<int>(rirf_width_vector_.size()) != rirf_steps) {
        throw std::invalid_argument(
            "RadiationComponent: rirf_width_vector size mismatch (expected " +
            std::to_string(rirf_steps) + ", got " + std::to_string(rirf_width_vector_.size()) + ")");
    }
    
    // Pre-allocate body velocities buffer (num_bodies_ x 6 DOF)
    body_velocities_buffer_.resize(num_bodies_);
    for (int b = 0; b < num_bodies_; ++b) {
        body_velocities_buffer_[b].resize(6);
    }
}

void RadiationComponent::EnsureKernel() {
    if (kernel_ready_) {
        return;
    }

    const int steps = static_cast<int>(rirf_time_vector_.size());
    const int total_dofs = kDofPerBody * num_bodies_;
    if (file_info_.GetRIRFDims(2) < steps) {
        throw std::out_of_range("RadiationComponent: the RIRF in the hydro data has " +
                                std::to_string(file_info_.GetRIRFDims(2)) + " time samples, fewer than the " +
                                std::to_string(steps) + " requested");
    }

    // Kernel in dimensional units (HydroData applies rho).
    auto stored_kernel = [this](int body, int row_dof, int col, int step) -> double {
        return file_info_.GetRIRFVal(body, row_dof, col, step);
    };

    std::vector<Eigen::Tensor<double, 3>> kernel;
    if (kernel_processing_.RequiresProcessing()) {
        kernel = ProcessRirfKernels(num_bodies_, steps, rirf_time_vector_, stored_kernel, kernel_processing_,
                                    diagnostics_output_dir_);
    } else {
        kernel.assign(num_bodies_, Eigen::Tensor<double, 3>(kDofPerBody, total_dofs, steps));
        for (int body = 0; body < num_bodies_; ++body) {
            for (int step = 0; step < steps; ++step) {
                for (int col = 0; col < total_dofs; ++col) {
                    for (int row_dof = 0; row_dof < kDofPerBody; ++row_dof) {
                        kernel[body](row_dof, col, step) = stored_kernel(body, row_dof, col, step);
                    }
                }
            }
        }
    }

    convolution_->SetKernel(kernel);
    kernel_ready_ = true;
}

void RadiationComponent::Compute(const SystemState& state,
                             double time,
                             BodyForces& inout_forces) {
    // Internal consistency check: state and forces must match expected body count.
    if (static_cast<int>(state.bodies.size()) != num_bodies_) {
        throw std::runtime_error(
            "RadiationComponent::Compute: state.bodies.size() mismatch (expected " +
            std::to_string(num_bodies_) + ", got " + std::to_string(state.bodies.size()) + ")");
    }
    if (static_cast<int>(inout_forces.size()) != num_bodies_) {
        throw std::runtime_error(
            "RadiationComponent::Compute: inout_forces.size() mismatch (expected " +
            std::to_string(num_bodies_) + ", got " + std::to_string(inout_forces.size()) + ")");
    }

    EnsureKernel();

    // Prepare body velocities for recording (use member buffer), in each
    // body's heading frame (heading_frame.h).
    for (int b = 0; b < num_bodies_; ++b) {
        const auto& body_state = state.bodies[b];
        const Eigen::Matrix3d world_to_heading = HeadingToWorld(body_state).transpose();
        const Eigen::Vector3d v_lin = world_to_heading * body_state.linear_velocity;
        const Eigen::Vector3d v_ang = world_to_heading * body_state.angular_velocity;
        for (int d = 0; d < 3; ++d) {
            body_velocities_buffer_[b][d]     = v_lin[d];
            body_velocities_buffer_[b][3 + d] = v_ang[d];
        }
    }

    // Record velocities in the convolution module
    convolution_->RecordVelocities(time, body_velocities_buffer_);

    const std::vector<double>& force_flat = convolution_->ComputeForces();

    // Map flat vector to per-body forces and add to inout_forces.
    // Radiation damping opposes motion, so we SUBTRACT (add with negative sign).
    // This ensures HydroSystem::Evaluate() produces: total = hydrostatics - radiation + waves.
    for (int b = 0; b < num_bodies_; ++b) {
        const int body_offset = kDofPerBody * b;
        const Eigen::Matrix3d heading_to_world = HeadingToWorld(state.bodies[b]);
        const Eigen::Vector3d f_heading(force_flat[body_offset + 0], force_flat[body_offset + 1],
                                        force_flat[body_offset + 2]);
        const Eigen::Vector3d m_heading(force_flat[body_offset + 3], force_flat[body_offset + 4],
                                        force_flat[body_offset + 5]);
        inout_forces[b].force  -= heading_to_world * f_heading;
        inout_forces[b].moment -= heading_to_world * m_heading;
    }
}

}  // namespace seastack::hydro

