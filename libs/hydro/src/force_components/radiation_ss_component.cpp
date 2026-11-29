/*********************************************************************
 * @file  radiation_ss_component.cpp
 * @brief Implementation of radiation state-space force component.
 *
 * IMPLEMENTATION NOTES:
 *
 * 1. DOF INDEXING
 *    For N bodies, we have 6N total DOFs. DOF indexing is:
 *      Body 0: DOFs 0-5 (surge, sway, heave, roll, pitch, yaw)
 *      Body 1: DOFs 6-11
 *      ...etc
 *
 * 2. RIRF INDEXING
 *    HydroData provides RIRF via GetRIRFVal(body, row_dof, col, step):
 *      - body: which body (0 to num_bodies-1)
 *      - row_dof: output DOF within body (0-5)
 *      - col: column DOF (0 to 6*num_bodies-1)
 *      - step: time step (0 to rirf_steps-1)
 *
 *    We convert to global (i,j) indexing:
 *      i = body * 6 + row_dof  (global output DOF)
 *      j = col                  (global input DOF)
 *
 * 3. FIT QUALITY
 *    We skip fitting for kernels that are essentially zero (norm < 1e-10).
 *    This avoids creating models for DOF pairs with no coupling.
 *
 * 4. RUNTIME COMPUTATION
 *    For each timestep:
 *      1. Extract velocity vector v from SystemState
 *      2. Compute dt = time - prev_time
 *      3. For each DOF pair (i,j):
 *           model.Step(dt, v[j])
 *           f_rad[i] += model.GetForce()
 *      4. Apply forces to BodyForces (with negative sign for damping)
 *********************************************************************/

#include <seastack/hydro/force_components/radiation_ss_component.h>
#include "../radiation/retained_model_report.h"
#include <seastack/hydro/heading_frame.h>
#include <seastack/hydro/hydro_data.h>
#include <seastack/infra/logging.h>

#include <Eigen/Dense>
#include <algorithm>
#include <stdexcept>
#include <sstream>
#include <string>

namespace {

constexpr double kDefaultDt = 0.01;
constexpr double kKernelZeroThreshold = 1e-10;

/// "K(body1 heave <- body2 pitch)": response DOF i, source DOF j.
std::string DofPairName(const seastack::hydro::HydroData& data, int i, int j) {
    using seastack::hydro::kDofPerBody;
    static const char* kDofNames[] = {"surge", "sway", "heave", "roll", "pitch", "yaw"};
    const auto& bodies = data.GetBodyInfos();
    auto name = [&](int dof) {
        const int b = dof / kDofPerBody;
        const std::string body = b < static_cast<int>(bodies.size()) && !bodies[b].body_name.empty()
                                     ? bodies[b].body_name
                                     : "body" + std::to_string(b + 1);
        return body + " " + kDofNames[dof % kDofPerBody];
    };
    return "K(" + name(i) + " <- " + name(j) + ")";
}

constexpr double kFallbackDt = 0.001;

}  // namespace

namespace seastack::hydro {

RadiationStateSpaceComponent::RadiationStateSpaceComponent(
    const HydroData& file_info,
    int num_bodies,
    const StateSpaceOptions& options)
    : num_bodies_(num_bodies),
      num_dofs_(kDofPerBody * num_bodies),
      options_(options),
      prev_time_(0.0),
      has_prev_time_(false) {
    
    if (num_bodies_ <= 0) {
        throw std::invalid_argument(
            "RadiationStateSpaceComponent: num_bodies must be > 0");
    }

    // Pre-allocate buffers
    velocity_buffer_.resize(num_dofs_);
    force_radiation_buffer_.resize(num_dofs_);

    // Initialize state-space models from RIRF data
    InitializeFromRirf(file_info);
}

void RadiationStateSpaceComponent::InitializeFromRirf(const HydroData& file_info) {
    // Get RIRF dimensions and time vector
    const int rirf_steps = file_info.GetRIRFDims(2);
    const Eigen::VectorXd rirf_time = file_info.GetRIRFTimeVector();
    
    if (rirf_steps <= 0 || rirf_time.size() != rirf_steps) {
        throw std::runtime_error(
            "RadiationStateSpaceComponent: Invalid RIRF data dimensions");
    }

    // Compute dt from time vector (assume uniform spacing)
    const double dt = (rirf_steps > 1) 
        ? (rirf_time(rirf_time.size() - 1) - rirf_time(0)) / (rirf_steps - 1)
        : kDefaultDt;

    // Create fitter with user options
    RadiationStateSpaceFitter fitter(options_);

    // Reserve space for models (worst case: all pairs are non-zero)
    dof_pair_models_.reserve(num_dofs_ * num_dofs_);

    int fitted_count = 0;
    zero_kernel_count_ = 0;
    failed_fit_count_ = 0;
    below_threshold_count_ = 0;
    omitted_state_count_ = 0;
    double worst_r2 = 2.0;
    std::string worst_pair;
    int reduced_kernels = 0;  // retained model has fewer states than the fit

    // Iterate over all DOF pairs (i,j)
    for (int i = 0; i < num_dofs_; ++i) {
        for (int j = 0; j < num_dofs_; ++j) {
            // Extract kernel K_ij(t) from HydroData
            // Convert global i to (body, row_dof)
            const int body_i = i / kDofPerBody;
            const int row_dof = i % kDofPerBody;
            const int col = j;  // Column is already global index

            // Build kernel vector
            Eigen::VectorXd K(rirf_steps);
            for (int step = 0; step < rirf_steps; ++step) {
                K(step) = file_info.GetRIRFVal(body_i, row_dof, col, step);
            }

            // A zero kernel has no coupling and needs no model (not a failed fit).
            const double K_norm = K.norm();
            if (K_norm < kKernelZeroThreshold) {
                ++zero_kernel_count_;
                continue;
            }

            StateSpaceFitResult result = fitter.FitKernel(K, dt);
            const std::string pair = DofPairName(file_info, i, j);

            if (!result.IsValid()) {
                ++failed_fit_count_;
                LOG_WARNING("State-space radiation: no fit selected for kernel " << pair
                            << " (norm " << K_norm << "); this radiation term is omitted.");
                continue;
            }

            RadiationStateSpaceModel model = RadiationStateSpaceModel::FromFitResult(result);
            model.Reset();
            omitted_state_count_ += result.order - model.total_states();
            if (model.total_states() == 0) {
                ++failed_fit_count_;
                LOG_WARNING("State-space radiation: kernel " << pair << " keeps 0 of " << result.order
                            << " fitted states (every mode is unstable or unpaired; fitted-model R^2 = "
                            << result.r2 << "; no retained model, so no retained-model R^2); "
                            << "this radiation term is omitted.");
                continue;
            }
            if (model.total_states() < result.order) {
                ++reduced_kernels;
                LOG_WARNING(RetainedModelReport(pair, result, model, K, dt, options_.r2_num_samples));
            }
            if (result.r2 < options_.r2_threshold) {
                ++below_threshold_count_;
                LOG_WARNING("State-space radiation: kernel " << pair << " fitted-model R^2 = " << result.r2
                            << " at order " << result.order << " (max_order " << options_.max_order
                            << ", before unstable or unpaired modes are removed) is below r2_threshold "
                            << options_.r2_threshold << "; the fit is used.");
            }
            if (result.r2 < worst_r2) {
                worst_r2 = result.r2;
                worst_pair = pair;
            }

            // Store the model
            DofPairModel dof_model;
            dof_model.i = i;
            dof_model.j = j;
            dof_model.r2 = result.r2;
            dof_model.model = std::move(model);
            dof_pair_models_.push_back(std::move(dof_model));

            ++fitted_count;
        }
    }

    // Log summary
    {
        std::ostringstream oss;
        oss << "[RadiationStateSpaceComponent] Initialized: "
            << num_bodies_ << " bodies (" << num_dofs_ << " DOFs), "
            << fitted_count << " kernels fitted, "
            << zero_kernel_count_ << " zero, "
            << failed_fit_count_ << " without a retained model, "
            << total_modes() << " modes (" << omitted_state_count_ << " unstable or unpaired states omitted; "
            << reduced_kernels << " kernels keep fewer states than fitted)";
        if (fitted_count > 0) {
            // R² of each fitted realisation, before unstable or unpaired modes are removed.
            oss << ", fitted-model R² range: [" << min_r2() << ", " << max_r2() << "] (lowest " << worst_pair << "), "
                << below_threshold_count_ << " below r2_threshold " << options_.r2_threshold;
        }
        LOG_INFO(oss.str());
    }
}

void RadiationStateSpaceComponent::Compute(
    const SystemState& state,
    double time,
    BodyForces& inout_forces) {
    
    // Validate state and forces sizes
    if (static_cast<int>(state.bodies.size()) != num_bodies_) {
        throw std::runtime_error(
            "RadiationStateSpaceComponent::Compute: state.bodies.size() mismatch");
    }
    if (static_cast<int>(inout_forces.size()) != num_bodies_) {
        throw std::runtime_error(
            "RadiationStateSpaceComponent::Compute: inout_forces.size() mismatch");
    }

    // Extract velocity vector from state (use member buffer)
    ExtractVelocityVector(state, velocity_buffer_);
    const Eigen::VectorXd& v = velocity_buffer_;

    // Compute time step
    double dt;
    if (!has_prev_time_) {
        // First call - use a small default dt
        dt = kFallbackDt;  // Will be overwritten next step
        has_prev_time_ = true;
    } else {
        dt = time - prev_time_;
    }
    prev_time_ = time;

    // Handle zero or negative dt (can happen at initialization)
    if (dt <= 0.0) {
        dt = kFallbackDt;
    }

    // Accumulate radiation forces (use member buffer)
    force_radiation_buffer_.setZero();

    for (auto& dof_model : dof_pair_models_) {
        // Step the model with velocity from input DOF j
        dof_model.model.Step(dt, v(dof_model.j));
        
        // Accumulate force contribution to output DOF i
        force_radiation_buffer_(dof_model.i) += dof_model.model.GetForce();
    }

    // Add forces to output (with negative sign for damping)
    AccumulateForces(state, force_radiation_buffer_, inout_forces);
}

void RadiationStateSpaceComponent::Reset() {
    for (auto& dof_model : dof_pair_models_) {
        dof_model.model.Reset();
    }
    prev_time_ = 0.0;
    has_prev_time_ = false;
}

void RadiationStateSpaceComponent::ExtractVelocityVector(
    const SystemState& state,
    Eigen::VectorXd& out_velocity) const {
    
    for (int b = 0; b < num_bodies_; ++b) {
        const auto& body_state = state.bodies[b];
        const int offset = b * kDofPerBody;
        const Eigen::Matrix3d world_to_heading = HeadingToWorld(body_state).transpose();

        // Linear velocities (surge, sway, heave) and angular velocities (roll, pitch, yaw)
        out_velocity.segment<3>(offset)     = world_to_heading * body_state.linear_velocity;
        out_velocity.segment<3>(offset + 3) = world_to_heading * body_state.angular_velocity;
    }
}

void RadiationStateSpaceComponent::AccumulateForces(
    const SystemState& state,
    const Eigen::VectorXd& f_rad,
    BodyForces& inout_forces) const {
    
    // Map radiation forces to per-body forces (heading frame to world).
    // Radiation damping opposes motion, so we SUBTRACT.
    for (int b = 0; b < num_bodies_; ++b) {
        const int offset = b * kDofPerBody;
        const Eigen::Matrix3d heading_to_world = HeadingToWorld(state.bodies[b]);
        inout_forces[b].force  -= heading_to_world * f_rad.segment<3>(offset);
        inout_forces[b].moment -= heading_to_world * f_rad.segment<3>(offset + 3);
    }
}

int RadiationStateSpaceComponent::total_modes() const {
    int total = 0;
    for (const auto& dof_model : dof_pair_models_) {
        total += dof_model.model.total_modes();
    }
    return total;
}

double RadiationStateSpaceComponent::min_r2() const {
    if (dof_pair_models_.empty()) return 0.0;
    double min_val = dof_pair_models_[0].r2;
    for (const auto& dof_model : dof_pair_models_) {
        min_val = std::min(min_val, dof_model.r2);
    }
    return min_val;
}

double RadiationStateSpaceComponent::max_r2() const {
    if (dof_pair_models_.empty()) return 0.0;
    double max_val = dof_pair_models_[0].r2;
    for (const auto& dof_model : dof_pair_models_) {
        max_val = std::max(max_val, dof_model.r2);
    }
    return max_val;
}

}  // namespace seastack::hydro
