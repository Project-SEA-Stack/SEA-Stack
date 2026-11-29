/*********************************************************************
 * @file  radiation_ss_component.h
 * @brief Radiation damping force component (state-space approximation).
 *
 * This component provides an alternative to convolution-based radiation
 * damping. Instead of convolving the RIRF kernel with velocity history
 * (O(N) per timestep), it uses a state-space model with exponential and
 * oscillatory modes (O(1) per timestep).
 *
 * INITIALIZATION:
 *   - Reads RIRF kernels K_ij(t) from HydroData
 *   - Fits each kernel using RadiationStateSpaceFitter
 *   - Creates RadiationStateSpaceModel for each DOF pair
 *
 * RUNTIME:
 *   - Steps all models forward with current velocities
 *   - Accumulates radiation forces from all models
 *   - O(1) per timestep vs O(N) for convolution
 *
 * DOF COUPLING:
 *   For a multi-DOF system with N bodies (6N total DOFs), the full RIRF
 *   kernel K is a (6N×6N×T) tensor. Each K_ij(t) represents the force
 *   in DOF i due to unit velocity in DOF j.
 *
 *   This implementation creates a separate state-space model for each
 *   non-zero (i,j) pair. Most pairs are non-zero for single-body systems,
 *   but cross-body coupling depends on the BEM analysis.
 *
 * TYPICAL SPEEDUP:
 *   - 10-20x faster than convolution for simulations > 1000 steps
 *   - Speedup increases with simulation length
 *********************************************************************/

#ifndef SEASTACK_HYDRO_FORCE_COMPONENTS_RADIATION_SS_COMPONENT_H
#define SEASTACK_HYDRO_FORCE_COMPONENTS_RADIATION_SS_COMPONENT_H

#include <seastack/core/force_component.h>
#include <seastack/core/system_state.h>
#include <seastack/hydro/radiation_types.h>
#include <seastack/hydro/radiation/radiation_ss_model.h>
#include <seastack/hydro/radiation/radiation_ss_fitter.h>
#include <Eigen/Dense>
#include <vector>
#include <memory>

namespace seastack::hydro {

class HydroData;

/**
 * @brief Entry for a single fitted DOF-pair model.
 * 
 * Stores the indices (i,j) and the state-space model for K_ij(t).
 */
struct DofPairModel {
    int i;      ///< Output DOF index (0 to 6*num_bodies - 1)
    int j;      ///< Input DOF index (0 to 6*num_bodies - 1)
    double r2;  ///< R² of the fitted realisation, before unstable or unpaired modes are removed
    RadiationStateSpaceModel model;  ///< The fitted model
};

/**
 * @brief Radiation damping force component (state-space approximation).
 * 
 * Computes radiation damping forces using state-space models fitted to
 * RIRF kernels. This provides O(1) per-timestep computation vs O(N) for
 * direct convolution.
 */
class RadiationStateSpaceComponent : public IHydroForceComponent {
public:
    /**
     * @brief Constructor.
     * 
     * Reads RIRF kernels from HydroData, fits state-space models to each
     * DOF-pair kernel, and prepares for runtime computation.
     * 
     * @param file_info Reference to HydroData containing RIRF kernels
     * @param num_bodies Number of bodies in the system
     * @param options State-space fitting options (max_order, r2_threshold)
     */
    RadiationStateSpaceComponent(const HydroData& file_info,
                                  int num_bodies,
                                  const StateSpaceOptions& options);

    /**
     * @brief Get the component type.
     * @return HydroComponentType::kRadiation
     */
    HydroComponentType Type() const override { return HydroComponentType::kRadiation; }

    /**
     * @brief Compute radiation damping force contribution.
     * 
     * Steps all state-space models forward with current velocities,
     * accumulates forces, and adds to inout_forces per body.
     * 
     * @param state Current system state (velocities needed)
     * @param time Current simulation time
     * @param inout_forces Force vector to add contribution to
     */
    void Compute(const SystemState& state,
                 double time,
                 BodyForces& inout_forces) override;

    /**
     * @brief Reset all internal states to zero.
     * 
     * Call this to restart the simulation without recreating the component.
     */
    void Reset();

    // Diagnostics accessors
    int num_dof_pairs() const { return static_cast<int>(dof_pair_models_.size()); }
    int total_modes() const;
    double min_r2() const;
    double max_r2() const;
    /// Kernels below the zero threshold (no coupling; no model needed).
    int zero_kernel_count() const { return zero_kernel_count_; }
    /// Non-zero kernels without a stable fit; their radiation term is omitted.
    int failed_fit_count() const { return failed_fit_count_; }
    /// Fitted kernels whose fitted-model R^2 (before unstable or unpaired
    /// modes are removed) is below StateSpaceOptions::r2_threshold.
    int below_threshold_count() const { return below_threshold_count_; }
    /// States of the fitted realisations dropped as unstable or unpaired.
    int omitted_state_count() const { return omitted_state_count_; }

    bool HasDiagnostics() const { return false; }
    std::vector<KernelFitDiagnostics> GetDiagnostics() const { return {}; }

private:
    int num_bodies_;
    int num_dofs_;  ///< Total DOFs = 6 * num_bodies
    StateSpaceOptions options_;
    
    std::vector<DofPairModel> dof_pair_models_;  ///< Fitted models for all DOF pairs
    int zero_kernel_count_ = 0;
    int failed_fit_count_ = 0;
    int below_threshold_count_ = 0;
    int omitted_state_count_ = 0;
    
    double prev_time_;
    bool has_prev_time_;
    
    // Reusable buffers to avoid per-timestep allocations
    Eigen::VectorXd velocity_buffer_;      ///< Buffer for velocity vector extraction
    Eigen::VectorXd force_radiation_buffer_;  ///< Buffer for radiation force accumulation
    
    /**
     * @brief Initialize by fitting models to RIRF kernels.
     * 
     * For each (i,j) DOF pair:
     *   1. Extract K_ij(t) from HydroData
     *   2. Fit using RadiationStateSpaceFitter
     *   3. Create RadiationStateSpaceModel
     *   4. Store in dof_pair_models_
     * 
     * @param file_info HydroData containing RIRF kernels
     */
    void InitializeFromRirf(const HydroData& file_info);
    
    /**
     * @brief Extract velocity vector from system state.
     * 
     * @param state Current system state
     * @param out_velocity Output vector [6*num_bodies] (linear, angular for each body),
     *        in each body's heading frame (heading_frame.h)
     */
    void ExtractVelocityVector(const SystemState& state, Eigen::VectorXd& out_velocity) const;
    
    /**
     * @brief Accumulate forces into BodyForces structure.
     * 
     * @param state Current system state (heading of each body)
     * @param f_rad Total radiation force vector [6*num_bodies], heading frame
     * @param inout_forces Force output structure (per body)
     */
    void AccumulateForces(const SystemState& state,
                          const Eigen::VectorXd& f_rad,
                          BodyForces& inout_forces) const;
};

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_FORCE_COMPONENTS_RADIATION_SS_COMPONENT_H

