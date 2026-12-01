/*********************************************************************
 * @file  radiation_component.h
 * @brief Radiation damping force component (velocity history convolution).
 *********************************************************************/

#ifndef SEASTACK_HYDRO_FORCE_COMPONENTS_RADIATION_COMPONENT_H
#define SEASTACK_HYDRO_FORCE_COMPONENTS_RADIATION_COMPONENT_H

#include <seastack/core/force_component.h>
#include <seastack/core/system_state.h>
#include <seastack/hydro/radiation_types.h>
#include <seastack/hydro/radiation/radiation_rirf_convolution.h>
#include <seastack/hydro/radiation/radiation_rirf_processing.h>
#include <Eigen/Dense>
#include <vector>
#include <memory>

namespace seastack::hydro {

class HydroData;

/**
 * @brief Radiation damping force component (RIRF convolution).
 * 
 * Computes radiation damping forces via convolution of RIRF kernels
 * with body velocity history. Supports optional kernel processing
 * (smoothing and/or tapering) via RadiationKernelProcessing.
 *
 * The kernel is taken from the HydroData in dimensional units, processed if
 * requested, and handed to RadiationRirfConvolution once, on the first call
 * to Compute(). Each call then records the body velocities in each body's
 * heading frame (heading_frame.h), evaluates the convolution and subtracts
 * the result, rotated back to the world frame, from the body forces.
 */
class RadiationComponent : public IHydroForceComponent {
public:
    /**
     * @brief Constructor.
     * 
     * @param file_info Reference to HydroData containing RIRF kernels
     * @param num_bodies Number of bodies in the system
     * @param rirf_steps Number of time steps in RIRF (truncated to [0, T] by
     *                    HydroSystem::CreateRadiationComponent() when truncation is set)
     * @param rirf_time_vector Time vector for RIRF (same truncation applies)
     * @param rirf_width_vector Width vector for RIRF (for trapezoidal integration)
     * @param kernel_processing Composable smoothing/tapering options (defaults are no-ops)
     * @param diagnostics_output_dir Directory for diagnostics output (CSV files)
     */
    RadiationComponent(const HydroData& file_info,
                  int num_bodies,
                  int rirf_steps,
                  const Eigen::VectorXd& rirf_time_vector,
                  const Eigen::VectorXd& rirf_width_vector,
                  const RadiationKernelProcessing& kernel_processing,
                  const std::string& diagnostics_output_dir);

    HydroComponentType Type() const override { return HydroComponentType::kRadiation; }

    void Compute(const SystemState& state,
                double time,
                BodyForces& inout_forces) override;

private:
    const HydroData& file_info_;
    int num_bodies_;
    RadiationKernelProcessing kernel_processing_;
    std::string diagnostics_output_dir_;
    
    std::unique_ptr<RadiationRirfConvolution> convolution_;
    Eigen::VectorXd rirf_time_vector_;
    Eigen::VectorXd rirf_width_vector_;

    bool kernel_ready_ = false;

    // Reusable buffer for body velocities to avoid per-timestep allocation
    std::vector<std::vector<double>> body_velocities_buffer_;

    /// Build the kernel (processed if requested) and give it to the
    /// convolution. Done once, on the first Compute().
    void EnsureKernel();
};

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_FORCE_COMPONENTS_RADIATION_COMPONENT_H

