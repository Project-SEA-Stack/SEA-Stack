/*********************************************************************
 * @file  excitation_irf_component.h
 * @brief Wave excitation force via IRF convolution with elevation history.
 *
 * Computes excitation forces using the time-domain integral:
 *
 *   F_exc(t) = integral_0^T_max  K_exc(tau) * eta(t - tau) dtau
 *
 * where K_exc is the excitation impulse response function from the H5
 * file and eta is the free-surface elevation (queried from the wave
 * object at the origin).
 *
 * This component reproduces the force computation of the removed
 * IrregularWaves class and is intended for long-crested seas where
 * backward compatibility with the IRF-calibrated regression tests is
 * required.  The kernel K_exc is taken for the sea's wave direction,
 * interpolated between BEM headings (see SelectKernelForHeading).
 * Seas with several directions are rejected: use the frequency-domain
 * ExcitationComponent instead.
 *********************************************************************/

#ifndef SEASTACK_HYDRO_FORCE_COMPONENTS_EXCITATION_IRF_COMPONENT_H
#define SEASTACK_HYDRO_FORCE_COMPONENTS_EXCITATION_IRF_COMPONENT_H

#include <seastack/core/force_component.h>
#include <seastack/core/system_state.h>
#include <seastack/hydro/waves/ramp.h>
#include <seastack/hydro/waves/wave_base.h>

#include <Eigen/Dense>
#include <memory>
#include <vector>

namespace seastack::hydro {

class HydroData;

/// Excitation IRF kernel (6 x Nt) for a wave direction [rad, CCW from +X].
/// A direction on a BEM heading returns that heading's kernel unchanged;
/// otherwise kernels are blended linearly between the bracketing headings
/// with FindHeadingBracket(), as in the frequency-domain path. Returns
/// `fallback` when there is at most one heading or the kernel count does not
/// match bem_headings.
Eigen::MatrixXd SelectKernelForHeading(const std::vector<Eigen::MatrixXd>& kernels_by_heading,
                                       const Eigen::VectorXd& bem_headings,
                                       double direction_rad,
                                       const Eigen::MatrixXd& fallback);

class ExcitationIrfComponent : public IHydroForceComponent {
  public:
    /**
     * @param data        HydroData containing excitation IRF kernels (per-body).
     * @param waves       Wave object used to query eta(t) at each time step.
     * @param num_bodies  Number of hydrodynamic bodies.
     * @param truncation_time  Maximum IRF lag [s].  0 = use full kernel.
     * @param ramp_duration    Ramp duration [s].  0 = no ramp.
     *                         Applied per-sample inside the convolution:
     *                         eta(t-tau) *= RampFactor(t-tau).
     * @param ramp_shape       Ramp shape (see ramp.h); linear unless set explicitly.
     */
    ExcitationIrfComponent(const HydroData& data,
                           std::shared_ptr<WaveBase> waves,
                           int num_bodies,
                           double truncation_time = 0.0,
                           double ramp_duration = 0.0,
                           RampShape ramp_shape = RampShape::kLinear);

    HydroComponentType Type() const override { return HydroComponentType::kExcitation; }

    void Compute(const SystemState& state,
                 double time,
                 BodyForces& inout_forces) override;

    /// Wave components whose cos/sin(omega * tau) tables are held (diagnostic):
    /// after live period or direction changes, only sets the kernel can reach.
    Eigen::Index CachedComponentCount() const { return comp_amplitudes_.size(); }

  private:
    const HydroData& data_;
    std::shared_ptr<WaveBase> waves_;
    int num_bodies_;
    double ramp_duration_;
    RampShape ramp_shape_;

    // Per-body excitation IRF data (copied once, optionally truncated).
    struct BodyIrf {
        Eigen::VectorXd time_vec;    // tau grid [s], length N
        Eigen::VectorXd width_vec;   // trapezoidal quadrature weights
        Eigen::MatrixXd kernel;      // K_exc(dof, step), 6 x N
    };
    std::vector<BodyIrf> body_irfs_;

    /// Ramp r(t) of shape ramp_shape_: 0 at t<=0, 1 at t>=ramp_duration_.
    double RampFactor(double t) const;

    // Fast-path data for LDWF waves (precomputed from component list).
    bool has_fast_path_ = false;
    Eigen::VectorXd comp_amplitudes_;   // A_i, length N_comp
    Eigen::VectorXd comp_omegas_;       // omega_i
    Eigen::VectorXd comp_phases_;       // phi_i
    Eigen::MatrixXd irf_cos_wt_;        // cos(omega_i * tau_j), shape (N_irf, N_comp)
    Eigen::MatrixXd irf_sin_wt_;        // sin(omega_i * tau_j), shape (N_irf, N_comp)

    // Reusable buffer for eta_at_tau to avoid per-timestep allocation
    Eigen::VectorXd eta_at_tau_buffer_;

    void TryBuildFastPath();
    void ComputeFastPath(double time, Eigen::VectorXd& eta_at_tau) const;
    void ComputeSlowPath(double time, Eigen::VectorXd& eta_at_tau) const;

    // Live period or direction changes (WaveBase::GetWaveLayers). Each layer
    // is long-crested and convolved with the kernel for its own direction:
    //   F(t) = sum_l int K_l(tau) w_l(t - tau) eta_l(t - tau) dtau
    // (times the ramp and e(t - tau)). Kernels per body for layers 1, 2, ...;
    // layer 0 uses body_irfs_[b].kernel.
    std::vector<std::vector<Eigen::MatrixXd>> layer_kernels_;
    Eigen::VectorXd layer_eta_buffer_, layer_weight_buffer_;
    // Layers [0, released_layers_) faded out longer ago than the kernel
    // reaches back (see ReleaseFinishedLayers); their kernels and their
    // columns of the fast-path arrays are freed. The fast-path arrays then
    // hold wave components [released_components_, end).
    std::size_t released_layers_ = 0;
    Eigen::Index released_components_ = 0;

    /// Extend the fast-path arrays and kernels for components the wave gained.
    void AddNewWaveComponents();
    /// Free the data of leading layers that have weight 0 over the whole
    /// kernel window at `time` and at every later time.
    void ReleaseFinishedLayers(double time);
    void ComputeLayered(const SystemState& state, double time, BodyForces& inout_forces);
};

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_FORCE_COMPONENTS_EXCITATION_IRF_COMPONENT_H
