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
 *
 * Evaluation. With trapezoid weights w_j on the lag grid tau_j and the
 * start-up ramp r, the force in one degree of freedom is
 *
 *   F(t) = sum_j K(tau_j) w_j r(t - tau_j) eta(t - tau_j)            (1)
 *
 * For a wave made of components, eta(t) = sum_i A_i cos(phi_i - omega_i t).
 * Putting this into (1) and summing over the lags first gives, wherever the
 * ramp is 1,
 *
 *   F(t) = sum_i A_i [ C_i cos(theta_i) - S_i sin(theta_i) ],        (2)
 *   theta_i = phi_i - omega_i t,
 *   C_i = sum_j K(tau_j) w_j cos(omega_i tau_j),
 *   S_i = sum_j K(tau_j) w_j sin(omega_i tau_j).
 *
 * C_i and S_i do not depend on time and are computed once. (2) is the same
 * sum as (1) in a different order, not another excitation model, and costs
 * a few operations per component instead of one per component and lag.
 *
 * Start-up. Until t = T_r + (largest lag) some lags look back into the ramp.
 * At time t the lags fall into three groups (the lag grid increases):
 *
 *   t - tau_j >= T_r      r = 1       fully ramped: the first lags
 *   0 < t - tau_j < T_r   0 < r < 1   ramping
 *   t - tau_j <= 0        r = 0       no contribution: the last lags
 *
 * The fully ramped lags are a sum like (2) over the first lags only. For the
 * ramping lags, r(t - tau) is a sum of a few products of a function of t and
 * a function of tau,
 *
 *   linear ramp:  r = (t / T_r) 1 - (1 / T_r) tau
 *   cosine ramp:  r = 0.5 - 0.5 cos(pi t / T_r) cos(pi tau / T_r)
 *                         - 0.5 sin(pi t / T_r) sin(pi tau / T_r)
 *
 * i.e. r(t - tau) = sum_m h_m(t) g_m(tau), so their contribution is
 *
 *   sum_m h_m(t) sum_i A_i [ C_i,m cos(theta_i) - S_i,m sin(theta_i) ],
 *   C_i,m = sum_{j ramping} K(tau_j) w_j g_m(tau_j) cos(omega_i tau_j)   (S_i,m with sin).
 *
 * Both are sums over a range of lags. They are taken from partial sums
 *
 *   sum_{j < p} K(tau_j) w_j g_m(tau_j) cos(omega_i tau_j)   (and sin)
 *
 * stored once at every B-th lag p (B = 16, or larger for large data). A sum
 * over a range is the difference of two stored partial sums; the fewer than
 * 2 B lags between the ends of a range and the nearest stored p are summed
 * directly, as in (1). The result is (1) in another order. Each step then
 * costs a few operations per component, plus those few lags, in place of one
 * operation per component and lag.
 *
 * A live change of wave height multiplies eta(t - tau_j) by the envelope
 * e(t - tau_j). Where e has one value over all the lags, the result above is
 * multiplied by it. While the change is inside the kernel window, each lag
 * has its own factor and (1) is evaluated directly.
 *
 * (1) is also evaluated directly for waves without components (eta table)
 * and for live period or direction changes.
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

    // Closed form (2) of the file comment, for component waves. Per body:
    // closed_form_cos_[b](dof, i) = C_i and closed_form_sin_[b](dof, i) = S_i
    // of degree of freedom `dof` [N/m], 6 x N_comp.
    bool has_closed_form_ = false;
    std::vector<Eigen::MatrixXd> closed_form_cos_;
    std::vector<Eigen::MatrixXd> closed_form_sin_;
    // Per step: A_i cos(theta_i), A_i sin(theta_i), the force of each body in
    // its heading frame, and the ramped elevation r(t - tau_j) eta(t - tau_j)
    // at the lags that are summed directly.
    Eigen::ArrayXd phase_buffer_;  // theta_i
    Eigen::VectorXd amplitude_cos_buffer_, amplitude_sin_buffer_;
    std::vector<Eigen::Matrix<double, 6, 1>> heading_force_buffer_;
    Eigen::VectorXd ramped_elevation_buffer_;

    // Start-up (see the file comment): partial sums over the first lags,
    // stored at every ramp_block_-th lag. Checkpoint c stands at lag
    // p_c = min(c ramp_block_, number of lags), c = 0 .. ramp_last_checkpoint_.
    // For body b, ramp function m and checkpoint c, the N_comp x 6 matrices
    //   RampCosTable(b, m, c)(i, dof) = sum_{j < p_c} K(dof, tau_j) w_j g_m(tau_j) cos(omega_i tau_j)
    //   RampSinTable(b, m, c)(i, dof) = the same with sin(omega_i tau_j).
    bool has_ramp_tables_ = false;
    Eigen::Index ramp_block_ = 0;
    Eigen::Index ramp_last_checkpoint_ = 0;
    int ramp_terms_ = 0;  ///< Number of functions g_m: 2 (linear ramp) or 3 (cosine ramp)
    std::vector<Eigen::MatrixXd> ramp_cos_tables_;
    std::vector<Eigen::MatrixXd> ramp_sin_tables_;

    /// Compute C_i and S_i. Requires the fast-path tables and an increasing lag grid.
    void BuildClosedForm();
    /// Compute the partial sums for the start-up. Requires the closed form.
    void BuildRampTables();
    /// Position of the table of (body, ramp function, checkpoint) in ramp_cos_tables_ and ramp_sin_tables_.
    std::size_t RampTableIndex(int body, int term, Eigen::Index checkpoint) const;
    /// Add the excitation at `time` from the closed form, multiplied by the
    /// wave-height factor e [-] that holds at every lag. Returns false, adding
    /// nothing, when it cannot be used at this time (a ramp shape without
    /// partial sums, during the start-up).
    bool ComputeClosedForm(const SystemState& state, double time, double wave_height_factor,
                           BodyForces& inout_forces);
    /// Start-up: fill heading_force_buffer_ for lags [0, first_zero), of which
    /// those from first_ramping on are still ramping.
    void ComputeRampWindow(double time, Eigen::Index first_ramping, Eigen::Index first_zero);
    /// Add lags [begin, end) to heading_force_buffer_ by the direct sum (1).
    void AddLagsDirectly(double time, Eigen::Index begin, Eigen::Index end);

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
