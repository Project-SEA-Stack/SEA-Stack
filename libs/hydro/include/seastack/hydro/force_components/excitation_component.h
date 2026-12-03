/*********************************************************************
 * @file  excitation_component.h
 * @brief Wave excitation force component (frequency-domain).
 *
 * Computes excitation forces via frequency-domain superposition of the
 * excitation transfer function H(omega, beta) from H5 data and the
 * wave component amplitudes/phases/frequencies.
 *
 * This component owns the interpolated excitation transfer function data,
 * separating excitation force responsibility from the wave kinematic model.
 *
 * Evaluation. With Re_i and Im_i the columns of the transfer function data
 * and theta_i = phi_i - omega_i t, the force in a body's heading frame is
 *
 *   F(t) = sum_i A_i [ Re_i cos(theta_i) - Im_i sin(theta_i) ]        (1)
 *
 * Components with the same frequency are added together once, when the
 * component is built. Using
 *
 *   cos(theta_i) = cos(phi_i) cos(omega_i t) + sin(phi_i) sin(omega_i t)
 *   sin(theta_i) = sin(phi_i) cos(omega_i t) - cos(phi_i) sin(omega_i t)
 *
 * (1) becomes a sum over the distinct frequencies omega_m:
 *
 *   F(t) = sum_m [ P_m cos(omega_m t) + Q_m sin(omega_m t) ]          (2)
 *   P_m = sum_{i: omega_i = omega_m} A_i [ Re_i cos(phi_i) - Im_i sin(phi_i) ]
 *   Q_m = sum_{i: omega_i = omega_m} A_i [ Re_i sin(phi_i) + Im_i cos(phi_i) ]
 *
 * (2) is (1) with its terms in another order. A sea with directional
 * spreading has n_omega x n_theta components but only n_omega frequencies,
 * so (2) needs n_theta times fewer cosines and sines per time step.
 *
 * (1) is evaluated term by term during and after a live change of wave
 * period or direction, when each component has its own time-varying weight.
 *********************************************************************/

#ifndef SEASTACK_HYDRO_FORCE_COMPONENTS_EXCITATION_COMPONENT_H
#define SEASTACK_HYDRO_FORCE_COMPONENTS_EXCITATION_COMPONENT_H

#include <seastack/core/force_component.h>
#include <seastack/core/system_state.h>
#include <seastack/hydro/excitation_transfer.h>
#include <seastack/hydro/waves/amplitude_envelope.h>
#include <seastack/hydro/waves/ramp.h>
#include <seastack/hydro/waves/wave_base.h>

#include <Eigen/Dense>
#include <functional>
#include <memory>
#include <vector>

namespace seastack::hydro {

/**
 * @brief Wave excitation force component (frequency-domain superposition).
 *
 * Owns interpolated excitation transfer function data and wave component
 * parameters. Computes forces as:
 *   F(t) = sum_i Re[H(omega_i, beta_i)* * A_i * exp(i*(phi_i - omega_i*t))]
 */
class ExcitationComponent : public IHydroForceComponent {
  public:
    /// Wave component data needed for force computation.
    struct WaveComponentData {
        Eigen::VectorXd amplitudes;   ///< A_i [m]
        Eigen::VectorXd omegas;       ///< omega_i [rad/s]
        Eigen::VectorXd phases;       ///< phi_i [rad]
    };

    /**
     * @brief Construct with excitation TF data from InterpolateExcitationTransfer.
     *
     * @param wave_data Wave component parameters (amplitudes, frequencies, phases)
     * @param excitation_re Per-body Re(H*) matrices, shape (6 x n_components)
     * @param excitation_im Per-body Im(H*) matrices, shape (6 x n_components)
     * @param num_bodies Number of bodies
     * @param ramp_duration Ramp duration [s], 0 = no ramp
     * @param envelope Runtime amplitude envelope e(t) of the wave (multiplies
     *                 the ramp); null = 1
     * @param wave     The wave the components came from, for live period and
     *                 direction changes (WaveBase::GetWaveLayers); null = none
     * @param transfer Interpolates the excitation TF for components added by
     *                 such a change; needed when `wave` is set
     * @param ramp_shape Ramp shape (see ramp.h); cosine unless set explicitly
     */
    using TransferFunction = std::function<ExcitationTFData(const std::vector<WaveComponent>&)>;
    ExcitationComponent(WaveComponentData wave_data,
                        std::vector<Eigen::MatrixXd> excitation_re,
                        std::vector<Eigen::MatrixXd> excitation_im,
                        int num_bodies,
                        double ramp_duration = 0.0,
                        std::shared_ptr<const AmplitudeEnvelope> envelope = nullptr,
                        std::shared_ptr<const WaveBase> wave = nullptr,
                        TransferFunction transfer = nullptr,
                        RampShape ramp_shape = RampShape::kCosine);

    HydroComponentType Type() const override { return HydroComponentType::kExcitation; }

    void Compute(const SystemState& state,
                 double time,
                 BodyForces& inout_forces) override;

  private:
    WaveComponentData wave_data_;
    std::vector<Eigen::MatrixXd> excitation_re_;
    std::vector<Eigen::MatrixXd> excitation_im_;
    int num_bodies_;
    double ramp_duration_ = 0.0;
    RampShape ramp_shape_ = RampShape::kCosine;
    std::shared_ptr<const AmplitudeEnvelope> envelope_;
    std::shared_ptr<const WaveBase> wave_;
    TransferFunction transfer_;
    Eigen::VectorXd weights_;  ///< Layer weight of each component [-] (work buffer)

    // Sum over distinct frequencies, (2) of the file comment. Per body:
    // frequency_cos_[b] holds P_m and frequency_sin_[b] holds Q_m as columns
    // (6 x M) [N or N m].
    bool has_frequency_sums_ = false;
    Eigen::ArrayXd distinct_omegas_;  ///< omega_m [rad/s]
    std::vector<Eigen::MatrixXd> frequency_cos_;
    std::vector<Eigen::MatrixXd> frequency_sin_;
    Eigen::ArrayXd omega_t_;                     ///< omega_m t [rad] (work buffer)
    Eigen::VectorXd cos_omega_t_, sin_omega_t_;  ///< work buffers

    /// Group the components by frequency and compute P_m and Q_m.
    void BuildFrequencySums();
    /// Add the excitation at `time` from (2).
    void ComputeFromFrequencySums(const SystemState& state, double time, BodyForces& inout_forces);

    /// Append TF data for components the wave gained since the last call.
    void AddNewWaveComponents();

    /// Excitation in each body's heading frame, rotated to world (heading_frame.h).
    /// The BEM heading used for the coefficients is the world wave direction.
    void ComputeFromTFData(const SystemState& state, double time, BodyForces& inout_forces);
};

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_FORCE_COMPONENTS_EXCITATION_COMPONENT_H
