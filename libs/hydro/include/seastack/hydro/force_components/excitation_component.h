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

    /// Append TF data for components the wave gained since the last call.
    void AddNewWaveComponents();

    /// Excitation in each body's heading frame, rotated to world (heading_frame.h).
    /// The BEM heading used for the coefficients is the world wave direction.
    void ComputeFromTFData(const SystemState& state, double time, BodyForces& inout_forces);
};

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_FORCE_COMPONENTS_EXCITATION_COMPONENT_H
