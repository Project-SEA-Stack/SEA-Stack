/*********************************************************************
 * @file  excitation_phase_convention.h
 * @brief Test whether BEM excitation phases use the exp(+i*omega*t) convention.
 *
 * SEA-Stack reconstructs the excitation force as
 *     F(t) = Re{ X(omega, beta) a exp(i (omega t - phi)) }
 * for the wave eta = a cos(k (x cos(beta) + y sin(beta)) - omega t + phi),
 * which is the BEMIO / WAMIT convention. Capytaine uses exp(-i*omega*t), so a
 * file written from Capytaine output without the complex conjugate stores
 * conj(X). Its magnitudes are right and every phase has the wrong sign, which
 * forces the bodies as if the waves travelled the opposite way.
 *
 * The test uses a property that holds for any hull in long waves: the
 * horizontal excitation force along the wave direction is in phase with the
 * water particle acceleration at the body. In exp(+i*omega*t) its phase is
 *     +pi/2 - k (x_b cos(beta) + y_b sin(beta)),
 * and a conjugated file shows the negative of that. Both hypotheses are scored
 * over the long-wave frequencies and all headings, weighted by force magnitude.
 *********************************************************************/

#ifndef SEASTACK_HYDRO_EXCITATION_PHASE_CONVENTION_H
#define SEASTACK_HYDRO_EXCITATION_PHASE_CONVENTION_H

#include <seastack/hydro/hydro_data.h>

#include <Eigen/Dense>
#include <unsupported/Eigen/CXX11/Tensor>

#include <string>
#include <vector>

namespace seastack::hydro {

enum class ExcitationPhaseVerdict {
    kConsistent,   ///< Phases match exp(+i*omega*t)
    kConjugated,   ///< Phases match exp(-i*omega*t): the file is conjugated
    kInconclusive  ///< Neither convention fits (or no usable data)
};

struct ExcitationPhaseAssessment {
    ExcitationPhaseVerdict verdict = ExcitationPhaseVerdict::kInconclusive;
    /// Magnitude-weighted mean of cos(phase error) under exp(+i*omega*t), in [-1, 1].
    double score_expected = 0.0;
    /// The same under exp(-i*omega*t).
    double score_conjugated = 0.0;
    /// Frequency-heading samples used.
    int samples = 0;
};

/**
 * @brief Assess one body's excitation phases.
 *
 * @param magnitude       Excitation magnitude, 6 x Ndir x Nfreq (any consistent unit)
 * @param phase           Excitation phase [rad], 6 x Ndir x Nfreq
 * @param frequencies     Wave frequencies [rad/s], length Nfreq
 * @param wave_directions Headings [rad], direction of travel from +x, length Ndir
 * @param body_xy         Body position in the BEM frame [m] (phase reference at the origin)
 * @param length_scale    Body length scale [m]; frequencies with k * length_scale
 *                        <= 0.6 count as long waves (cube root of the displaced
 *                        volume is used for HydroData)
 * @param water_depth     Water depth [m]; non-finite or <= 0 means deep water
 * @param gravity         Gravitational acceleration [m/s^2]
 */
ExcitationPhaseAssessment AssessExcitationPhaseConvention(const Eigen::Tensor<double, 3>& magnitude,
                                                          const Eigen::Tensor<double, 3>& phase,
                                                          const Eigen::VectorXd& frequencies,
                                                          const Eigen::VectorXd& wave_directions,
                                                          const Eigen::Vector2d& body_xy,
                                                          double length_scale,
                                                          double water_depth,
                                                          double gravity);

/// Assess every body of a BEM dataset. One entry per body, in file order.
std::vector<ExcitationPhaseAssessment> AssessExcitationPhaseConvention(const HydroData& data);

/// True when at least one body is conjugated and none is consistent.
bool ExcitationPhasesLookConjugated(const std::vector<ExcitationPhaseAssessment>& assessments);

/// One line per body: name, verdict and the two scores. For log and error text.
std::string DescribeExcitationPhaseAssessment(const HydroData& data,
                                              const std::vector<ExcitationPhaseAssessment>& assessments);

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_EXCITATION_PHASE_CONVENTION_H
