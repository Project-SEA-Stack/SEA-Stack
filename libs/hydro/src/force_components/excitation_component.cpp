/*********************************************************************
 * @file  excitation_component.cpp
 * @brief Implementation of wave excitation force component.
 *********************************************************************/

#include <seastack/hydro/force_components/excitation_component.h>
#include <seastack/core/types.h>
#include <seastack/hydro/heading_frame.h>

#include <cmath>
#include <map>
#include <stdexcept>
#include <string>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace seastack::hydro {

ExcitationComponent::ExcitationComponent(
    WaveComponentData wave_data,
    std::vector<Eigen::MatrixXd> excitation_re,
    std::vector<Eigen::MatrixXd> excitation_im,
    int num_bodies,
    double ramp_duration,
    std::shared_ptr<const AmplitudeEnvelope> envelope,
    std::shared_ptr<const WaveBase> wave,
    TransferFunction transfer,
    RampShape ramp_shape)
    : wave_data_(std::move(wave_data)),
      excitation_re_(std::move(excitation_re)),
      excitation_im_(std::move(excitation_im)),
      num_bodies_(num_bodies),
      ramp_duration_(ramp_duration),
      ramp_shape_(ramp_shape),
      envelope_(std::move(envelope)),
      wave_(std::move(wave)),
      transfer_(std::move(transfer)) {
    if (num_bodies_ <= 0) {
        throw std::invalid_argument(
            "ExcitationComponent: num_bodies must be > 0 (got " + std::to_string(num_bodies_) + ")");
    }
    if (static_cast<int>(excitation_re_.size()) != num_bodies_) {
        throw std::invalid_argument(
            "ExcitationComponent: excitation_re size mismatch");
    }
    BuildFrequencySums();
}

void ExcitationComponent::BuildFrequencySums() {
    has_frequency_sums_ = false;
    const Eigen::Index n_comp = wave_data_.amplitudes.size();
    if (n_comp == 0 || wave_data_.omegas.size() != n_comp || wave_data_.phases.size() != n_comp ||
        static_cast<int>(excitation_im_.size()) != num_bodies_) {
        return;
    }
    for (int b = 0; b < num_bodies_; ++b) {
        if (excitation_re_[b].rows() != kDofPerBody || excitation_re_[b].cols() != n_comp ||
            excitation_im_[b].rows() != kDofPerBody || excitation_im_[b].cols() != n_comp) {
            return;
        }
    }

    // Components with exactly the same frequency share one group, numbered in
    // order of first appearance.
    std::map<double, Eigen::Index> group_of_omega;
    std::vector<Eigen::Index> group(static_cast<std::size_t>(n_comp));
    for (Eigen::Index i = 0; i < n_comp; ++i) {
        const auto next_group = static_cast<Eigen::Index>(group_of_omega.size());
        group[static_cast<std::size_t>(i)] = group_of_omega.try_emplace(wave_data_.omegas[i], next_group).first->second;
    }
    const auto n_groups = static_cast<Eigen::Index>(group_of_omega.size());
    distinct_omegas_.resize(n_groups);
    for (const auto& [omega, m] : group_of_omega) {
        distinct_omegas_[m] = omega;
    }

    frequency_cos_.assign(static_cast<std::size_t>(num_bodies_), Eigen::MatrixXd::Zero(kDofPerBody, n_groups));
    frequency_sin_.assign(static_cast<std::size_t>(num_bodies_), Eigen::MatrixXd::Zero(kDofPerBody, n_groups));
    for (Eigen::Index i = 0; i < n_comp; ++i) {
        const Eigen::Index m = group[static_cast<std::size_t>(i)];
        const double a_cos_phi = wave_data_.amplitudes[i] * std::cos(wave_data_.phases[i]);
        const double a_sin_phi = wave_data_.amplitudes[i] * std::sin(wave_data_.phases[i]);
        for (int b = 0; b < num_bodies_; ++b) {
            frequency_cos_[b].col(m) += excitation_re_[b].col(i) * a_cos_phi - excitation_im_[b].col(i) * a_sin_phi;
            frequency_sin_[b].col(m) += excitation_re_[b].col(i) * a_sin_phi + excitation_im_[b].col(i) * a_cos_phi;
        }
    }
    has_frequency_sums_ = true;
}

void ExcitationComponent::ComputeFromFrequencySums(const SystemState& state, double time, BodyForces& inout_forces) {
    omega_t_ = distinct_omegas_ * time;
    cos_omega_t_ = omega_t_.cos().matrix();
    sin_omega_t_ = omega_t_.sin().matrix();

    // The ramp and the wave-height envelope scale the excitation only.
    double ramp = RampFactor(ramp_shape_, time, ramp_duration_);
    if (envelope_ && envelope_->HasChanges()) {
        ramp *= envelope_->Value(time);
    }

    for (int b = 0; b < num_bodies_; ++b) {
        const Eigen::Matrix<double, kDofPerBody, 1> f_heading =
            (frequency_cos_[b] * cos_omega_t_ + frequency_sin_[b] * sin_omega_t_) * ramp;
        const Eigen::Matrix3d heading_to_world = HeadingToWorld(state.bodies[b]);
        inout_forces[b].force  += heading_to_world * f_heading.head<3>();
        inout_forces[b].moment += heading_to_world * f_heading.tail<3>();
    }
}

void ExcitationComponent::Compute(const SystemState& state,
                                  double time,
                                  BodyForces& inout_forces) {
    if (static_cast<int>(inout_forces.size()) != num_bodies_) {
        throw std::runtime_error(
            "ExcitationComponent::Compute: inout_forces.size() mismatch (expected " +
            std::to_string(num_bodies_) + ", got " + std::to_string(inout_forces.size()) + ")");
    }

    if (static_cast<int>(state.bodies.size()) != num_bodies_) {
        throw std::runtime_error(
            "ExcitationComponent::Compute: state.bodies.size() mismatch (expected " +
            std::to_string(num_bodies_) + ", got " + std::to_string(state.bodies.size()) + ")");
    }

    ComputeFromTFData(state, time, inout_forces);
}

void ExcitationComponent::AddNewWaveComponents() {
    const auto* comps = wave_->GetWaveComponents();
    const Eigen::Index n_old = wave_data_.amplitudes.size();
    const Eigen::Index n_new = comps ? static_cast<Eigen::Index>(comps->size()) : 0;
    if (n_new <= n_old) return;
    if (!transfer_) {
        throw std::logic_error("ExcitationComponent: the wave changed period or direction, but no excitation "
                               "transfer function was given for the new components");
    }
    const std::vector<WaveComponent> added(comps->begin() + n_old, comps->end());
    const ExcitationTFData tf = transfer_(added);
    if (static_cast<int>(tf.re.size()) != num_bodies_ || static_cast<int>(tf.im.size()) != num_bodies_) {
        throw std::runtime_error("ExcitationComponent: transfer function returned the wrong number of bodies");
    }
    wave_data_.amplitudes.conservativeResize(n_new);
    wave_data_.omegas.conservativeResize(n_new);
    wave_data_.phases.conservativeResize(n_new);
    for (Eigen::Index i = n_old; i < n_new; ++i) {
        const auto& c = (*comps)[static_cast<std::size_t>(i)];
        wave_data_.amplitudes[i] = c.amplitude;
        wave_data_.omegas[i] = c.omega;
        wave_data_.phases[i] = c.phase;
    }
    for (int b = 0; b < num_bodies_; ++b) {
        excitation_re_[b].conservativeResize(Eigen::NoChange, n_new);
        excitation_im_[b].conservativeResize(Eigen::NoChange, n_new);
        excitation_re_[b].rightCols(n_new - n_old) = tf.re[b];
        excitation_im_[b].rightCols(n_new - n_old) = tf.im[b];
    }
}

void ExcitationComponent::ComputeFromTFData(const SystemState& state, double time,
                                            BodyForces& inout_forces) {
    // Live period or direction change: the wave holds several weighted sets.
    const bool layered = wave_ && !wave_->GetWaveLayers().empty();
    if (has_frequency_sums_ && !layered) {
        ComputeFromFrequencySums(state, time, inout_forces);
        return;
    }
    if (layered) {
        // The component set changes from here on; the frequency sums no longer match it.
        has_frequency_sums_ = false;
        AddNewWaveComponents();
    }
    const Eigen::Index n_comp = wave_data_.amplitudes.size();
    if (n_comp == 0) return;

    const Eigen::ArrayXd theta =
        wave_data_.phases.head(n_comp).array() -
        wave_data_.omegas.head(n_comp).array() * time;
    const Eigen::ArrayXd cos_theta = theta.cos();
    const Eigen::ArrayXd sin_theta = theta.sin();

    Eigen::ArrayXd weighted_cos =
        wave_data_.amplitudes.head(n_comp).array() * cos_theta;
    Eigen::ArrayXd weighted_sin =
        wave_data_.amplitudes.head(n_comp).array() * sin_theta;
    if (layered) {
        wave_->GetComponentWeights(time, weights_);
        weighted_cos *= weights_.array();
        weighted_sin *= weights_.array();
    }

    // Ramp factor (scales only the excitation contribution, not the
    // entire accumulated force vector which already contains buoyancy, etc.)
    double ramp = RampFactor(ramp_shape_, time, ramp_duration_);
    if (envelope_ && envelope_->HasChanges()) {
        ramp *= envelope_->Value(time);
    }

    for (int b = 0; b < num_bodies_; ++b) {
        const Eigen::VectorXd f_re = excitation_re_[b] * weighted_cos.matrix();
        const Eigen::VectorXd f_im = excitation_im_[b] * weighted_sin.matrix();

        const Eigen::VectorXd f_heading = (f_re - f_im) * ramp;
        const Eigen::Matrix3d heading_to_world = HeadingToWorld(state.bodies[b]);
        inout_forces[b].force  += heading_to_world * f_heading.head<3>();
        inout_forces[b].moment += heading_to_world * f_heading.segment<3>(3);
    }
}

}  // namespace seastack::hydro
