/*********************************************************************
 * @file  excitation_irf_component.cpp
 * @brief Excitation force via IRF convolution with elevation history.
 *
 * Implements the Cummins-equation excitation term:
 *   F_exc(t) = integral_0^T_max  K_exc(tau) * eta(t - tau) dtau
 * using trapezoidal quadrature, matching the removed IrregularWaves
 * class for backward compatibility with IRF-calibrated tests.
 *********************************************************************/

#include <seastack/hydro/force_components/excitation_irf_component.h>
#include <seastack/hydro/heading_frame.h>
#include <seastack/hydro/hydro_data.h>
#include <seastack/core/math_constants.h>

#include <seastack/hydro/excitation_transfer.h>
#include <seastack/infra/logging.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace seastack::hydro {

Eigen::MatrixXd SelectKernelForHeading(const std::vector<Eigen::MatrixXd>& kernels_by_heading,
                                       const Eigen::VectorXd& bem_headings,
                                       double direction_rad,
                                       const Eigen::MatrixXd& fallback) {
    const Eigen::Index n_dir = bem_headings.size();
    const auto n_kernels = static_cast<Eigen::Index>(kernels_by_heading.size());
    if ((n_dir > 1 || n_kernels > 1) && n_kernels != n_dir) {
        // The kernel for the sea's heading cannot be identified; using the
        // first one would apply the wrong excitation without a message.
        throw std::runtime_error("Excitation IRF: the H5 file has " + std::to_string(n_kernels) +
                                 " IRF heading(s) but " + std::to_string(n_dir) +
                                 " wave_dir entries. excitation/impulse_response_fun/f must be "
                                 "6 x headings x time with one heading per wave_dir entry; "
                                 "re-export the BEM file");
    }
    if (n_dir <= 1) {
        return fallback;
    }

    // A direction on a BEM heading uses that kernel as stored (no blending).
    constexpr double kOnGridTolRad = 1e-9;
    for (Eigen::Index h = 0; h < n_dir; ++h) {
        double diff = std::fmod(direction_rad - bem_headings[h], kTwoPi);
        if (diff < 0.0) diff += kTwoPi;
        if (std::min(diff, kTwoPi - diff) <= kOnGridTolRad) {
            return kernels_by_heading[h];
        }
    }

    // Same bracket and linear weight as the frequency-domain path (Cartesian).
    const HeadingBracket bracket = FindHeadingBracket(bem_headings, direction_rad);
    const Eigen::MatrixXd& k_lo  = kernels_by_heading[bracket.lo];
    const Eigen::MatrixXd& k_hi  = kernels_by_heading[bracket.hi];
    if (k_lo.rows() != k_hi.rows() || k_lo.cols() != k_hi.cols()) {
        throw std::runtime_error("Excitation IRF: kernels for different headings have different sizes");
    }
    return k_lo + bracket.frac * (k_hi - k_lo);
}

namespace {

Eigen::VectorXd ComputeWidthVector(const Eigen::VectorXd& t) {
    const Eigen::Index n = t.size();
    Eigen::VectorXd w(n);
    if (n == 0) return w;
    if (n == 1) {
        w[0] = 0.0;
        return w;
    }
    w[0] = 0.5 * (t[1] - t[0]);
    for (Eigen::Index i = 1; i < n - 1; ++i) {
        w[i] = 0.5 * (t[i + 1] - t[i - 1]);
    }
    w[n - 1] = 0.5 * (t[n - 1] - t[n - 2]);
    return w;
}

}  // namespace

ExcitationIrfComponent::ExcitationIrfComponent(
    const HydroData& data,
    std::shared_ptr<WaveBase> waves,
    int num_bodies,
    double truncation_time,
    double ramp_duration,
    RampShape ramp_shape)
    : data_(data),
      waves_(std::move(waves)),
      num_bodies_(num_bodies),
      ramp_duration_(ramp_duration),
      ramp_shape_(ramp_shape) {

    if (!waves_) {
        throw std::invalid_argument(
            "ExcitationIrfComponent: waves pointer must not be null");
    }
    if (num_bodies_ <= 0) {
        throw std::invalid_argument(
            "ExcitationIrfComponent: num_bodies must be > 0 (got " +
            std::to_string(num_bodies_) + ")");
    }
    if (static_cast<int>(data_.GetIrregularWaveInfos().size()) < num_bodies_) {
        throw std::invalid_argument(
            "ExcitationIrfComponent: irreg_wave_data has " +
            std::to_string(data_.GetIrregularWaveInfos().size()) +
            " entries but num_bodies is " + std::to_string(num_bodies_) +
            " (possible malformed H5 file)");
    }

    // The convolution uses the elevation at the origin, which carries no
    // direction, so the kernel must be the one for the sea's heading.
    std::optional<double> wave_direction;
    if (const auto* comps = waves_->GetWaveComponents(); comps && !comps->empty()) {
        wave_direction = (*comps)[0].direction;
        for (const auto& c : *comps) {
            if (c.direction != *wave_direction) {
                throw std::invalid_argument(
                    "ExcitationIrfComponent: excitation method 'irf_convolution' needs a "
                    "long-crested sea (one wave direction), but the wave components have "
                    "several directions. Use 'frequency_domain' or 'auto' for directional seas.");
            }
        }
    } else {
        wave_direction = waves_->GetEtaRecordDirection();
    }
    const Eigen::VectorXd& bem_headings = data_.GetSimulationInfo().wave_directions;
    if (wave_direction) {
        WarnIfSingleHeadingMismatch(bem_headings, *wave_direction, "irf_convolution");
    }

    body_irfs_.resize(num_bodies_);
    for (int b = 0; b < num_bodies_; ++b) {
        const auto& irreg = data_.GetIrregularWaveInfos()[b];
        Eigen::VectorXd tvec = irreg.excitation_irf_time;
        Eigen::MatrixXd kmat = irreg.excitation_irf_matrix;  // 6 x Nt, first BEM heading
        if (wave_direction) {
            kmat = SelectKernelForHeading(irreg.excitation_irf_by_heading, bem_headings, *wave_direction, kmat);
        }

        if (truncation_time > 0.0 && tvec.size() > 0) {
            Eigen::Index keep = tvec.size();
            for (Eigen::Index i = 0; i < tvec.size(); ++i) {
                if (tvec[i] > truncation_time) {
                    keep = i;
                    break;
                }
            }
            if (keep < tvec.size()) {
                tvec = tvec.head(keep).eval();
                kmat = kmat.leftCols(keep).eval();
            }
        }
        // One sample has zero trapezoid weight, so the force would be zero.
        if (tvec.size() < 2) {
            throw std::invalid_argument(
                "Excitation IRF: body" + std::to_string(b + 1) + " keeps " + std::to_string(tvec.size()) +
                " lag(s) of hydro_coeffs/excitation/impulse_response_fun/t" +
                (truncation_time > 0.0 ? " at excitation truncation time " + std::to_string(truncation_time) + " s"
                                       : std::string()) +
                "; the convolution needs at least two. Increase the truncation time or check the BEM file");
        }

        // The convolution reuses body1's elevation samples at each retained lag.
        if (b > 0) {
            const auto& first = body_irfs_.front().time_vec;
            if (first.size() != tvec.size() || ((first - tvec).array().abs() > 1e-10).any()) {
                throw std::runtime_error("Time grid differs from body1 in body" + std::to_string(b + 1) +
                                         "/hydro_coeffs/excitation/impulse_response_fun/t");
            }
        }
        body_irfs_[b].time_vec  = tvec;
        body_irfs_[b].width_vec = ComputeWidthVector(tvec);
        body_irfs_[b].kernel    = kmat;
    }

    // Initialize eta_at_tau buffer to maximum size needed (max n_steps across all bodies)
    Eigen::Index max_n_steps = 0;
    for (const auto& birf : body_irfs_) {
        if (birf.time_vec.size() > max_n_steps) {
            max_n_steps = birf.time_vec.size();
        }
    }
    eta_at_tau_buffer_.resize(max_n_steps);

    TryBuildFastPath();
    BuildClosedForm();
    BuildRampTables();
}

void ExcitationIrfComponent::TryBuildFastPath() {
    const auto* wave_comps = waves_->GetWaveComponents();
    if (!wave_comps || wave_comps->empty()) return;

    const auto& components = *wave_comps;

    const auto& birf0 = body_irfs_[0];
    const Eigen::Index n_irf = birf0.time_vec.size();
    const Eigen::Index n_comp = static_cast<Eigen::Index>(components.size());

    comp_amplitudes_.resize(n_comp);
    comp_omegas_.resize(n_comp);
    comp_phases_.resize(n_comp);
    for (Eigen::Index i = 0; i < n_comp; ++i) {
        comp_amplitudes_[i] = components[i].amplitude;
        comp_omegas_[i]     = components[i].omega;
        comp_phases_[i]     = components[i].phase;
    }

    // Precompute cos(omega_i * tau_j) and sin(omega_i * tau_j).
    irf_cos_wt_.resize(n_irf, n_comp);
    irf_sin_wt_.resize(n_irf, n_comp);
    for (Eigen::Index j = 0; j < n_irf; ++j) {
        const double tau_j = birf0.time_vec[j];
        for (Eigen::Index i = 0; i < n_comp; ++i) {
            const double arg = comp_omegas_[i] * tau_j;
            irf_cos_wt_(j, i) = std::cos(arg);
            irf_sin_wt_(j, i) = std::sin(arg);
        }
    }

    has_fast_path_ = true;
}

void ExcitationIrfComponent::BuildClosedForm() {
    has_closed_form_ = false;
    if (!has_fast_path_) return;

    // The lags inside the ramp must be the last ones of the grid.
    const Eigen::VectorXd& tau = body_irfs_[0].time_vec;
    for (Eigen::Index j = 1; j < tau.size(); ++j) {
        if (!(tau[j] > tau[j - 1])) return;
    }

    for (const auto& birf : body_irfs_) {
        if (birf.kernel.rows() != kDofPerBody || birf.kernel.cols() != tau.size()) return;
    }

    closed_form_cos_.resize(body_irfs_.size());
    closed_form_sin_.resize(body_irfs_.size());
    for (std::size_t b = 0; b < body_irfs_.size(); ++b) {
        // K(dof, tau_j) w_j, then summed over the lags against cos / sin(omega_i tau_j).
        const Eigen::MatrixXd weighted_kernel = body_irfs_[b].kernel * body_irfs_[b].width_vec.asDiagonal();
        // One matrix-vector product per component. Eigen runs these on one
        // thread; a single matrix-matrix product would be split between the
        // OpenMP threads and round differently for each thread count.
        const Eigen::Index n_comp = irf_cos_wt_.cols();
        closed_form_cos_[b].resize(kDofPerBody, n_comp);
        closed_form_sin_[b].resize(kDofPerBody, n_comp);
        for (Eigen::Index i = 0; i < n_comp; ++i) {
            closed_form_cos_[b].col(i).noalias() = weighted_kernel * irf_cos_wt_.col(i);
            closed_form_sin_[b].col(i).noalias() = weighted_kernel * irf_sin_wt_.col(i);
        }
    }
    has_closed_form_ = true;
}

std::size_t ExcitationIrfComponent::RampTableIndex(int body, int term, Eigen::Index checkpoint) const {
    const std::size_t per_term = static_cast<std::size_t>(ramp_last_checkpoint_) + 1;
    return (static_cast<std::size_t>(body) * static_cast<std::size_t>(ramp_terms_) + static_cast<std::size_t>(term)) *
               per_term + static_cast<std::size_t>(checkpoint);
}

void ExcitationIrfComponent::BuildRampTables() {
    has_ramp_tables_ = false;
    if (!has_closed_form_ || ramp_duration_ <= 0.0) return;

    const Eigen::VectorXd& tau = body_irfs_[0].time_vec;
    const Eigen::Index n_lags = tau.size();
    const Eigen::Index n_comp = irf_cos_wt_.cols();

    // g_m(tau_j), one column per function (see the header).
    Eigen::MatrixXd lag_functions;
    if (ramp_shape_ == RampShape::kLinear) {
        lag_functions.resize(n_lags, 2);
        lag_functions.col(0).setOnes();
        lag_functions.col(1) = tau;
    } else if (ramp_shape_ == RampShape::kCosine) {
        lag_functions.resize(n_lags, 3);
        lag_functions.col(0).setOnes();
        lag_functions.col(1) = (tau.array() * (kPi / ramp_duration_)).cos();
        lag_functions.col(2) = (tau.array() * (kPi / ramp_duration_)).sin();
    } else {
        return;  // a ramp shape without this form: Compute() uses the direct sum during the start-up
    }
    ramp_terms_ = static_cast<int>(lag_functions.cols());

    // Lags between stored partial sums: 16, doubled while the tables would
    // need more than kMaxTableBytes.
    constexpr double kMaxTableBytes = 64.0e6;
    auto last_checkpoint = [n_lags](Eigen::Index block) { return (n_lags + block - 1) / block; };
    auto table_bytes = [&](Eigen::Index block) {
        return 2.0 * num_bodies_ * ramp_terms_ * static_cast<double>(last_checkpoint(block) + 1) * kDofPerBody *
               static_cast<double>(n_comp) * sizeof(double);
    };
    ramp_block_ = 16;
    while (table_bytes(ramp_block_) > kMaxTableBytes && ramp_block_ < n_lags) {
        ramp_block_ *= 2;
    }
    ramp_last_checkpoint_ = last_checkpoint(ramp_block_);

    const std::size_t n_tables = RampTableIndex(num_bodies_, 0, 0);
    ramp_cos_tables_.assign(n_tables, Eigen::MatrixXd::Zero(n_comp, kDofPerBody));
    ramp_sin_tables_.assign(n_tables, Eigen::MatrixXd::Zero(n_comp, kDofPerBody));

    for (int b = 0; b < num_bodies_; ++b) {
        const auto& birf = body_irfs_[b];
        for (int m = 0; m < ramp_terms_; ++m) {
            // K(dof, tau_j) w_j g_m(tau_j), 6 x lags.
            const Eigen::MatrixXd scaled_kernel =
                birf.kernel * (birf.width_vec.array() * lag_functions.col(m).array()).matrix().asDiagonal();
            // One wave component at a time: running sums over the lags, written
            // out at each checkpoint. Plain doubles and one thread, so the
            // tables do not depend on the number of threads.
            for (Eigen::Index i = 0; i < n_comp; ++i) {
                const double* cos_i = irf_cos_wt_.col(i).data();
                const double* sin_i = irf_sin_wt_.col(i).data();
                std::array<double, kDofPerBody> sum_cos{};
                std::array<double, kDofPerBody> sum_sin{};
                for (Eigen::Index c = 1; c <= ramp_last_checkpoint_; ++c) {
                    const Eigen::Index block_end = std::min(c * ramp_block_, n_lags);
                    for (Eigen::Index j = (c - 1) * ramp_block_; j < block_end; ++j) {
                        const double* k = scaled_kernel.col(j).data();
                        for (int dof = 0; dof < kDofPerBody; ++dof) {
                            sum_cos[dof] += k[dof] * cos_i[j];
                            sum_sin[dof] += k[dof] * sin_i[j];
                        }
                    }
                    Eigen::MatrixXd& cos_table = ramp_cos_tables_[RampTableIndex(b, m, c)];
                    Eigen::MatrixXd& sin_table = ramp_sin_tables_[RampTableIndex(b, m, c)];
                    for (int dof = 0; dof < kDofPerBody; ++dof) {
                        cos_table(i, dof) = sum_cos[dof];
                        sin_table(i, dof) = sum_sin[dof];
                    }
                }
            }
        }
    }
    heading_force_buffer_.resize(static_cast<std::size_t>(num_bodies_));
    ramped_elevation_buffer_.resize(n_lags);
    has_ramp_tables_ = true;
}

void ExcitationIrfComponent::AddLagsDirectly(double time, Eigen::Index begin, Eigen::Index end) {
    const Eigen::Index count = end - begin;
    if (count <= 0) return;
    const Eigen::VectorXd& tau = body_irfs_[0].time_vec;

    // r(t - tau_j) eta(t - tau_j) at these lags, as in ComputeFastPath().
    auto ramped_elevation = ramped_elevation_buffer_.head(count);
    ramped_elevation.noalias() = irf_cos_wt_.middleRows(begin, count) * amplitude_cos_buffer_;
    ramped_elevation.noalias() -= irf_sin_wt_.middleRows(begin, count) * amplitude_sin_buffer_;
    for (Eigen::Index s = 0; s < count; ++s) {
        ramped_elevation[s] *= RampFactor(time - tau[begin + s]);
    }
    for (int b = 0; b < num_bodies_; ++b) {
        const auto& birf = body_irfs_[b];
        Eigen::Matrix<double, kDofPerBody, 1>& f_heading = heading_force_buffer_[static_cast<std::size_t>(b)];
        for (Eigen::Index s = 0; s < count; ++s) {
            const Eigen::Index lag = begin + s;
            f_heading += birf.kernel.col(lag) * (birf.width_vec[lag] * ramped_elevation[s]);
        }
    }
}

void ExcitationIrfComponent::ComputeRampWindow(double time, Eigen::Index first_ramping, Eigen::Index first_zero) {
    const Eigen::Index n_lags = body_irfs_[0].time_vec.size();
    auto lag_of = [this, n_lags](Eigen::Index checkpoint) { return std::min(checkpoint * ramp_block_, n_lags); };

    // Checkpoints around the two ends of the ramping lags [first_ramping, first_zero):
    //   full   the last one at or before first_ramping: every lag before it is fully ramped
    //   begin  the first one at or after first_ramping
    //   end    the last one at or before first_zero
    const Eigen::Index full = first_ramping / ramp_block_;
    const Eigen::Index begin = std::min((first_ramping + ramp_block_ - 1) / ramp_block_, ramp_last_checkpoint_);
    const Eigen::Index end = (first_zero == n_lags) ? ramp_last_checkpoint_ : first_zero / ramp_block_;
    const bool has_table_range = begin < end;  // ramping lags [lag_of(begin), lag_of(end)) come from the tables

    // r(t - tau) = sum_m h_m(t) g_m(tau) for the ramping lags (see the header).
    std::array<double, 3> h{};
    if (ramp_shape_ == RampShape::kLinear) {
        h[0] = time / ramp_duration_;
        h[1] = -1.0 / ramp_duration_;
    } else {
        const double angle = kPi * time / ramp_duration_;
        h[0] = 0.5;
        h[1] = -0.5 * std::cos(angle);
        h[2] = -0.5 * std::sin(angle);
    }

    // sum_i A_i [ (partial sum with cos)_i cos(theta_i) - (partial sum with sin)_i sin(theta_i) ] for one table.
    auto table_force = [this](int body, int term, Eigen::Index checkpoint) -> Eigen::Matrix<double, kDofPerBody, 1> {
        const std::size_t index = RampTableIndex(body, term, checkpoint);
        return ramp_cos_tables_[index].transpose() * amplitude_cos_buffer_ -
               ramp_sin_tables_[index].transpose() * amplitude_sin_buffer_;
    };

    for (int b = 0; b < num_bodies_; ++b) {
        Eigen::Matrix<double, kDofPerBody, 1> f_heading = table_force(b, 0, full);  // fully ramped lags before `full`
        if (has_table_range) {
            for (int m = 0; m < ramp_terms_; ++m) {
                f_heading += h[static_cast<std::size_t>(m)] * (table_force(b, m, end) - table_force(b, m, begin));
            }
        }
        heading_force_buffer_[static_cast<std::size_t>(b)] = f_heading;
    }

    // The lags between the checkpoints and the ends of the ranges.
    if (has_table_range) {
        AddLagsDirectly(time, lag_of(full), lag_of(begin));
        AddLagsDirectly(time, lag_of(end), first_zero);
    } else {
        AddLagsDirectly(time, lag_of(full), first_zero);
    }
}

bool ExcitationIrfComponent::ComputeClosedForm(const SystemState& state, double time, double wave_height_factor,
                                               BodyForces& inout_forces) {
    const Eigen::VectorXd& tau = body_irfs_[0].time_vec;
    const Eigen::Index n_lags = tau.size();

    // Lags by the value of the ramp at their sample time t - tau_j. The lag
    // grid increases, so:
    //   j < first_ramping                 t - tau_j >= T_r, r = 1
    //   first_ramping <= j < first_zero   0 < r < 1
    //   j >= first_zero                   t - tau_j <= 0, r = 0
    Eigen::Index first_ramping = n_lags;
    Eigen::Index first_zero = n_lags;
    if (ramp_duration_ > 0.0) {
        const double* begin = tau.data();
        first_ramping = std::upper_bound(begin, begin + n_lags, time - ramp_duration_) - begin;
        first_zero = std::lower_bound(begin, begin + n_lags, time) - begin;
    }
    const bool ramp_over = first_ramping == n_lags;
    if (!ramp_over && !has_ramp_tables_) {
        return false;
    }

    // A_i cos(theta_i) and A_i sin(theta_i), theta_i = phi_i - omega_i t.
    phase_buffer_ = comp_phases_.array() - comp_omegas_.array() * time;
    amplitude_cos_buffer_ = (comp_amplitudes_.array() * phase_buffer_.cos()).matrix();
    amplitude_sin_buffer_ = (comp_amplitudes_.array() * phase_buffer_.sin()).matrix();

    if (!ramp_over) {
        ComputeRampWindow(time, first_ramping, first_zero);
    }

    // Excitation in each body's heading frame, rotated to world (heading_frame.h).
    for (int b = 0; b < num_bodies_; ++b) {
        Eigen::Matrix<double, kDofPerBody, 1> f_heading;
        if (ramp_over) {
            f_heading = closed_form_cos_[b] * amplitude_cos_buffer_ - closed_form_sin_[b] * amplitude_sin_buffer_;
        } else {
            f_heading = heading_force_buffer_[static_cast<std::size_t>(b)];
        }
        f_heading *= wave_height_factor;
        const Eigen::Matrix3d heading_to_world = HeadingToWorld(state.bodies[b]);
        inout_forces[b].force  += heading_to_world * f_heading.head<3>();
        inout_forces[b].moment += heading_to_world * f_heading.tail<3>();
    }
    return true;
}

void ExcitationIrfComponent::ComputeFastPath(
    double time, Eigen::VectorXd& eta_at_tau) const {
    // theta_i = phi_i - omega_i * t
    const Eigen::ArrayXd theta = comp_phases_.array() - comp_omegas_.array() * time;
    const Eigen::VectorXd a_cos = (comp_amplitudes_.array() * theta.cos()).matrix();
    const Eigen::VectorXd a_sin = (comp_amplitudes_.array() * theta.sin()).matrix();

    // eta[j] = sum_i A_i*cos(phi_i - omega_i*t)*cos(omega_i*tau_j)
    //        - sum_i A_i*sin(phi_i - omega_i*t)*sin(omega_i*tau_j)
    eta_at_tau = irf_cos_wt_ * a_cos - irf_sin_wt_ * a_sin;

    if (ramp_duration_ > 0.0) {
        const auto& birf0 = body_irfs_[0];
        for (Eigen::Index s = 0; s < eta_at_tau.size(); ++s) {
            eta_at_tau[s] *= RampFactor(time - birf0.time_vec[s]);
        }
    }
}

void ExcitationIrfComponent::ComputeSlowPath(
    double time, Eigen::VectorXd& eta_at_tau) const {
    const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    const auto& birf0 = body_irfs_[0];
    for (Eigen::Index s = 0; s < eta_at_tau.size(); ++s) {
        const double t_eval = time - birf0.time_vec[s];
        double eta = waves_->GetElevation(origin, t_eval);
        if (ramp_duration_ > 0.0) {
            eta *= RampFactor(t_eval);
        }
        eta_at_tau[s] = eta;
    }
}

void ExcitationIrfComponent::Compute(
    const SystemState& state,
    double time,
    BodyForces& inout_forces) {

    if (static_cast<int>(inout_forces.size()) != num_bodies_ ||
        static_cast<int>(state.bodies.size()) != num_bodies_) {
        throw std::runtime_error(
            "ExcitationIrfComponent::Compute: inout_forces or state.bodies size mismatch");
    }

    const auto& birf0 = body_irfs_[0];
    const Eigen::Index n_steps = birf0.time_vec.size();
    if (n_steps == 0) return;

    if (!waves_->GetWaveLayers().empty()) {
        ComputeLayered(state, time, inout_forces);
        return;
    }

    // Component wave: the lag sum is known in closed form (see the header)
    // when the wave-height envelope has one value over the kernel window,
    // i.e. at the times t - tau_j of all lags. While a change of wave height
    // is inside the window, each lag has its own factor and the direct sum
    // below is used.
    if (has_closed_form_) {
        double wave_height_factor = 1.0;
        const double window_begin = time - birf0.time_vec[n_steps - 1];
        const double window_end = time - birf0.time_vec[0];
        if (waves_->GetAmplitudeEnvelope()->IsConstantOver(window_begin, window_end, wave_height_factor) &&
            ComputeClosedForm(state, time, wave_height_factor, inout_forces)) {
            return;
        }
    }

    // Use member buffer instead of allocating every timestep
    // Resize to exact size needed (buffer is pre-allocated to max size, so this is cheap)
    eta_at_tau_buffer_.resize(n_steps);
    Eigen::VectorXd& eta_at_tau = eta_at_tau_buffer_;
    
    if (has_fast_path_) {
        ComputeFastPath(time, eta_at_tau);
    } else {
        ComputeSlowPath(time, eta_at_tau);
    }
    // Live wave-height changes: each past sample carries the envelope of its time.
    const AmplitudeEnvelope& envelope = *waves_->GetAmplitudeEnvelope();
    if (envelope.HasChanges()) {
        for (Eigen::Index s = 0; s < n_steps; ++s) {
            eta_at_tau[s] *= envelope.Value(time - birf0.time_vec[s]);
        }
    }

    // Excitation in each body's heading frame, rotated to world (heading_frame.h).
    for (int b = 0; b < num_bodies_; ++b) {
        const auto& birf = body_irfs_[b];

        Eigen::Matrix<double, kDofPerBody, 1> f_heading;
        for (int dof = 0; dof < kDofPerBody; ++dof) {
            double force_dof = 0.0;
            for (Eigen::Index s = 0; s < n_steps; ++s) {
                const double w = birf.width_vec[s];
                if (w == 0.0) continue;
                force_dof += birf.kernel(dof, s) * eta_at_tau[s] * w;
            }
            f_heading[dof] = force_dof;
        }
        const Eigen::Matrix3d heading_to_world = HeadingToWorld(state.bodies[b]);
        inout_forces[b].force  += heading_to_world * f_heading.head<3>();
        inout_forces[b].moment += heading_to_world * f_heading.tail<3>();
    }
}

void ExcitationIrfComponent::AddNewWaveComponents() {
    const auto& layers = waves_->GetWaveLayers();
    const auto* comps = waves_->GetWaveComponents();
    if (!has_fast_path_ || !comps) {
        throw std::logic_error("ExcitationIrfComponent: live period or direction changes need a wave defined "
                               "by components");
    }
    // Indices below are wave component indices; the arrays start at released_components_.
    const Eigen::Index n_old = released_components_ + comp_amplitudes_.size();
    const Eigen::Index n_new = static_cast<Eigen::Index>(comps->size());
    if (n_new > n_old) {
        const auto& birf0 = body_irfs_[0];
        const Eigen::Index n_irf = birf0.time_vec.size();
        const Eigen::Index n_kept = n_new - released_components_;
        comp_amplitudes_.conservativeResize(n_kept);
        comp_omegas_.conservativeResize(n_kept);
        comp_phases_.conservativeResize(n_kept);
        irf_cos_wt_.conservativeResize(Eigen::NoChange, n_kept);
        irf_sin_wt_.conservativeResize(Eigen::NoChange, n_kept);
        for (Eigen::Index i = n_old; i < n_new; ++i) {
            const auto& c = (*comps)[static_cast<std::size_t>(i)];
            const Eigen::Index col = i - released_components_;
            comp_amplitudes_[col] = c.amplitude;
            comp_omegas_[col] = c.omega;
            comp_phases_[col] = c.phase;
            for (Eigen::Index j = 0; j < n_irf; ++j) {
                const double arg = c.omega * birf0.time_vec[j];
                irf_cos_wt_(j, col) = std::cos(arg);
                irf_sin_wt_(j, col) = std::sin(arg);
            }
        }
    }
    // Kernels for layers 1, 2, ...: each layer is long-crested.
    const Eigen::VectorXd& bem_headings = data_.GetSimulationInfo().wave_directions;
    while (layer_kernels_.size() + 1 < layers.size()) {
        const WaveLayer& layer = layers[layer_kernels_.size() + 1];
        const double direction = (*comps)[layer.begin].direction;
        std::vector<Eigen::MatrixXd> kernels(static_cast<std::size_t>(num_bodies_));
        for (int b = 0; b < num_bodies_; ++b) {
            const auto& irreg = data_.GetIrregularWaveInfos()[b];
            const Eigen::MatrixXd k =
                SelectKernelForHeading(irreg.excitation_irf_by_heading, bem_headings, direction,
                                       irreg.excitation_irf_matrix);
            kernels[static_cast<std::size_t>(b)] = k.leftCols(body_irfs_[b].kernel.cols());
        }
        layer_kernels_.push_back(std::move(kernels));
    }
}

void ExcitationIrfComponent::ReleaseFinishedLayers(double time) {
    const auto& layers = waves_->GetWaveLayers();
    double kernel_span = 0.0;  // longest lag tau [s]
    for (const auto& birf : body_irfs_) {
        if (birf.time_vec.size() > 0) kernel_span = std::max(kernel_span, birf.time_vec.maxCoeff());
    }
    // A layer whose weight reached 0 at EndTime() is out of reach once
    // time - kernel_span >= EndTime(). The margin [s] covers later force
    // evaluations at slightly earlier times (integrator stages, a repeated
    // step); it assumes time steps well below 1 s.
    constexpr double margin = 1.0;
    std::size_t release = released_layers_;
    while (release + 1 < layers.size()) {  // the newest layer is never released
        const AmplitudeEnvelope& w = layers[release].weight;
        if (w.Target() != 0.0 || w.EndTime() > time - kernel_span - margin) break;
        ++release;
    }
    if (release == released_layers_) return;

    const Eigen::Index drop = static_cast<Eigen::Index>(layers[release].begin) - released_components_;
    const Eigen::Index keep = comp_amplitudes_.size() - drop;
    comp_amplitudes_ = comp_amplitudes_.tail(keep).eval();
    comp_omegas_ = comp_omegas_.tail(keep).eval();
    comp_phases_ = comp_phases_.tail(keep).eval();
    irf_cos_wt_ = irf_cos_wt_.rightCols(keep).eval();
    irf_sin_wt_ = irf_sin_wt_.rightCols(keep).eval();
    for (std::size_t l = std::max<std::size_t>(released_layers_, 1); l < release; ++l) {
        layer_kernels_[l - 1].clear();
        layer_kernels_[l - 1].shrink_to_fit();
    }
    released_layers_ = release;
    released_components_ += drop;
}

void ExcitationIrfComponent::ComputeLayered(const SystemState& state, double time, BodyForces& inout_forces) {
    // The component tables change from here on; the closed-form coefficients no longer match them.
    has_closed_form_ = false;
    AddNewWaveComponents();
    ReleaseFinishedLayers(time);
    const auto& layers = waves_->GetWaveLayers();
    const auto& birf0 = body_irfs_[0];
    const Eigen::Index n_steps = birf0.time_vec.size();

    const Eigen::ArrayXd theta = comp_phases_.array() - comp_omegas_.array() * time;
    const Eigen::VectorXd a_cos = (comp_amplitudes_.array() * theta.cos()).matrix();
    const Eigen::VectorXd a_sin = (comp_amplitudes_.array() * theta.sin()).matrix();
    const AmplitudeEnvelope& envelope = *waves_->GetAmplitudeEnvelope();

    std::vector<Eigen::Matrix<double, kDofPerBody, 1>> f_heading(
        static_cast<std::size_t>(num_bodies_), Eigen::Matrix<double, kDofPerBody, 1>::Zero());
    Eigen::VectorXd& eta = layer_eta_buffer_;
    Eigen::VectorXd& weight = layer_weight_buffer_;
    weight.resize(n_steps);
    for (std::size_t l = released_layers_; l < layers.size(); ++l) {
        // Weight of each past sample, with the ramp and e(t - tau).
        bool active = false;
        for (Eigen::Index s = 0; s < n_steps; ++s) {
            const double t_eval = time - birf0.time_vec[s];
            double w = layers[l].weight.Value(t_eval);
            if (w != 0.0) {
                active = true;
                if (ramp_duration_ > 0.0) w *= RampFactor(t_eval);
                if (envelope.HasChanges()) w *= envelope.Value(t_eval);
            }
            weight[s] = w;
        }
        if (!active) continue;  // faded out over the whole kernel length, or not started

        const Eigen::Index begin = static_cast<Eigen::Index>(layers[l].begin) - released_components_;
        const Eigen::Index size = static_cast<Eigen::Index>(layers[l].end - layers[l].begin);
        eta = irf_cos_wt_.middleCols(begin, size) * a_cos.segment(begin, size) -
              irf_sin_wt_.middleCols(begin, size) * a_sin.segment(begin, size);
        eta.array() *= weight.array();

        for (int b = 0; b < num_bodies_; ++b) {
            const auto& birf = body_irfs_[b];
            const Eigen::MatrixXd& kernel = (l == 0) ? birf.kernel : layer_kernels_[l - 1][static_cast<std::size_t>(b)];
            for (int dof = 0; dof < kDofPerBody; ++dof) {
                double force_dof = 0.0;
                for (Eigen::Index s = 0; s < n_steps; ++s) {
                    const double w = birf.width_vec[s];
                    if (w == 0.0) continue;
                    force_dof += kernel(dof, s) * eta[s] * w;
                }
                f_heading[static_cast<std::size_t>(b)][dof] += force_dof;
            }
        }
    }

    // Excitation in each body's heading frame, rotated to world (heading_frame.h).
    for (int b = 0; b < num_bodies_; ++b) {
        const Eigen::Matrix3d heading_to_world = HeadingToWorld(state.bodies[b]);
        inout_forces[b].force  += heading_to_world * f_heading[static_cast<std::size_t>(b)].head<3>();
        inout_forces[b].moment += heading_to_world * f_heading[static_cast<std::size_t>(b)].tail<3>();
    }
}

double ExcitationIrfComponent::RampFactor(double t) const {
    return seastack::hydro::RampFactor(ramp_shape_, t, ramp_duration_);
}

}  // namespace seastack::hydro
