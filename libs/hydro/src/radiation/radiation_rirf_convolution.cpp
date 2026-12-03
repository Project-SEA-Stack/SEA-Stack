/*********************************************************************
 * @file  radiation_rirf_convolution.cpp
 * @brief Radiation force by convolution of the retardation kernel with
 *        the velocity history.
 *
 * Evaluates the convolution term of the Cummins equation,
 *   F_i(t) = sum_j sum_k K_ij(tau_k) w_k v_j(t - tau_k),
 * as described in radiation_rirf_convolution.h.
 *********************************************************************/

#include <seastack/hydro/radiation/radiation_rirf_convolution.h>

#include <seastack/core/types.h>
#include <seastack/infra/logging.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace seastack::hydro {

namespace {

/// A recorded sample stands for the velocity at t - tau_k without
/// interpolation when its time differs from t - tau_k by less than this
/// fraction of the time step. Sample times that come from adding a constant
/// step differ from the lag times by rounding only, far below this.
constexpr double kSampleTimeTolerance = 1.0e-6;

}  // namespace

RadiationRirfConvolution::RadiationRirfConvolution(int num_bodies,
                                                   int rirf_steps,
                                                   const Eigen::VectorXd& rirf_time_vector,
                                                   const Eigen::VectorXd& rirf_width_vector)
    : num_bodies_(num_bodies),
      num_lags_(rirf_steps),
      total_dofs_(kDofPerBody * std::max(num_bodies, 1)),
      lag_times_(rirf_time_vector),
      lag_weights_(rirf_width_vector),
      history_(total_dofs_) {
    if (num_bodies_ <= 0) {
        throw std::invalid_argument("RadiationRirfConvolution: num_bodies must be > 0 (got " +
                                    std::to_string(num_bodies_) + ")");
    }
    if (num_lags_ <= 0) {
        throw std::invalid_argument("RadiationRirfConvolution: rirf_steps must be > 0 (got " +
                                    std::to_string(num_lags_) + ")");
    }
    if (lag_times_.size() != num_lags_) {
        throw std::invalid_argument("RadiationRirfConvolution: rirf_time_vector has " +
                                    std::to_string(lag_times_.size()) + " values, expected rirf_steps = " +
                                    std::to_string(num_lags_));
    }
    if (lag_weights_.size() != num_lags_) {
        throw std::invalid_argument("RadiationRirfConvolution: rirf_width_vector has " +
                                    std::to_string(lag_weights_.size()) + " values, expected rirf_steps = " +
                                    std::to_string(num_lags_));
    }
    if (lag_times_[0] < 0.0) {
        throw std::invalid_argument("RadiationRirfConvolution: the first lag is negative (" +
                                    std::to_string(lag_times_[0]) + " s)");
    }
    for (int k = 1; k < num_lags_; ++k) {
        if (!(lag_times_[k] > lag_times_[k - 1])) {
            throw std::invalid_argument("RadiationRirfConvolution: rirf_time_vector must increase (lag " +
                                        std::to_string(k) + " is " + std::to_string(lag_times_[k]) + " s after " +
                                        std::to_string(lag_times_[k - 1]) + " s)");
        }
    }

    newest_sample_.resize(total_dofs_);
    lagged_velocity_.assign(total_dofs_, nullptr);
    lagged_buffer_.setZero(num_lags_, total_dofs_);
    older_sample_.resize(num_lags_);
    older_weight_.resize(num_lags_);
    force_.assign(total_dofs_, 0.0);
}

void RadiationRirfConvolution::SetKernel(const std::vector<Eigen::Tensor<double, 3>>& kernel_per_body) {
    if (static_cast<int>(kernel_per_body.size()) != num_bodies_) {
        throw std::invalid_argument("RadiationRirfConvolution::SetKernel: got kernels for " +
                                    std::to_string(kernel_per_body.size()) + " bodies, expected " +
                                    std::to_string(num_bodies_));
    }
    for (int b = 0; b < num_bodies_; ++b) {
        const auto& k = kernel_per_body[b];
        if (k.dimension(0) != kDofPerBody || k.dimension(1) != total_dofs_ || k.dimension(2) < num_lags_) {
            throw std::invalid_argument(
                "RadiationRirfConvolution::SetKernel: kernel of body " + std::to_string(b + 1) + " is " +
                std::to_string(k.dimension(0)) + " x " + std::to_string(k.dimension(1)) + " x " +
                std::to_string(k.dimension(2)) + ", expected 6 x " + std::to_string(total_dofs_) + " x " +
                std::to_string(num_lags_) + " (or more lags)");
        }
    }
    auto kernel_value = [&kernel_per_body](int row, int column, int lag) {
        return kernel_per_body[row / kDofPerBody](row % kDofPerBody, column, lag);
    };

    // Keep the kernels that are not identically zero. Ordering them by column
    // means consecutive dot products use the same velocity array.
    kernel_pairs_.clear();
    for (int column = 0; column < total_dofs_; ++column) {
        for (int row = 0; row < total_dofs_; ++row) {
            bool any_nonzero = false;
            for (int lag = 0; lag < num_lags_ && !any_nonzero; ++lag) {
                any_nonzero = kernel_value(row, column, lag) != 0.0;
            }
            if (any_nonzero) {
                kernel_pairs_.push_back({row, column});
            }
        }
    }

    // Fold the trapezoid weight into the kernel and store each pair from the
    // largest lag to lag zero, the order of the velocity history.
    weighted_kernel_.resize(num_lags_, static_cast<Eigen::Index>(kernel_pairs_.size()));
    for (std::size_t p = 0; p < kernel_pairs_.size(); ++p) {
        const KernelPair& pair = kernel_pairs_[p];
        for (int lag = 0; lag < num_lags_; ++lag) {
            weighted_kernel_(num_lags_ - 1 - lag, static_cast<Eigen::Index>(p)) =
                kernel_value(pair.row, pair.column, lag) * lag_weights_[lag];
        }
    }
    has_kernel_ = true;
}

void RadiationRirfConvolution::RecordVelocities(double simulation_time,
                                                const std::vector<std::vector<double>>& body_velocities) {
    if (static_cast<int>(body_velocities.size()) != num_bodies_) {
        throw std::invalid_argument("RadiationRirfConvolution::RecordVelocities: got velocities for " +
                                    std::to_string(body_velocities.size()) + " bodies, expected " +
                                    std::to_string(num_bodies_));
    }
    if (history_.Size() > 0) {
        if (simulation_time == history_.NewestTime()) {
            throw std::runtime_error(
                "Tried to compute the radiation damping convolution twice within the same time step!");
        }
        if (simulation_time < history_.NewestTime()) {
            // The integrator went back in time (a repeated step). The samples
            // recorded at or after the new time belong to the discarded attempt.
            if (!warned_time_reversal_) {
                warned_time_reversal_ = true;
                LOG_WARNING("Radiation convolution: time went back from " << history_.NewestTime() << " s to "
                            << simulation_time << " s (repeated step). Velocity samples at or after the new time "
                            "are discarded. Reported once.");
            }
            history_.DropFrom(simulation_time);
        }
    }

    for (int b = 0; b < num_bodies_; ++b) {
        for (int dof = 0; dof < kDofPerBody; ++dof) {
            newest_sample_[kDofPerBody * b + dof] = body_velocities[b][dof];
        }
    }
    history_.Append(simulation_time, newest_sample_.data());

    // Samples older than the longest lag are no longer needed.
    history_.DropOlderThan(simulation_time - lag_times_[num_lags_ - 1]);
}

const std::vector<double>& RadiationRirfConvolution::ComputeForces() {
    if (!has_kernel_) {
        throw std::logic_error("RadiationRirfConvolution::ComputeForces: SetKernel() has not been called");
    }
    std::fill(force_.begin(), force_.end(), 0.0);

    // One sample: there is no interval to integrate over yet.
    if (history_.Size() < 2) {
        return force_;
    }

    const int lags_covered = PrepareLaggedVelocities();
    if (lags_covered == 0) {
        return force_;
    }

    // F_i += sum_k [K_ij(tau_k) w_k] v_j(t - tau_k), one dot product per kernel.
    // Both arrays hold the covered lags in time order (largest lag first), so
    // the kernel array is read from row S - L.
    const Eigen::Index first_row = num_lags_ - lags_covered;
    for (std::size_t p = 0; p < kernel_pairs_.size(); ++p) {
        const KernelPair& pair = kernel_pairs_[p];
        const double* velocity = lagged_velocity_[pair.column];
        if (velocity == nullptr) {
            continue;  // this degree of freedom has not moved
        }
        const Eigen::Map<const Eigen::VectorXd> kernel(
            weighted_kernel_.col(static_cast<Eigen::Index>(p)).data() + first_row, lags_covered);
        const Eigen::Map<const Eigen::VectorXd> lagged(velocity, lags_covered);
        force_[pair.row] += kernel.dot(lagged);
    }
    return force_;
}

int RadiationRirfConvolution::PrepareLaggedVelocities() {
    const int count = history_.Size();
    int lags_covered = 0;
    const int stride = SamplesPerLagSpacing(lags_covered);

    if (stride == 0) {
        return InterpolateLaggedVelocities();
    }

    for (int column = 0; column < total_dofs_; ++column) {
        if (history_.ColumnIsZero(column)) {
            lagged_velocity_[column] = nullptr;
            continue;
        }
        const double* samples = history_.Column(column);
        if (stride == 1) {
            // One sample per lag: the lagged velocities are the newest
            // samples themselves, already in time order.
            lagged_velocity_[column] = samples + (count - lags_covered);
        } else {
            // Every stride-th sample, counted back from the newest.
            double* lagged = lagged_buffer_.col(column).data();
            const int oldest = count - 1 - (lags_covered - 1) * stride;
            for (int q = 0; q < lags_covered; ++q) {
                lagged[q] = samples[oldest + q * stride];
            }
            lagged_velocity_[column] = lagged;
        }
    }
    return lags_covered;
}

int RadiationRirfConvolution::SamplesPerLagSpacing(int& lags_covered) const {
    const int count = history_.Size();
    const double* times = history_.Times();
    const double now = times[count - 1];

    if (lag_times_[0] != 0.0) {
        return 0;
    }
    if (num_lags_ == 1) {
        lags_covered = 1;  // lag zero only: the newest sample
        return 1;
    }

    // Candidate: the lag spacing as a whole number of the latest time step.
    const double step = now - times[count - 2];
    const double ratio = (lag_times_[1] - lag_times_[0]) / step;
    const double rounded = std::round(ratio);
    if (!(rounded >= 1.0 && rounded <= 1.0e6) || std::abs(ratio - rounded) > kSampleTimeTolerance) {
        return 0;
    }
    const int stride = static_cast<int>(rounded);

    // Counting back `stride` samples per lag, the record holds lags 0 .. lags - 1.
    const int lags = std::min(num_lags_, (count - 1) / stride + 1);

    // Confirm it lag by lag: sample (count - 1 - k * stride) must have been
    // taken at t - tau_k. This fails after a change of time step and for a
    // lag grid that is not evenly spaced.
    const double tolerance = kSampleTimeTolerance * step;
    for (int k = 0; k < lags; ++k) {
        if (std::abs(times[count - 1 - k * stride] - (now - lag_times_[k])) > tolerance) {
            return 0;
        }
    }
    // The next lag must lie before the first sample. Otherwise the record
    // reaches it between samples (older samples taken with another step).
    if (lags < num_lags_ && !(now - lag_times_[lags] < times[0])) {
        return 0;
    }
    lags_covered = lags;
    return stride;
}

int RadiationRirfConvolution::InterpolateLaggedVelocities() {
    const int count = history_.Size();
    const double* times = history_.Times();
    const double now = times[count - 1];

    // For each lag, find the two samples around t - tau_k. The lags increase,
    // so the search moves back through the record once.
    int lags_covered = 0;
    int newer = count - 1;  // sample at or after the time looked for
    for (int k = 0; k < num_lags_; ++k) {
        const double query = now - lag_times_[k];
        while (newer >= 1 && times[newer - 1] > query) {
            --newer;
        }
        if (newer < 1) {
            break;  // the record does not reach back to this lag
        }
        const int older = newer - 1;
        double weight_older;
        if (query == times[older]) {
            weight_older = 1.0;
        } else if (query == times[newer]) {
            weight_older = 0.0;
        } else {
            const double span = times[newer] - times[older];
            weight_older = (span != 0.0) ? (times[newer] - query) / span : 0.0;
        }
        older_sample_[k] = older;
        older_weight_[k] = weight_older;
        lags_covered = k + 1;
    }

    for (int column = 0; column < total_dofs_; ++column) {
        if (history_.ColumnIsZero(column)) {
            lagged_velocity_[column] = nullptr;
            continue;
        }
        const double* samples = history_.Column(column);
        double* lagged = lagged_buffer_.col(column).data();
        for (int k = 0; k < lags_covered; ++k) {
            const int older = older_sample_[k];
            const double weight_older = older_weight_[k];
            // Lag k is entry L - 1 - k of the time-ordered array.
            lagged[lags_covered - 1 - k] = weight_older * samples[older] + (1.0 - weight_older) * samples[older + 1];
        }
        lagged_velocity_[column] = lagged;
    }
    return lags_covered;
}

}  // namespace seastack::hydro
