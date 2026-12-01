/*********************************************************************
 * @file  linear_directional_wave_field.cpp
 * @brief Implementation of LinearDirectionalWaveField.
 *********************************************************************/

#include <seastack/hydro/waves/linear_directional_wave_field.h>
#include <seastack/hydro/waves/linear_wave_kinematics.h>
#include <seastack/core/math_constants.h>
#include "wave_utilities.h"
#include "wave_constants.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <vector>

namespace {

using seastack::hydro::wave_detail::kShallowWaterKhThreshold;

/// Compute the depth attenuation factors for horizontal and vertical
/// particle motion at elevation z in water of given depth.
///
/// Returns {H_cosh, H_sinh} where:
///   horizontal factor = omega * A * H_cosh * cos(phase)
///   vertical   factor = omega * A * H_sinh * sin(phase)
struct DepthAttenuation {
    double h_cosh;
    double h_sinh;
};

DepthAttenuation ComputeDepthAttenuation(double k_mag, double z, double water_depth) {
    if (seastack::hydro::is_in_deep_water(k_mag, water_depth)) {
        double ekz = std::exp(k_mag * z);
        return {ekz, ekz};
    }
    const double kh = k_mag * water_depth;
    if (kh < kShallowWaterKhThreshold) {
        return {1.0 / kh, (z + water_depth) / water_depth};
    }
    const double denom = std::sinh(kh);
    return {std::cosh(k_mag * (z + water_depth)) / denom,
            std::sinh(k_mag * (z + water_depth)) / denom};
}

}  // namespace

namespace seastack::hydro {

LinearDirectionalWaveField::LinearDirectionalWaveField(
    std::vector<WaveComponent> components,
    double depth)
    : components_(std::move(components)) {
    water_depth_ = depth;

    if (components_.size() == 1) {
        mode_ = WaveMode::kRegular;
    } else {
        mode_ = WaveMode::kIrregular;
    }

    PrecomputeArrays();
}

void LinearDirectionalWaveField::Initialize() {
    // Wavenumbers follow ComponentSampler + environment (ApplySimulationEnvironment /
    // UpdateEnvironment); no separate init required.
}

void LinearDirectionalWaveField::PrecomputeArrays() {
    const Eigen::Index n = static_cast<Eigen::Index>(components_.size());
    amplitudes_.resize(n);
    kx_.resize(n);
    ky_.resize(n);
    omegas_.resize(n);
    phases_.resize(n);
    cos_dirs_.resize(n);
    sin_dirs_.resize(n);
    wavenumbers_.resize(n);

    for (Eigen::Index i = 0; i < n; ++i) {
        const auto& c = components_[i];
        amplitudes_[i]  = c.amplitude;
        kx_[i]          = c.k * std::cos(c.direction);
        ky_[i]          = c.k * std::sin(c.direction);
        omegas_[i]      = c.omega;
        phases_[i]      = c.phase;
        cos_dirs_[i]    = std::cos(c.direction);
        sin_dirs_[i]    = std::sin(c.direction);
        wavenumbers_[i] = c.k;
    }

    std::vector<Eigen::Index> order(static_cast<std::size_t>(n));
    for (Eigen::Index i = 0; i < n; ++i) order[static_cast<std::size_t>(i)] = i;
    auto by_amplitude = [this](Eigen::Index a, Eigen::Index b) { return amplitudes_[a] > amplitudes_[b]; };
    if (layers_.empty()) {
        std::stable_sort(order.begin(), order.end(), by_amplitude);
    } else {
        for (const auto& layer : layers_) {
            std::stable_sort(order.begin() + static_cast<std::ptrdiff_t>(layer.begin),
                             order.begin() + static_cast<std::ptrdiff_t>(layer.end), by_amplitude);
        }
    }
    viz_amplitudes_.resize(n);
    viz_kx_.resize(n);
    viz_ky_.resize(n);
    viz_omegas_.resize(n);
    viz_phases_.resize(n);
    for (Eigen::Index j = 0; j < n; ++j) {
        const Eigen::Index i = order[static_cast<std::size_t>(j)];
        viz_amplitudes_[j] = amplitudes_[i];
        viz_kx_[j]         = kx_[i];
        viz_ky_[j]         = ky_[i];
        viz_omegas_[j]     = omegas_[i];
        viz_phases_[j]     = phases_[i];
    }
}

const Eigen::VectorXd& LinearDirectionalWaveField::AmplitudesAt(double time, Eigen::VectorXd& scratch) const {
    if (layers_.empty()) {
        return amplitudes_;
    }
    GetComponentWeights(time, scratch);
    scratch.array() *= amplitudes_.array();
    return scratch;
}

std::pair<Eigen::Index, Eigen::Index> LinearDirectionalWaveField::ActiveComponents(double time) const {
    const Eigen::Index n = amplitudes_.size();
    if (layers_.empty()) {
        return {0, n};
    }
    // Layers fade out in order, so those with weight at `time` are adjacent.
    std::size_t first = layers_.size();
    std::size_t last = 0;
    for (std::size_t l = 0; l < layers_.size(); ++l) {
        if (layers_[l].weight.Value(time) != 0.0) {
            first = std::min(first, l);
            last = l;
        }
    }
    if (first == layers_.size()) {
        return {0, 0};
    }
    const auto begin = static_cast<Eigen::Index>(layers_[first].begin);
    return {begin, static_cast<Eigen::Index>(layers_[last].end) - begin};
}

std::vector<WaveComponent> LinearDirectionalWaveField::GetCurrentComponents() const {
    const std::size_t begin = layers_.empty() ? 0 : layers_.back().begin;
    return std::vector<WaveComponent>(components_.begin() + static_cast<std::ptrdiff_t>(begin), components_.end());
}

double LinearDirectionalWaveField::CrossfadeTo(std::vector<WaveComponent> components, double start_time,
                                               double duration) {
    if (!std::isfinite(start_time) || !std::isfinite(duration) || duration < 0.0) {
        throw std::invalid_argument("LinearDirectionalWaveField::CrossfadeTo: times must be finite, duration >= 0");
    }
    if (IsCrossfading(start_time)) {
        throw std::logic_error("LinearDirectionalWaveField::CrossfadeTo: a period or direction change is still "
                               "in progress");
    }
    const std::size_t current_begin = layers_.empty() ? 0 : layers_.back().begin;
    const std::size_t current_end = components_.size();
    if (components.empty()) {
        throw std::invalid_argument("LinearDirectionalWaveField::CrossfadeTo: no new components");
    }
    const bool matched = components.size() == current_end - current_begin;
    constexpr double kTwoPi = 2.0 * M_PI;
    for (std::size_t i = 0; i < components.size(); ++i) {
        WaveComponent& c = components[i];
        c.k = ComputeWaveNumber(c.omega, water_depth_, g_);
        if (matched) {
            const WaveComponent& old = components_[current_begin + i];
            c.phase = std::fmod(old.phase + (c.omega - old.omega) * start_time, kTwoPi);
            if (c.phase < 0.0) c.phase += kTwoPi;
        }
    }

    if (layers_.empty()) {
        layers_.push_back(WaveLayer{0, current_end, AmplitudeEnvelope(1.0)});
    }
    layers_.back().weight.RampTo(start_time, 0.0, duration);
    WaveLayer next{current_end, current_end + components.size(), AmplitudeEnvelope(0.0)};
    crossfade_end_ = next.weight.RampTo(start_time, 1.0, duration);
    layers_.push_back(std::move(next));
    components_.insert(components_.end(), components.begin(), components.end());
    PrecomputeArrays();
    return crossfade_end_;
}

// ─────────────────────────────────────────────────────────────────────────────
// Kinematics: elevation, velocity, acceleration
// ─────────────────────────────────────────────────────────────────────────────

double LinearDirectionalWaveField::GetElevation(const Eigen::Vector3d& position, double time) const {
    const double x = position.x();
    const double y = position.y();

    // Vectorized: phase_i = kx_i*x + ky_i*y - omega_i*t + phi_i
    const Eigen::ArrayXd phase_args = kx_.array() * x
                                    + ky_.array() * y
                                    - omegas_.array() * time
                                    + phases_.array();
    Eigen::VectorXd scratch;
    const Eigen::VectorXd& amplitudes = AmplitudesAt(time, scratch);
    return (amplitudes.array() * phase_args.cos()).sum();
}

std::pair<std::vector<double>, std::vector<double>>
LinearDirectionalWaveField::ComputeElevationTimeSeries(double t_start, double t_end, double dt) const {
    if (!layers_.empty()) {
        return WaveBase::ComputeElevationTimeSeries(t_start, t_end, dt);
    }

    // At the origin, eta(t) = sum_i A_i cos(phi_i - omega_i t). The components
    // of one frequency omega_m add up to a single cosine:
    //   sum_{i: omega_i = omega_m} A_i cos(phi_i - omega_m t) = R_m cos(psi_m - omega_m t)
    //   R_m cos(psi_m) = sum A_i cos(phi_i),   R_m sin(psi_m) = sum A_i sin(phi_i)
    // A frequency with one component keeps its A_i and phi_i.
    const Eigen::Index n_comp = amplitudes_.size();
    std::map<double, Eigen::Index> group_of_omega;  // numbered in order of first appearance
    std::vector<Eigen::Index> group(static_cast<std::size_t>(n_comp));
    for (Eigen::Index i = 0; i < n_comp; ++i) {
        const auto next_group = static_cast<Eigen::Index>(group_of_omega.size());
        group[static_cast<std::size_t>(i)] = group_of_omega.try_emplace(omegas_[i], next_group).first->second;
    }
    const auto n_groups = static_cast<Eigen::Index>(group_of_omega.size());

    Eigen::ArrayXd group_omega(n_groups), group_amplitude(n_groups), group_phase(n_groups);
    Eigen::ArrayXd sum_cos = Eigen::ArrayXd::Zero(n_groups);
    Eigen::ArrayXd sum_sin = Eigen::ArrayXd::Zero(n_groups);
    std::vector<int> group_size(static_cast<std::size_t>(n_groups), 0);
    for (Eigen::Index i = 0; i < n_comp; ++i) {
        const Eigen::Index m = group[static_cast<std::size_t>(i)];
        group_omega[m] = omegas_[i];
        group_amplitude[m] = amplitudes_[i];
        group_phase[m] = phases_[i];
        sum_cos[m] += amplitudes_[i] * std::cos(phases_[i]);
        sum_sin[m] += amplitudes_[i] * std::sin(phases_[i]);
        ++group_size[static_cast<std::size_t>(m)];
    }
    for (Eigen::Index m = 0; m < n_groups; ++m) {
        if (group_size[static_cast<std::size_t>(m)] > 1) {
            group_amplitude[m] = std::hypot(sum_cos[m], sum_sin[m]);
            group_phase[m] = std::atan2(sum_sin[m], sum_cos[m]);
        }
    }

    const int n = static_cast<int>(std::ceil((t_end - t_start) / dt)) + 1;
    std::vector<double> times(n);
    std::vector<double> elevations(n);
    Eigen::ArrayXd phase_args(n_groups);
    for (int i = 0; i < n; ++i) {
        const double t = t_start + i * dt;
        times[i] = t;
        phase_args = group_phase - group_omega * t;
        elevations[i] = (group_amplitude * phase_args.cos()).sum();
    }
    return {times, elevations};
}

Eigen::Vector2d LinearDirectionalWaveField::GetElevationGradientXY(
    const Eigen::Vector3d& position, double time) const {
    const double x = position.x();
    const double y = position.y();

    const Eigen::ArrayXd phase_args = kx_.array() * x
                                    + ky_.array() * y
                                    - omegas_.array() * time
                                    + phases_.array();
    Eigen::VectorXd scratch;
    const Eigen::VectorXd& amplitudes = AmplitudesAt(time, scratch);
    const Eigen::ArrayXd neg_a_sin = -(amplitudes.array() * phase_args.sin());

    double deta_dx = (neg_a_sin * kx_.array()).sum();
    double deta_dy = (neg_a_sin * ky_.array()).sum();

    return Eigen::Vector2d(deta_dx, deta_dy);
}

double LinearDirectionalWaveField::GetElevationForVisualization(
    const Eigen::Vector3d& position, double time, int max_components) const {
    const double x = position.x();
    const double y = position.y();
    if (layers_.empty()) {
        const Eigen::Index n_total = amplitudes_.size();
        const Eigen::Index n = (max_components <= 0 || max_components >= n_total)
                               ? n_total
                               : static_cast<Eigen::Index>(max_components);

        const Eigen::ArrayXd phase_args = viz_kx_.head(n).array() * x
                                        + viz_ky_.head(n).array() * y
                                        - viz_omegas_.head(n).array() * time
                                        + viz_phases_.head(n).array();
        return (viz_amplitudes_.head(n).array() * phase_args.cos()).sum();
    }
    // Crossfade: the limit applies to each component set.
    double eta = 0.0;
    for (const auto& layer : layers_) {
        const double w = layer.weight.Value(time);
        if (w == 0.0) continue;
        const Eigen::Index begin = static_cast<Eigen::Index>(layer.begin);
        const Eigen::Index size = static_cast<Eigen::Index>(layer.end - layer.begin);
        const Eigen::Index n = (max_components <= 0 || max_components >= size)
                               ? size
                               : static_cast<Eigen::Index>(max_components);
        const Eigen::ArrayXd phase_args = viz_kx_.segment(begin, n).array() * x
                                        + viz_ky_.segment(begin, n).array() * y
                                        - viz_omegas_.segment(begin, n).array() * time
                                        + viz_phases_.segment(begin, n).array();
        eta += w * (viz_amplitudes_.segment(begin, n).array() * phase_args.cos()).sum();
    }
    return eta;
}

double LinearDirectionalWaveField::GetElevation(
    const Eigen::Vector3d& pos, double t, int max_components) const {
    return GetElevationForVisualization(pos, t, max_components);
}

double LinearDirectionalWaveField::GetCharacteristicPeriod() const {
    if (components_.empty()) return 0.0;
    // The newest set: the sea once any crossfade has finished.
    const std::size_t begin = layers_.empty() ? 0 : layers_.back().begin;
    const auto& c = *std::max_element(
        components_.cbegin() + static_cast<std::ptrdiff_t>(begin), components_.cend(),
        [](const WaveComponent& a, const WaveComponent& b) {
            return a.amplitude < b.amplitude;
        });
    return (c.omega > 0.0) ? (2.0 * M_PI / c.omega) : 0.0;
}

std::vector<double> LinearDirectionalWaveField::GetFrequenciesHz() const {
    std::vector<double> freqs;
    freqs.reserve(components_.size());
    for (const auto& c : components_) {
        freqs.push_back(c.omega / (2.0 * M_PI));
    }
    return freqs;
}

std::vector<double> LinearDirectionalWaveField::GetSpectralDensityEstimate() const {
    // Estimate S(f) = A^2 / (2 * df) per component.
    // This is approximate -- it inverts the sampling formula A = sqrt(2*S*df).
    std::vector<double> S;
    S.reserve(components_.size());
    double df_approx = 0.0;
    if (components_.size() >= 2) {
        df_approx = std::abs(components_[1].omega - components_[0].omega) / (2.0 * M_PI);
    }
    if (df_approx <= 0.0) df_approx = 1.0;  // single component: return A^2/2

    for (const auto& c : components_) {
        S.push_back(c.amplitude * c.amplitude / (2.0 * df_approx));
    }
    return S;
}

Eigen::Vector3d LinearDirectionalWaveField::GetVelocity(
    const Eigen::Vector3d& position, double time, double elevation) const {
    auto pos = wave_stretching_
               ? GetWheelerStretchedPosition(position, elevation, water_depth_, mwl_)
               : position;

    const double x = pos.x();
    const double y = pos.y();
    const double z = pos.z() - mwl_;

    // Vectorized phase computation.
    const Eigen::ArrayXd phase_args = kx_.array() * x
                                    + ky_.array() * y
                                    - omegas_.array() * time
                                    + phases_.array();
    const Eigen::ArrayXd cos_phase = phase_args.cos();
    const Eigen::ArrayXd sin_phase = phase_args.sin();
    Eigen::VectorXd scratch;
    const Eigen::VectorXd& amplitudes = AmplitudesAt(time, scratch);

    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();

    for (Eigen::Index i = 0; i < amplitudes.size(); ++i) {
        const double k_mag = std::abs(wavenumbers_[i]);
        if (k_mag == 0.0 || omegas_[i] == 0.0 || amplitudes[i] == 0.0) continue;

        const auto [H_cosh, H_sinh] = ComputeDepthAttenuation(k_mag, z, water_depth_);

        const double u_horiz = omegas_[i] * amplitudes[i] * H_cosh * cos_phase[i];
        const double u_vert  = omegas_[i] * amplitudes[i] * H_sinh * sin_phase[i];

        velocity[0] += u_horiz * cos_dirs_[i];
        velocity[1] += u_horiz * sin_dirs_[i];
        velocity[2] += u_vert;
    }

    return velocity;
}

Eigen::Vector3d LinearDirectionalWaveField::GetAcceleration(
    const Eigen::Vector3d& position, double time, double elevation) const {
    auto pos = wave_stretching_
               ? GetWheelerStretchedPosition(position, elevation, water_depth_, mwl_)
               : position;

    const double x = pos.x();
    const double y = pos.y();
    const double z = pos.z() - mwl_;

    const Eigen::ArrayXd phase_args = kx_.array() * x
                                    + ky_.array() * y
                                    - omegas_.array() * time
                                    + phases_.array();
    const Eigen::ArrayXd sin_phase = phase_args.sin();
    const Eigen::ArrayXd cos_phase = phase_args.cos();
    Eigen::VectorXd scratch;
    const Eigen::VectorXd& amplitudes = AmplitudesAt(time, scratch);

    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();

    for (Eigen::Index i = 0; i < amplitudes.size(); ++i) {
        const double k_mag = std::abs(wavenumbers_[i]);
        if (k_mag == 0.0 || omegas_[i] == 0.0 || amplitudes[i] == 0.0) continue;

        const auto [H_cosh, H_sinh] = ComputeDepthAttenuation(k_mag, z, water_depth_);

        const double w2 = omegas_[i] * omegas_[i];
        const double a_horiz =  w2 * amplitudes[i] * H_cosh * sin_phase[i];
        const double a_vert  = -w2 * amplitudes[i] * H_sinh * cos_phase[i];

        acceleration[0] += a_horiz * cos_dirs_[i];
        acceleration[1] += a_horiz * sin_dirs_[i];
        acceleration[2] += a_vert;
    }

    return acceleration;
}

double LinearDirectionalWaveField::GetDynamicPressureHead(
    const Eigen::Vector3d& position, double time, double elevation) const {
    // Wheeler-stretched depth below the surface; deep water uses the h -> inf limit.
    const bool infinite_depth = water_depth_ <= 0.0 || std::isinf(water_depth_);
    const double z_s = infinite_depth
                       ? (position.z() - mwl_) - elevation
                       : GetWheelerStretchedPosition(position, elevation, water_depth_, mwl_).z() - mwl_;

    const Eigen::ArrayXd phase_args = kx_.array() * position.x()
                                    + ky_.array() * position.y()
                                    - omegas_.array() * time
                                    + phases_.array();
    Eigen::VectorXd scratch;
    const Eigen::VectorXd& amplitudes = AmplitudesAt(time, scratch);
    double head = 0.0;
    for (Eigen::Index i = 0; i < amplitudes.size(); ++i) {
        const double depth_factor = AiryPressureDepthFactor(wavenumbers_[i], z_s, water_depth_);
        head += amplitudes[i] * depth_factor * std::cos(phase_args[i]);
    }
    return head;
}

void LinearDirectionalWaveField::GetElevationAndPressureHead(const Eigen::Matrix3Xd& points,
                                                             double time,
                                                             double elevation_scale,
                                                             Eigen::VectorXd& elevation,
                                                             Eigen::VectorXd* pressure_head) const {
    const Eigen::Index n_points = points.cols();
    elevation.resize(n_points);
    if (pressure_head) pressure_head->resize(n_points);

    // After live period or direction changes, only the sets with weight at
    // `time` contribute: components [c0, c0 + n_comp).
    const std::pair<Eigen::Index, Eigen::Index> active = ActiveComponents(time);
    const Eigen::Index c0 = active.first;
    const Eigen::Index n_comp = active.second;

    // A regular wave, or a few components: the loop below would handle arrays
    // of one or a few entries at every point. Working through the points one
    // component at a time gives arrays as long as the number of points.
    constexpr Eigen::Index kFewComponents = 8;
    if (n_comp >= 1 && n_comp <= kFewComponents) {
        ElevationAndPressureHeadByComponent(points, time, elevation_scale, c0, n_comp, elevation, pressure_head);
        return;
    }

    const auto kx = kx_.segment(c0, n_comp).array();
    const auto ky = ky_.segment(c0, n_comp).array();
    const auto wavenumbers = wavenumbers_.segment(c0, n_comp);

    const bool infinite_depth = water_depth_ <= 0.0 || std::isinf(water_depth_);
    bool all_deep = true;
    for (Eigen::Index i = 0; i < n_comp; ++i) {
        all_deep = all_deep && is_in_deep_water(std::abs(wavenumbers[i]), water_depth_);
    }
    // Time part of the phase, shared by all points: phi_i - omega_i t.
    const Eigen::ArrayXd theta = phases_.segment(c0, n_comp).array() - omegas_.segment(c0, n_comp).array() * time;
    const Eigen::ArrayXd abs_k = wavenumbers.array().abs();
    Eigen::VectorXd scratch;
    const auto amplitudes = AmplitudesAt(time, scratch).segment(c0, n_comp);

    const int n = static_cast<int>(n_points);
#ifdef _OPENMP
    // Below this many point-component evaluations, threading costs more than it saves.
    constexpr long long kMinParallelWork = 50000;
    const bool parallel = static_cast<long long>(n_points) * static_cast<long long>(n_comp) >= kMinParallelWork;
    #pragma omp parallel if (parallel)
#endif
    {
        // Per-thread scratch, allocated once per call rather than per point.
        Eigen::ArrayXd cos_phase(n_comp);
        Eigen::ArrayXd depth_factor(n_comp);
#ifdef _OPENMP
        #pragma omp for schedule(static)
#endif
        for (int j = 0; j < n; ++j) {
            const double x = points(0, j);
            const double y = points(1, j);
            const double z = points(2, j);
            cos_phase = (kx * x + ky * y + theta).cos();
            const double eta = elevation_scale * (amplitudes.array() * cos_phase).sum();
            elevation[j] = eta;
            if (!pressure_head) continue;
            if (z - mwl_ - eta > 0.0) {
                (*pressure_head)[j] = 0.0;  // above the surface
                continue;
            }
            // Wheeler-stretched depth below the surface, as in GetDynamicPressureHead.
            const double z_s = infinite_depth
                               ? (z - mwl_) - eta
                               : GetWheelerStretchedPosition(Eigen::Vector3d(x, y, z), eta, water_depth_, mwl_).z() - mwl_;
            if (all_deep) {
                depth_factor = (abs_k * z_s).exp();
            } else {
                for (Eigen::Index i = 0; i < n_comp; ++i) {
                    depth_factor[i] = AiryPressureDepthFactor(wavenumbers[i], z_s, water_depth_);
                }
            }
            (*pressure_head)[j] = (amplitudes.array() * depth_factor * cos_phase).sum();
        }
    }
}

void LinearDirectionalWaveField::ElevationAndPressureHeadByComponent(const Eigen::Matrix3Xd& points,
                                                                     double time,
                                                                     double elevation_scale,
                                                                     Eigen::Index first,
                                                                     Eigen::Index count,
                                                                     Eigen::VectorXd& elevation,
                                                                     Eigen::VectorXd* pressure_head) const {
    const Eigen::Index n_points = points.cols();

    // Coordinates as arrays over the points (a row of `points` is not contiguous in memory).
    const Eigen::ArrayXd x = points.row(0).transpose();
    const Eigen::ArrayXd y = points.row(1).transpose();
    const Eigen::ArrayXd z = points.row(2).transpose();

    Eigen::VectorXd scratch;
    const Eigen::VectorXd& amplitudes = AmplitudesAt(time, scratch);

    // cos_phase(j, i) = cos(kx_i x_j + ky_i y_j + phi_i - omega_i t), kept for the pressure head.
    // eta_j = scale * sum_i A_i cos_phase(j, i)
    Eigen::ArrayXXd cos_phase(n_points, count);
    Eigen::ArrayXd eta(n_points);
    for (Eigen::Index i = 0; i < count; ++i) {
        const Eigen::Index c = first + i;
        const double theta = phases_[c] - omegas_[c] * time;
        cos_phase.col(i) = (kx_[c] * x + ky_[c] * y + theta).cos();
        if (i == 0) {
            eta = amplitudes[c] * cos_phase.col(i);
        } else {
            eta += amplitudes[c] * cos_phase.col(i);
        }
    }
    eta *= elevation_scale;
    elevation = eta.matrix();
    if (!pressure_head) return;

    // Points above the surface carry no pressure.
    const Eigen::Array<bool, Eigen::Dynamic, 1> dry = (z - mwl_ - eta) > 0.0;

    // Wheeler-stretched depth below the surface, as in GetDynamicPressureHead
    // (0 at dry points, where it is not used).
    const bool infinite_depth = water_depth_ <= 0.0 || std::isinf(water_depth_);
    Eigen::ArrayXd z_s(n_points);
    if (infinite_depth) {
        z_s = dry.select(0.0, (z - mwl_) - eta);
    } else {
        for (Eigen::Index j = 0; j < n_points; ++j) {
            z_s[j] = dry[j] ? 0.0
                            : GetWheelerStretchedPosition(Eigen::Vector3d(x[j], y[j], z[j]), eta[j], water_depth_, mwl_)
                                      .z() - mwl_;
        }
    }

    bool all_deep = true;
    for (Eigen::Index i = 0; i < count; ++i) {
        all_deep = all_deep && is_in_deep_water(std::abs(wavenumbers_[first + i]), water_depth_);
    }

    // head_j = sum_i A_i (depth factor of component i at z_s,j) cos_phase(j, i)
    Eigen::ArrayXd head(n_points);
    Eigen::ArrayXd depth_factor(n_points);
    for (Eigen::Index i = 0; i < count; ++i) {
        const Eigen::Index c = first + i;
        if (all_deep) {
            depth_factor = (std::abs(wavenumbers_[c]) * z_s).exp();
        } else {
            for (Eigen::Index j = 0; j < n_points; ++j) {
                depth_factor[j] = dry[j] ? 0.0 : AiryPressureDepthFactor(wavenumbers_[c], z_s[j], water_depth_);
            }
        }
        if (i == 0) {
            head = amplitudes[c] * depth_factor * cos_phase.col(i);
        } else {
            head += amplitudes[c] * depth_factor * cos_phase.col(i);
        }
    }
    *pressure_head = dry.select(0.0, head).matrix();
}

// ─────────────────────────────────────────────────────────────────────────────
// Environment update
// ─────────────────────────────────────────────────────────────────────────────

void LinearDirectionalWaveField::UpdateEnvironment(double gravity, double depth) {
    const double prev_depth = water_depth_;
    const double prev_g     = g_;

    WaveBase::UpdateEnvironment(gravity, depth);

    const bool env_changed = (std::abs(water_depth_ - prev_depth) > 1e-12)
                          || (std::abs(g_ - prev_g) > 1e-12);
    if (env_changed) {
        for (auto& c : components_) {
            c.k = ComputeWaveNumber(c.omega, water_depth_, g_);
        }
        PrecomputeArrays();
    }
}

void LinearDirectionalWaveField::ApplySimulationEnvironment(
    const HydroData::SimulationParameters& sim_data,
    bool use_file_water_depth) {
    const double prev_depth = water_depth_;
    const double prev_g     = g_;
    g_ = sim_data.g;
    if (use_file_water_depth) {
        water_depth_ = sim_data.water_depth;
    }

    const bool env_changed = (std::abs(water_depth_ - prev_depth) > 1e-12)
                            || (std::abs(g_ - prev_g) > 1e-12);
    if (env_changed) {
        for (auto& c : components_) {
            c.k = ComputeWaveNumber(c.omega, water_depth_, g_);
        }
        PrecomputeArrays();
    }
}

double LinearDirectionalWaveField::ExcitationRampFactor(double t) const {
    if (ramp_duration_ <= 0.0 || t >= ramp_duration_) {
        return 1.0;
    }
    if (t <= 0.0) {
        return 0.0;
    }
    return 0.5 * (1.0 - std::cos(M_PI * t / ramp_duration_));
}

double LinearDirectionalWaveField::GetExcitationRampForVisualization(double time) const {
    return ExcitationRampFactor(time) * amplitude_envelope_->Value(time);
}

}  // namespace seastack::hydro
