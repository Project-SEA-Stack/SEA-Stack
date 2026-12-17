/*********************************************************************
 * @file  excitation_phase_convention.cpp
 * @brief Long-wave test of the excitation phase convention (see header).
 *********************************************************************/

#include <seastack/hydro/excitation_phase_convention.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace seastack::hydro {

namespace {

constexpr double kPi = 3.14159265358979323846;
/// Long waves: k * length_scale at or below this.
constexpr double kLongWaveLimit = 0.6;
/// Frequencies used when fewer than two are long waves.
constexpr Eigen::Index kFallbackFrequencies = 3;
/// A convention fits when its score is at least this ...
constexpr double kScoreFloor = 0.7;
/// ... and beats the other convention by at least this.
constexpr double kScoreMargin = 0.5;

/// Wavenumber [rad/m] from omega^2 = g k tanh(k d); deep water when d is not a positive finite depth.
double Wavenumber(double omega, double depth, double gravity) {
    const double k_deep = omega * omega / gravity;
    if (!(depth > 0.0) || !std::isfinite(depth) || k_deep <= 0.0) return k_deep;
    double k = k_deep / std::sqrt(std::tanh(k_deep * depth));  // good first guess at any depth
    for (int i = 0; i < 50; ++i) {
        const double th = std::tanh(k * depth);
        const double f = gravity * k * th - omega * omega;
        const double df = gravity * (th + k * depth * (1.0 - th * th));
        const double step = f / df;
        k -= step;
        if (std::abs(step) <= 1e-12 * k) break;
    }
    return k;
}

}  // namespace

ExcitationPhaseAssessment AssessExcitationPhaseConvention(const Eigen::Tensor<double, 3>& magnitude,
                                                          const Eigen::Tensor<double, 3>& phase,
                                                          const Eigen::VectorXd& frequencies,
                                                          const Eigen::VectorXd& wave_directions,
                                                          const Eigen::Vector2d& body_xy,
                                                          double length_scale,
                                                          double water_depth,
                                                          double gravity) {
    ExcitationPhaseAssessment result;
    const Eigen::Index n_freq = frequencies.size();
    const Eigen::Index n_dir = wave_directions.size();
    if (n_freq == 0 || n_dir == 0 || gravity <= 0.0 || magnitude.dimension(0) < 2 ||
        magnitude.dimension(1) != n_dir || magnitude.dimension(2) != n_freq ||
        phase.dimension(0) < 2 || phase.dimension(1) != n_dir || phase.dimension(2) != n_freq) {
        return result;
    }

    Eigen::VectorXd k(n_freq);
    std::vector<Eigen::Index> use;
    for (Eigen::Index i = 0; i < n_freq; ++i) {
        k[i] = Wavenumber(frequencies[i], water_depth, gravity);
        if (frequencies[i] > 0.0 && k[i] * length_scale <= kLongWaveLimit) use.push_back(i);
    }
    if (use.size() < 2) {
        // No long waves in the file (or no length scale): take the lowest frequencies.
        std::vector<Eigen::Index> order;
        for (Eigen::Index i = 0; i < n_freq; ++i) {
            if (frequencies[i] > 0.0) order.push_back(i);
        }
        std::sort(order.begin(), order.end(),
                  [&](Eigen::Index a, Eigen::Index b) { return frequencies[a] < frequencies[b]; });
        if (static_cast<Eigen::Index>(order.size()) > kFallbackFrequencies) order.resize(kFallbackFrequencies);
        use = order;
    }

    double sum_expected = 0.0, sum_conjugated = 0.0, sum_weight = 0.0;
    for (Eigen::Index d = 0; d < n_dir; ++d) {
        const double c = std::cos(wave_directions[d]);
        const double s = std::sin(wave_directions[d]);
        const double along = body_xy.x() * c + body_xy.y() * s;  // body position along the wave [m]
        for (Eigen::Index i : use) {
            // Horizontal force along the wave direction, as a complex amplitude.
            const double re = magnitude(0, d, i) * std::cos(phase(0, d, i)) * c +
                              magnitude(1, d, i) * std::cos(phase(1, d, i)) * s;
            const double im = magnitude(0, d, i) * std::sin(phase(0, d, i)) * c +
                              magnitude(1, d, i) * std::sin(phase(1, d, i)) * s;
            const double weight = std::hypot(re, im);
            if (!(weight > 0.0) || !std::isfinite(weight)) continue;
            const double observed = std::atan2(im, re);
            const double predicted = 0.5 * kPi - k[i] * along;
            sum_expected += weight * std::cos(observed - predicted);
            sum_conjugated += weight * std::cos(observed + predicted);
            sum_weight += weight;
            ++result.samples;
        }
    }
    if (!(sum_weight > 0.0)) return result;

    result.score_expected = sum_expected / sum_weight;
    result.score_conjugated = sum_conjugated / sum_weight;
    if (result.score_expected >= kScoreFloor && result.score_expected - result.score_conjugated >= kScoreMargin) {
        result.verdict = ExcitationPhaseVerdict::kConsistent;
    } else if (result.score_conjugated >= kScoreFloor &&
               result.score_conjugated - result.score_expected >= kScoreMargin) {
        result.verdict = ExcitationPhaseVerdict::kConjugated;
    }
    return result;
}

std::vector<ExcitationPhaseAssessment> AssessExcitationPhaseConvention(const HydroData& data) {
    const auto& bodies = data.GetBodyInfos();
    const auto& waves = data.GetRegularWaveInfos();
    const auto& sim = data.GetSimulationInfo();
    std::vector<ExcitationPhaseAssessment> out(bodies.size());
    for (size_t b = 0; b < bodies.size() && b < waves.size(); ++b) {
        if (bodies[b].cg.size() < 2) continue;
        const Eigen::Vector2d xy(bodies[b].cg[0], bodies[b].cg[1]);
        const double length_scale = std::cbrt(std::max(bodies[b].disp_vol, 0.0));
        out[b] = AssessExcitationPhaseConvention(waves[b].excitation_mag_matrix, waves[b].excitation_phase_matrix,
                                                 waves[b].freq_list, sim.wave_directions, xy, length_scale,
                                                 sim.water_depth, sim.g);
    }
    return out;
}

bool ExcitationPhasesLookConjugated(const std::vector<ExcitationPhaseAssessment>& assessments) {
    bool any_conjugated = false;
    for (const auto& a : assessments) {
        if (a.verdict == ExcitationPhaseVerdict::kConsistent) return false;
        any_conjugated = any_conjugated || a.verdict == ExcitationPhaseVerdict::kConjugated;
    }
    return any_conjugated;
}

std::string DescribeExcitationPhaseAssessment(const HydroData& data,
                                              const std::vector<ExcitationPhaseAssessment>& assessments) {
    const auto& bodies = data.GetBodyInfos();
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << std::showpos;
    for (size_t b = 0; b < assessments.size(); ++b) {
        const auto& a = assessments[b];
        const char* verdict = a.verdict == ExcitationPhaseVerdict::kConsistent   ? "exp(+iwt)"
                              : a.verdict == ExcitationPhaseVerdict::kConjugated ? "conjugated, exp(-iwt)"
                                                                                : "inconclusive";
        oss << "\n  body " << std::noshowpos << (b + 1) << std::showpos;
        // The reader names bodies "body<N>"; show a name only when it says more than the number.
        if (b < bodies.size() && !bodies[b].body_name.empty() &&
            bodies[b].body_name != "body" + std::to_string(b + 1)) {
            oss << " '" << bodies[b].body_name << "'";
        }
        oss << ": " << verdict << " (agreement " << a.score_expected << " with exp(+iwt), " << a.score_conjugated
            << " with exp(-iwt), " << std::noshowpos << a.samples << " samples)" << std::showpos;
    }
    return oss.str();
}

}  // namespace seastack::hydro
