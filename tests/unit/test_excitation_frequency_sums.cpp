/*********************************************************************
 * @file  test_excitation_frequency_sums.cpp
 * @brief Frequency-domain excitation against a term-by-term sum.
 *
 * ExcitationComponent computes, per body in its heading frame,
 *
 *   F(t) = r(t) e(t) sum_i A_i [ Re_i cos(theta_i) - Im_i sin(theta_i) ],
 *   theta_i = phi_i - omega_i t,
 *
 * with r the start-up ramp and e the wave-height envelope. The component
 * adds the components of equal frequency together when it is built and
 * evaluates one cosine and one sine per distinct frequency (see
 * excitation_component.h). This test compares it with the sum above taken
 * term by term, for:
 *   - a sea with several directions per frequency (shared frequencies);
 *   - a sea whose frequencies are all different;
 *   - no ramp, cosine ramp and linear ramp;
 *   - a change of wave height during the run;
 *   - two bodies with different transfer functions.
 *
 * Synthetic transfer-function values; no BEM data, no Chrono.
 *********************************************************************/

#include <seastack/core/system_state.h>
#include <seastack/core/types.h>
#include <seastack/hydro/force_components/excitation_component.h>
#include <seastack/hydro/waves/amplitude_envelope.h>
#include <seastack/hydro/waves/ramp.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

using namespace seastack::hydro;

namespace {

int g_pass = 0;
int g_fail = 0;

void Check(bool condition, const std::string& label) {
    if (condition) {
        ++g_pass;
    } else {
        ++g_fail;
        std::cerr << "FAIL: " << label << "\n";
    }
}

constexpr int kNumBodies = 2;

struct Sea {
    ExcitationComponent::WaveComponentData wave;
    std::vector<Eigen::MatrixXd> re, im;  // per body, 6 x n_components
};

/// `n_frequencies` frequencies with `n_directions` components each. Every
/// component has its own amplitude, phase and transfer-function column, as
/// the components of one frequency and different directions do.
Sea MakeSea(int n_frequencies, int n_directions) {
    const int n = n_frequencies * n_directions;
    Sea sea;
    sea.wave.amplitudes.resize(n);
    sea.wave.omegas.resize(n);
    sea.wave.phases.resize(n);
    sea.re.assign(kNumBodies, Eigen::MatrixXd(6, n));
    sea.im.assign(kNumBodies, Eigen::MatrixXd(6, n));
    for (int f = 0; f < n_frequencies; ++f) {
        for (int d = 0; d < n_directions; ++d) {
            const int i = f * n_directions + d;
            sea.wave.omegas[i] = 0.35 + 0.11 * f;                    // [rad/s]
            sea.wave.amplitudes[i] = 0.05 + 0.02 * ((7 * i) % 11);   // [m]
            sea.wave.phases[i] = 6.2 * std::sin(1.7 * i + 0.3);      // [rad]
            for (int b = 0; b < kNumBodies; ++b) {
                for (int dof = 0; dof < 6; ++dof) {
                    sea.re[b](dof, i) = 1.0e5 * std::cos(0.9 * i + 1.3 * dof + 2.1 * b);
                    sea.im[b](dof, i) = 8.0e4 * std::sin(0.6 * i - 0.8 * dof + 1.1 * b);
                }
            }
        }
    }
    return sea;
}

/// Largest difference between the component and the term-by-term sum over
/// `times`, relative to the largest term-by-term force without ramp.
double WorstDifference(const Sea& sea, double ramp_duration, RampShape ramp_shape,
                       const std::shared_ptr<AmplitudeEnvelope>& envelope, const std::vector<double>& times) {
    ExcitationComponent excitation(sea.wave, sea.re, sea.im, kNumBodies, ramp_duration, envelope, nullptr, nullptr,
                                   ramp_shape);
    SystemState state;
    state.bodies.resize(kNumBodies);

    double scale = 0.0;
    double worst = 0.0;
    for (double t : times) {
        BodyForces forces(kNumBodies);
        for (auto& f : forces) {
            f.force.setZero();
            f.moment.setZero();
        }
        excitation.Compute(state, t, forces);

        const double factor = RampFactor(ramp_shape, t, ramp_duration) * (envelope ? envelope->Value(t) : 1.0);
        for (int b = 0; b < kNumBodies; ++b) {
            Eigen::Matrix<double, 6, 1> unramped = Eigen::Matrix<double, 6, 1>::Zero();
            for (Eigen::Index i = 0; i < sea.wave.amplitudes.size(); ++i) {
                const double theta = sea.wave.phases[i] - sea.wave.omegas[i] * t;
                unramped += sea.wave.amplitudes[i] * (sea.re[b].col(i) * std::cos(theta) - sea.im[b].col(i) * std::sin(theta));
            }
            scale = std::max(scale, unramped.cwiseAbs().maxCoeff());
            const Eigen::Matrix<double, 6, 1> expected = unramped * factor;
            worst = std::max({worst, (forces[b].force - expected.head<3>()).cwiseAbs().maxCoeff(),
                              (forces[b].moment - expected.tail<3>()).cwiseAbs().maxCoeff()});
        }
    }
    return scale > 0.0 ? worst / scale : 1.0;
}

}  // namespace

int main() {
    constexpr double kTolerance = 1.0e-12;  // relative; differences are rounding only
    const std::vector<double> times = {0.0, 0.37, 2.5, 4.99, 5.0, 7.3, 31.1, 1234.5};

    const Sea spreading = MakeSea(9, 7);  // 63 components, 9 frequencies
    const Sea long_crested = MakeSea(40, 1);  // all frequencies different
    const Sea regular = MakeSea(1, 1);

    struct Case {
        std::string label;
        const Sea* sea;
        double ramp_duration;
        RampShape ramp_shape;
        bool change_wave_height;
    };
    const std::vector<Case> cases = {
        {"spreading sea, no ramp", &spreading, 0.0, RampShape::kCosine, false},
        {"spreading sea, cosine ramp", &spreading, 5.0, RampShape::kCosine, false},
        {"spreading sea, linear ramp", &spreading, 5.0, RampShape::kLinear, false},
        {"spreading sea, wave height changed at 3 s", &spreading, 5.0, RampShape::kCosine, true},
        {"long-crested sea, cosine ramp", &long_crested, 5.0, RampShape::kCosine, false},
        {"long-crested sea, wave height changed at 3 s", &long_crested, 0.0, RampShape::kCosine, true},
        {"regular wave, cosine ramp", &regular, 5.0, RampShape::kCosine, false},
    };
    for (const Case& c : cases) {
        std::shared_ptr<AmplitudeEnvelope> envelope;
        if (c.change_wave_height) {
            envelope = std::make_shared<AmplitudeEnvelope>();
            envelope->RampTo(3.0, 0.5, 4.0);
        }
        const double difference = WorstDifference(*c.sea, c.ramp_duration, c.ramp_shape, envelope, times);
        Check(difference < kTolerance, c.label + " (relative difference " + std::to_string(difference) + ")");
    }

    std::cout << "Results: " << g_pass << " passed, " << g_fail << " failed\n";
    return g_fail == 0 ? 0 : 1;
}
