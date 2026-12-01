/*********************************************************************
 * @file  test_excitation_irf_closed_form.cpp
 * @brief Excitation IRF convolution against a direct sum of its quadrature.
 *
 * ExcitationIrfComponent computes, per body and degree of freedom,
 *
 *   F(t) = sum_j K(tau_j) w_j r(t - tau_j) e(t - tau_j) eta(t - tau_j)
 *
 * with K the excitation impulse response for the wave direction, w_j the
 * trapezoid weights of the lag grid, r the start-up ramp, e the wave-height
 * envelope and eta the undisturbed elevation at the origin. For a wave made
 * of components the component evaluates the lag sum in closed form once the
 * ramp is over, and from stored partial sums over the lags while some lags
 * still look back into the ramp (see excitation_irf_component.h). This test
 * checks every branch against the sum above evaluated term by term:
 *   - no ramp (closed form from the start);
 *   - linear and cosine ramps: early (most lags ramping or before the
 *     start), late (few lags) and after the ramp window (closed form only);
 *   - times at which the first ramping lag, or the first lag before the
 *     start, moves one lag at a time through 70 consecutive lags, so that
 *     each falls on a stored partial sum and on every position between two;
 *   - a ramp longer than the kernel reaches forward, so that every lag is
 *     ramping or before the start at first;
 *   - a truncated kernel;
 *   - a change of wave height: before it enters the kernel window (closed
 *     form), while it is inside (direct sum with the envelope) and after it
 *     has left (closed form times the new factor);
 *   - two bodies (RM3) and a file with several wave headings (OSWEC).
 *
 * Needs the bundled rm3.h5 and oswec.h5 (HydroIO); no Chrono.
 *********************************************************************/

#include <seastack/core/system_state.h>
#include <seastack/core/types.h>
#include <seastack/hydro/force_components/excitation_irf_component.h>
#include <seastack/hydro/hydro_data.h>
#include <seastack/hydro/waves/amplitude_envelope.h>
#include <seastack/hydro/waves/component_sampler.h>
#include <seastack/hydro/waves/linear_directional_wave_field.h>
#include <seastack/hydro/waves/ramp.h>
#include <seastack/hydro/waves/wave_component.h>
#include <seastack/hydro_io/h5_reader.h>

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

struct CaseSetup {
    std::string label;
    std::string h5_file;
    int num_bodies = 1;
    double ramp_duration = 0.0;  // [s]
    RampShape ramp_shape = RampShape::kLinear;
    double truncation_time = 0.0;  // [s], 0 = full kernel
    double wave_height_change_time = -1.0;  // [s], < 0 = none; the change takes 20 s
    std::vector<double> times;  // [s] at which the force is checked
    bool sweep_lags = false;    // also check at times that step through consecutive lags (see the file comment)
};

std::shared_ptr<LinearDirectionalWaveField> MakeWave() {
    SeaStateDefinition sea;
    sea.type = "irregular";
    SeaStatePartition partition;
    partition.spectrum.type = "jonswap";
    partition.spectrum.Hs = 2.0;
    partition.spectrum.Tp = 8.0;
    sea.partitions.push_back(partition);
    sea.n_omega = 96;
    sea.seed = 7;
    return std::make_shared<LinearDirectionalWaveField>(ComponentSampler::Build(sea), 0.0);
}

/// Trapezoid weights of a grid with at least two points.
Eigen::VectorXd TrapezoidWeights(const Eigen::VectorXd& t) {
    const Eigen::Index n = t.size();
    Eigen::VectorXd w(n);
    w[0] = 0.5 * (t[1] - t[0]);
    for (Eigen::Index i = 1; i < n - 1; ++i) w[i] = 0.5 * (t[i + 1] - t[i - 1]);
    w[n - 1] = 0.5 * (t[n - 1] - t[n - 2]);
    return w;
}

/// Largest difference between component and direct sum over the case's
/// times, relative to the largest unramped force component.
double RunCase(const CaseSetup& setup) {
    const HydroData data = seastack::hydro_io::H5FileInfo(setup.h5_file, setup.num_bodies).ReadH5Data();
    auto wave = MakeWave();
    const std::vector<WaveComponent>& components = *wave->GetWaveComponents();
    const double direction = components[0].direction;

    ExcitationIrfComponent excitation(data, wave, setup.num_bodies, setup.truncation_time, setup.ramp_duration,
                                      setup.ramp_shape);
    if (setup.wave_height_change_time >= 0.0) {
        wave->GetAmplitudeEnvelope()->RampTo(setup.wave_height_change_time, 0.5, 20.0);
    }
    const AmplitudeEnvelope& envelope = *wave->GetAmplitudeEnvelope();

    auto elevation = [&components](double t) {
        double eta = 0.0;
        for (const WaveComponent& c : components) eta += c.amplitude * std::cos(c.phase - c.omega * t);
        return eta;
    };

    // Kernels and lag grid as the component uses them.
    const Eigen::VectorXd& bem_headings = data.GetSimulationInfo().wave_directions;
    std::vector<Eigen::MatrixXd> kernels;
    Eigen::VectorXd tau;
    for (int b = 0; b < setup.num_bodies; ++b) {
        const auto& irreg = data.GetIrregularWaveInfos()[b];
        Eigen::MatrixXd kernel =
            SelectKernelForHeading(irreg.excitation_irf_by_heading, bem_headings, direction, irreg.excitation_irf_matrix);
        tau = irreg.excitation_irf_time;
        if (setup.truncation_time > 0.0) {
            Eigen::Index keep = tau.size();
            for (Eigen::Index i = 0; i < tau.size(); ++i) {
                if (tau[i] > setup.truncation_time) {
                    keep = i;
                    break;
                }
            }
            tau = tau.head(keep).eval();
            kernel = kernel.leftCols(keep).eval();
        }
        kernels.push_back(kernel);
    }
    const Eigen::VectorXd weights = TrapezoidWeights(tau);

    std::vector<double> times = setup.times;
    if (setup.sweep_lags) {
        // t = tau_k puts the first lag before the start at k; t = T_r + tau_k
        // puts the first ramping lag at k or k + 1.
        constexpr Eigen::Index kSweep = 70;
        const Eigen::Index first = (tau.array() < 2.0).count();  // first lag at or after 2 s
        for (Eigen::Index k = first; k < std::min(first + kSweep, tau.size()); ++k) times.push_back(tau[k]);
        const Eigen::Index start = (tau.array() < 2.0 - setup.ramp_duration).count();
        for (Eigen::Index k = start; k < std::min(start + kSweep, tau.size()); ++k) {
            times.push_back(setup.ramp_duration + tau[k]);
        }
    }

    SystemState state;
    state.bodies.resize(setup.num_bodies);
    double scale = 0.0;
    double worst = 0.0;
    std::vector<Eigen::Matrix<double, 6, 1>> expected(setup.num_bodies);
    for (int pass = 0; pass < 2; ++pass) {
        for (double t : times) {
            for (int b = 0; b < setup.num_bodies; ++b) expected[b].setZero();
            for (Eigen::Index s = 0; s < tau.size(); ++s) {
                const double t_sample = t - tau[s];
                // Pass 0 finds the size of the unramped force (the scale); pass 1 is the check.
                const double factor = (pass == 0) ? 1.0
                                                  : RampFactor(setup.ramp_shape, t_sample, setup.ramp_duration) *
                                                        envelope.Value(t_sample);
                const double eta = factor * elevation(t_sample) * weights[s];
                for (int b = 0; b < setup.num_bodies; ++b) expected[b] += kernels[b].col(s) * eta;
            }
            if (pass == 0) {
                for (int b = 0; b < setup.num_bodies; ++b) scale = std::max(scale, expected[b].cwiseAbs().maxCoeff());
                continue;
            }
            BodyForces forces(setup.num_bodies);
            for (auto& f : forces) {
                f.force.setZero();
                f.moment.setZero();
            }
            excitation.Compute(state, t, forces);
            for (int b = 0; b < setup.num_bodies; ++b) {
                worst = std::max({worst, (forces[b].force - expected[b].head<3>()).cwiseAbs().maxCoeff(),
                                  (forces[b].moment - expected[b].tail<3>()).cwiseAbs().maxCoeff()});
            }
        }
    }
    Check(scale > 1.0, setup.label + ": reference force is non-zero");
    return worst / scale;
}

}  // namespace

int main() {
    constexpr double kTolerance = 1.0e-11;  // relative; differences are rounding only
    const std::string rm3 = SEASTACK_TEST_RM3_H5_FILE;      // lags in [-157, 157] s, 2 bodies
    const std::string oswec = SEASTACK_TEST_OSWEC_H5_FILE;  // lags in [-30, 30] s, 10 headings

    std::vector<CaseSetup> cases;
    cases.push_back({"rm3, no ramp", rm3, 2, 0.0, RampShape::kLinear, 0.0, -1.0, {0.0, 3.7, 50.0, 300.0}});
    // 60 s ramp: lags leave it between t = -97 s and t = 217 s.
    cases.push_back({"rm3, linear ramp", rm3, 2, 60.0, RampShape::kLinear, 0.0, -1.0,
                     {0.0, 0.01, 12.3, 59.99, 60.0, 61.0, 150.0, 216.9, 217.1, 400.0}, true});
    cases.push_back({"rm3, cosine ramp", rm3, 2, 60.0, RampShape::kCosine, 0.0, -1.0, {0.0, 30.0, 100.0, 216.0, 250.0},
                     true});
    // 300 s ramp: every lag is inside it until t = 143 s, none after 457 s.
    cases.push_back({"rm3, ramp longer than the kernel", rm3, 2, 300.0, RampShape::kLinear, 0.0, -1.0,
                     {0.0, 100.0, 142.9, 143.1, 144.0, 300.0, 456.9, 457.1, 600.0}});
    cases.push_back({"rm3, kernel truncated at 40 s", rm3, 2, 60.0, RampShape::kLinear, 40.0, -1.0,
                     {0.0, 50.0, 99.9, 100.1, 200.0}});
    // Change over [120, 140] s: inside the window t -+ 157 s until t = 297 s.
    cases.push_back({"rm3, wave height changed at 120 s", rm3, 2, 60.0, RampShape::kLinear, 0.0, 120.0,
                     {10.0, 100.0, 130.0, 250.0, 296.9, 297.1, 400.0}});
    // Change over [150, 170] s: inside the window t -+ 30 s from t = 120 s to 200 s.
    cases.push_back({"oswec, wave height changed at 150 s", oswec, 2, 60.0, RampShape::kLinear, 0.0, 150.0,
                     {10.0, 100.0, 119.9, 120.1, 160.0, 199.9, 200.1, 300.0}});
    cases.push_back({"oswec, linear ramp", oswec, 2, 60.0, RampShape::kLinear, 0.0, -1.0,
                     {0.0, 29.9, 30.1, 45.0, 89.9, 90.1, 200.0}, true});
    cases.push_back({"oswec, cosine ramp of 7.3 s", oswec, 2, 7.3, RampShape::kCosine, 0.0, -1.0,
                     {0.0, 3.0, 7.2, 7.4, 20.0, 37.2, 37.4, 100.0}, true});
    cases.push_back({"oswec, no ramp", oswec, 2, 0.0, RampShape::kLinear, 0.0, -1.0, {0.0, 17.0, 400.0}});

    for (const CaseSetup& c : cases) {
        const double difference = RunCase(c);
        Check(difference < kTolerance, c.label + " (relative difference " + std::to_string(difference) + ")");
    }

    std::cout << "Results: " << g_pass << " passed, " << g_fail << " failed\n";
    return g_fail == 0 ? 0 : 1;
}
