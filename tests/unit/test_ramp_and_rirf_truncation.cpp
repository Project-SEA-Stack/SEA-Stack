/*********************************************************************
 * @file  test_ramp_and_rirf_truncation.cpp
 * @brief Start-up ramp shapes and truncated RIRF quadrature weights.
 *
 * Ramp (ramp.h):
 *   - r(t) at t = 0, T/4, T/2, T and beyond for both shapes; T <= 0 = no ramp.
 *   - Frequency-domain excitation with either shape equals r(t) times the
 *     unramped excitation, and the default shape is the cosine.
 * RIRF truncation (hydro_setup_helpers.h):
 *   - The trapezoid weights are computed on the truncated grid, so the last
 *     retained sample carries a half-interval weight. For a unit kernel on
 *     tau = 0, 1, 2, 3 s truncated at 2 s the integral is 2.0 (v1.1.0: 2.5).
 *   - Uniform and non-uniform grids, exact for linear kernels.
 *   - A truncation keeping fewer than two samples is rejected.
 *
 * Self-contained: no data files or Chrono.
 *********************************************************************/

#include <seastack/core/math_constants.h>
#include <seastack/core/system_state.h>
#include <seastack/core/types.h>
#include <seastack/hydro/force_components/excitation_component.h>
#include <seastack/hydro/hydro_setup_helpers.h>
#include <seastack/hydro/waves/ramp.h>

#include <Eigen/Dense>

#include <cmath>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

using namespace seastack::hydro;

namespace {

int g_pass = 0;
int g_fail = 0;

void CheckNear(double actual, double expected, double tol, const std::string& label) {
    if (std::abs(actual - expected) <= tol) {
        ++g_pass;
    } else {
        ++g_fail;
        std::cerr << "FAIL: " << label << " (expected " << expected << ", got " << actual << ", tol " << tol
                  << ")\n";
    }
}

void Check(bool condition, const std::string& label) {
    if (condition) {
        ++g_pass;
    } else {
        ++g_fail;
        std::cerr << "FAIL: " << label << "\n";
    }
}

void TestRampFactors() {
    const double T = 40.0;
    const double kHalfCosQuarter = 0.5 * (1.0 - std::cos(seastack::kPi / 4.0));  // 0.146447
    CheckNear(RampFactor(RampShape::kLinear, 0.0, T), 0.0, 0.0, "linear r(0)");
    CheckNear(RampFactor(RampShape::kLinear, T / 4, T), 0.25, 1e-15, "linear r(T/4)");
    CheckNear(RampFactor(RampShape::kLinear, T / 2, T), 0.5, 1e-15, "linear r(T/2)");
    CheckNear(RampFactor(RampShape::kLinear, T, T), 1.0, 0.0, "linear r(T)");
    CheckNear(RampFactor(RampShape::kCosine, 0.0, T), 0.0, 0.0, "cosine r(0)");
    CheckNear(RampFactor(RampShape::kCosine, T / 4, T), kHalfCosQuarter, 1e-15, "cosine r(T/4)");
    CheckNear(RampFactor(RampShape::kCosine, T / 2, T), 0.5, 1e-15, "cosine r(T/2)");
    CheckNear(RampFactor(RampShape::kCosine, T, T), 1.0, 0.0, "cosine r(T)");
    for (RampShape shape : {RampShape::kLinear, RampShape::kCosine}) {
        CheckNear(RampFactor(shape, -1.0, T), 0.0, 0.0, "r(t < 0) = 0");
        CheckNear(RampFactor(shape, 2.0 * T, T), 1.0, 0.0, "r(t > T) = 1");
        CheckNear(RampFactor(shape, 5.0, 0.0), 1.0, 0.0, "T = 0: no ramp");
    }
}

/// One body, three components; heave and pitch excitation coefficients.
ExcitationComponent MakeExcitation(double ramp_duration, std::optional<RampShape> shape) {
    constexpr int n = 3;
    ExcitationComponent::WaveComponentData waves;
    waves.amplitudes = Eigen::Vector3d(0.5, 1.0, 0.25);
    waves.omegas = Eigen::Vector3d(0.4, 0.8, 1.3);
    waves.phases = Eigen::Vector3d(0.3, -1.1, 2.0);
    std::vector<Eigen::MatrixXd> re(1, Eigen::MatrixXd::Zero(kDofPerBody, n));
    std::vector<Eigen::MatrixXd> im(1, Eigen::MatrixXd::Zero(kDofPerBody, n));
    re[0].row(2) << 1.0e5, 2.0e5, 0.5e5;
    im[0].row(2) << -3.0e4, 1.0e4, 2.0e4;
    re[0].row(4) << 4.0e5, -1.0e5, 3.0e5;
    if (!shape) return ExcitationComponent(std::move(waves), std::move(re), std::move(im), 1, ramp_duration);
    return ExcitationComponent(std::move(waves), std::move(re), std::move(im), 1, ramp_duration, nullptr, nullptr,
                               nullptr, *shape);
}

Eigen::Matrix<double, 6, 1> Force(ExcitationComponent& exc, double t) {
    SystemState state;
    state.bodies.resize(1);
    BodyForces f(1);
    f[0].force.setZero();
    f[0].moment.setZero();
    exc.Compute(state, t, f);
    Eigen::Matrix<double, 6, 1> v;
    v << f[0].force, f[0].moment;
    return v;
}

void TestFrequencyDomainRamp() {
    const double T = 40.0;
    auto unramped = MakeExcitation(0.0, std::nullopt);
    auto by_default = MakeExcitation(T, std::nullopt);
    auto cosine = MakeExcitation(T, RampShape::kCosine);
    auto linear = MakeExcitation(T, RampShape::kLinear);
    for (double t : {0.0, T / 4, T / 2, 33.0, T, 55.0}) {
        const auto f0 = Force(unramped, t);
        const std::string tag = " at t = " + std::to_string(t);
        Check(f0.norm() > 1.0 || t == 0.0, "unramped excitation non-zero" + tag);
        CheckNear((Force(cosine, t) - RampFactor(RampShape::kCosine, t, T) * f0).norm(), 0.0, 1e-9 * f0.norm(),
                  "FD cosine = r(t) F" + tag);
        CheckNear((Force(linear, t) - RampFactor(RampShape::kLinear, t, T) * f0).norm(), 0.0, 1e-9 * f0.norm(),
                  "FD linear = r(t) F" + tag);
        Check(Force(by_default, t) == Force(cosine, t), "FD default shape is cosine" + tag);
    }
}

double TrapezoidIntegral(const Eigen::VectorXd& tau, const Eigen::VectorXd& kernel_values) {
    return ComputeRirfWidthVector(tau).dot(kernel_values);
}

void TestTruncatedWeights() {
    const Eigen::Vector4d tau(0.0, 1.0, 2.0, 3.0);
    const Eigen::VectorXd kept = TruncateRirfTimeVector(tau, 2.0);
    Check(kept.size() == 3, "truncation at 2 s keeps tau = 0, 1, 2");
    CheckNear(TrapezoidIntegral(kept, Eigen::VectorXd::Ones(kept.size())), 2.0, 1e-15,
              "unit kernel on [0, 2] integrates to 2.0");
    // v1.1.0 cut the full-grid weights instead: 0.5 + 1 + 1 = 2.5.
    CheckNear(ComputeRirfWidthVector(tau).head(3).sum(), 2.5, 1e-15, "full-grid weights cut at 2 s sum to 2.5");

    CheckNear(TruncateRirfTimeVector(tau, 2.5).size(), 3, 0.0, "truncation between samples keeps tau <= T");
    Check(TruncateRirfTimeVector(tau, 0.0) == Eigen::VectorXd(tau), "T = 0 keeps the full kernel");
    Check(TruncateRirfTimeVector(tau, 10.0) == Eigen::VectorXd(tau), "T beyond the grid keeps the full kernel");

    // Non-uniform grid; the trapezoid rule is exact for a linear kernel K = a + b tau.
    Eigen::VectorXd tau_nu(7);
    tau_nu << 0.0, 0.05, 0.15, 0.4, 0.8, 1.5, 2.6;
    const Eigen::VectorXd cut = TruncateRirfTimeVector(tau_nu, 1.5);
    Check(cut.size() == 6, "non-uniform grid truncated at 1.5 s keeps 6 samples");
    const double a = 3.0;
    const double b = -1.25;
    const Eigen::VectorXd k_lin = (a + b * cut.array()).matrix();
    CheckNear(TrapezoidIntegral(cut, k_lin), a * 1.5 + 0.5 * b * 1.5 * 1.5, 1e-14,
              "linear kernel on non-uniform grid integrates exactly");
    CheckNear(TrapezoidIntegral(cut, Eigen::VectorXd::Ones(cut.size())), 1.5, 1e-15,
              "constant kernel on non-uniform grid integrates to T");

    bool threw = false;
    try {
        TruncateRirfTimeVector(tau, 0.5);
    } catch (const std::invalid_argument& e) {
        threw = std::string(e.what()).find("fewer than two RIRF samples") != std::string::npos;
    }
    Check(threw, "truncation keeping one sample rejected");
}

}  // namespace

int main() {
    TestRampFactors();
    TestFrequencyDomainRamp();
    TestTruncatedWeights();
    std::cout << "Results: " << g_pass << " passed, " << g_fail << " failed\n";
    return g_fail == 0 ? 0 : 1;
}
