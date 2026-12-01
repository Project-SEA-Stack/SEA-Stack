/*********************************************************************
 * @file  test_radiation_rirf_convolution.cpp
 * @brief Radiation convolution against a direct evaluation of its quadrature.
 *
 * RadiationRirfConvolution evaluates, for force degree of freedom i,
 *
 *   F_i(t) = sum_j sum_k K_ij(tau_k) w_k v_j(t - tau_k)
 *
 * with K the retardation kernel on the lag grid tau_k, w_k the trapezoid
 * weights of that grid, and v_j the recorded velocity of degree of freedom
 * j, interpolated linearly between samples. A lag is left out while the
 * record does not reach back to t - tau_k (start-up).
 *
 * Each test builds a small kernel, records a velocity history and compares
 * the result with DirectSum() below, which evaluates the formula term by
 * term. Cases:
 *   - step equal to the lag spacing, an integer fraction of it, a
 *     non-integer fraction of it, and a variable step;
 *   - a non-uniform lag grid;
 *   - start-up, before the record covers the kernel;
 *   - two bodies with body-to-body coupling;
 *   - a kernel shortened by a truncation time;
 *   - motion in one degree of freedom, and no motion;
 *   - a constant velocity, where the force is the trapezoid integral of K;
 *   - the same result from the kernel-tensor and the callback interfaces;
 *   - rejected inputs.
 *
 * Self-contained: no data files, HDF5 or Chrono.
 *********************************************************************/

#include <seastack/core/types.h>
#include <seastack/hydro/hydro_setup_helpers.h>
#include <seastack/hydro/radiation/radiation_rirf_convolution.h>

#include <Eigen/Dense>
#include <unsupported/Eigen/CXX11/Tensor>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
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

/// Kernel for all bodies: one (6, 6N, S) tensor per body, as RadiationComponent holds it.
using KernelTensors = std::vector<Eigen::Tensor<double, 3>>;

/// A smooth, decaying, oscillating kernel that differs for every (row, column).
KernelTensors MakeKernel(int num_bodies, const Eigen::VectorXd& tau) {
    const int n = kDofPerBody * num_bodies;
    const int steps = static_cast<int>(tau.size());
    KernelTensors kernel(num_bodies, Eigen::Tensor<double, 3>(kDofPerBody, n, steps));
    for (int row = 0; row < n; ++row) {
        for (int col = 0; col < n; ++col) {
            const double amplitude = 1.0e4 * (1.0 + 0.3 * row - 0.2 * col);
            const double decay = 0.4 + 0.05 * ((row + 2 * col) % 5);
            const double frequency = 1.0 + 0.25 * ((3 * row + col) % 7);
            for (int s = 0; s < steps; ++s) {
                kernel[row / kDofPerBody](row % kDofPerBody, col, s) =
                    amplitude * std::exp(-decay * tau[s]) * std::cos(frequency * tau[s]);
            }
        }
    }
    return kernel;
}

double KernelValue(const KernelTensors& kernel, int row, int col, int step) {
    return kernel[row / kDofPerBody](row % kDofPerBody, col, step);
}

/// Velocity of degree of freedom `dof` at time t [m/s or rad/s]; zero at t = 0.
double Velocity(int dof, double t) {
    return (0.2 + 0.03 * dof) * std::sin((0.7 + 0.11 * dof) * t) + 0.05 * std::sin((1.9 + 0.07 * dof) * t);
}

/// Recorded history, oldest first: times[n] and velocities[n][dof].
struct Record {
    std::vector<double> times;
    std::vector<std::vector<double>> velocities;
};

/// v_dof(time) by linear interpolation in the record. `found` is false when
/// the record does not reach back to `time`.
double InterpolateRecord(const Record& record, int dof, double time, bool& found) {
    const int count = static_cast<int>(record.times.size());
    found = false;
    for (int n = count - 1; n >= 0; --n) {
        if (record.times[n] <= time) {
            found = true;
            if (n == count - 1 || record.times[n] == time) return record.velocities[n][dof];
            const double span = record.times[n + 1] - record.times[n];
            const double weight_newer = (time - record.times[n]) / span;
            return (1.0 - weight_newer) * record.velocities[n][dof] + weight_newer * record.velocities[n + 1][dof];
        }
    }
    return 0.0;
}

/// The quadrature evaluated term by term at the newest recorded time.
std::vector<double> DirectSum(const KernelTensors& kernel, const Eigen::VectorXd& tau, const Record& record) {
    const int n = kDofPerBody * static_cast<int>(kernel.size());
    const Eigen::VectorXd width = ComputeRirfWidthVector(tau);
    const double now = record.times.back();
    std::vector<double> force(n, 0.0);
    if (record.times.size() < 2) return force;  // one sample: nothing to convolve with
    for (int step = 0; step < tau.size(); ++step) {
        for (int col = 0; col < n; ++col) {
            bool found = false;
            const double v = InterpolateRecord(record, col, now - tau[step], found);
            if (!found) continue;
            for (int row = 0; row < n; ++row) {
                force[row] += KernelValue(kernel, row, col, step) * width[step] * v;
            }
        }
    }
    return force;
}

/// Largest difference between two force vectors, relative to the largest reference value.
double RelativeDifference(const std::vector<double>& actual, const std::vector<double>& reference) {
    double scale = 0.0;
    double difference = 0.0;
    for (size_t i = 0; i < reference.size(); ++i) {
        scale = std::max(scale, std::abs(reference[i]));
        difference = std::max(difference, std::abs(actual[i] - reference[i]));
    }
    return scale > 0.0 ? difference / scale : difference;
}

std::vector<std::vector<double>> PerBody(const std::vector<double>& flat, int num_bodies) {
    std::vector<std::vector<double>> out(num_bodies, std::vector<double>(kDofPerBody));
    for (int b = 0; b < num_bodies; ++b) {
        for (int d = 0; d < kDofPerBody; ++d) out[b][d] = flat[kDofPerBody * b + d];
    }
    return out;
}

/// Convolution under test plus the record of what it has been given.
struct Harness {
    int num_bodies;
    Eigen::VectorXd tau;
    KernelTensors kernel;
    RadiationRirfConvolution convolution;
    Record record;

    Harness(int bodies, const Eigen::VectorXd& lag_grid, int kernel_steps_stored = -1)
        : num_bodies(bodies),
          tau(lag_grid),
          kernel(MakeKernel(bodies, kernel_steps_stored > 0
                                        ? Eigen::VectorXd::LinSpaced(kernel_steps_stored, 0.0,
                                                                     lag_grid[1] * (kernel_steps_stored - 1))
                                        : lag_grid)),
          convolution(bodies, static_cast<int>(lag_grid.size()), lag_grid, ComputeRirfWidthVector(lag_grid)) {}

    /// Record the velocities at `time` and return the radiation force vector.
    std::vector<double> Step(double time, const std::vector<double>& velocity) {
        record.times.push_back(time);
        record.velocities.push_back(velocity);
        convolution.RecordVelocities(time, PerBody(velocity, num_bodies));
        return convolution.ComputeForces([](int, int, int) { return 0.0; }, &kernel);
    }

    std::vector<double> StepWithSignal(double time) {
        std::vector<double> v(kDofPerBody * num_bodies);
        for (int dof = 0; dof < static_cast<int>(v.size()); ++dof) v[dof] = Velocity(dof, time);
        return Step(time, v);
    }
};

/// Run `num_steps` steps of size dt and return the largest difference from
/// DirectSum() over the steps listed in `check_steps`.
double LargestDifference(Harness& harness, double dt, int num_steps, const std::vector<int>& check_steps) {
    double worst = 0.0;
    for (int n = 0; n <= num_steps; ++n) {
        const std::vector<double> force = harness.StepWithSignal(n * dt);
        if (std::find(check_steps.begin(), check_steps.end(), n) != check_steps.end()) {
            worst = std::max(worst, RelativeDifference(force, DirectSum(harness.kernel, harness.tau, harness.record)));
        }
    }
    return worst;
}

constexpr double kTolerance = 1.0e-12;  // relative; the two evaluations differ only by rounding

Eigen::VectorXd UniformLags(int steps, double spacing) {
    return Eigen::VectorXd::LinSpaced(steps, 0.0, spacing * (steps - 1));
}

void TestStepEqualToLagSpacing() {
    Harness h(1, UniformLags(41, 0.05));
    Check(LargestDifference(h, 0.05, 130, {60, 61, 97, 130}) < kTolerance, "step = lag spacing");
}

void TestStepIntegerFractionOfLagSpacing() {
    Harness h(1, UniformLags(41, 0.05));
    Check(LargestDifference(h, 0.0125, 400, {200, 201, 202, 203, 333, 400}) < kTolerance,
          "step = lag spacing / 4");
}

void TestStepNotCommensurateWithLagSpacing() {
    Harness h(1, UniformLags(41, 0.05));
    Check(LargestDifference(h, 0.035, 160, {80, 81, 119, 160}) < kTolerance, "step = 0.7 x lag spacing");
    Harness coarse(1, UniformLags(41, 0.05));
    Check(LargestDifference(coarse, 0.13, 60, {30, 31, 47, 60}) < kTolerance, "step = 2.6 x lag spacing");
}

void TestVariableStep() {
    Harness h(1, UniformLags(41, 0.05));
    double time = 0.0;
    double worst = 0.0;
    for (int n = 0; n < 220; ++n) {
        const std::vector<double> force = h.StepWithSignal(time);
        if (n > 120 && n % 9 == 0) {
            worst = std::max(worst, RelativeDifference(force, DirectSum(h.kernel, h.tau, h.record)));
        }
        time += 0.02 + 0.015 * std::sin(0.37 * n);  // steps between 0.005 and 0.035 s
    }
    Check(worst < kTolerance, "variable step");

    // A constant step, then a different constant step.
    Harness switched(1, UniformLags(41, 0.05));
    time = 0.0;
    worst = 0.0;
    for (int n = 0; n < 200; ++n) {
        const std::vector<double> force = switched.StepWithSignal(time);
        if (n >= 60) worst = std::max(worst, RelativeDifference(force, DirectSum(switched.kernel, switched.tau, switched.record)));
        time += (n < 80) ? 0.05 : 0.025;
    }
    Check(worst < kTolerance, "step halved during the run");
}

void TestNonUniformLagGrid() {
    Eigen::VectorXd tau(12);
    tau << 0.0, 0.02, 0.05, 0.1, 0.18, 0.3, 0.45, 0.7, 1.0, 1.4, 1.9, 2.5;
    Harness h(1, tau);
    Check(LargestDifference(h, 0.03, 150, {100, 101, 137, 150}) < kTolerance, "non-uniform lag grid");
}

void TestStartUp() {
    // The record is shorter than the kernel (2 s) for the first 40 steps.
    Harness h(1, UniformLags(41, 0.05));
    Check(LargestDifference(h, 0.05, 45, {1, 2, 3, 7, 20, 39, 40, 41, 45}) < kTolerance, "start-up, step = lag spacing");
    Harness fine(1, UniformLags(41, 0.05));
    Check(LargestDifference(fine, 0.02, 110, {1, 2, 5, 33, 99, 100, 101, 110}) < kTolerance,
          "start-up, step = 0.4 x lag spacing");

    Harness first(1, UniformLags(41, 0.05));
    const std::vector<double> force = first.Step(0.0, std::vector<double>(kDofPerBody, 1.0));
    Check(std::all_of(force.begin(), force.end(), [](double f) { return f == 0.0; }),
          "one recorded sample gives zero force");
}

void TestTwoBodies() {
    Harness h(2, UniformLags(31, 0.04));
    Check(LargestDifference(h, 0.04, 80, {40, 41, 66, 80}) < kTolerance, "two bodies, step = lag spacing");
    Harness interpolated(2, UniformLags(31, 0.04));
    Check(LargestDifference(interpolated, 0.03, 100, {50, 51, 77, 100}) < kTolerance,
          "two bodies, step = 0.75 x lag spacing");

    // Motion of body 2 only: the force on body 1 comes from the body-to-body kernels.
    Harness coupled(2, UniformLags(31, 0.04));
    std::vector<double> force;
    for (int n = 0; n <= 60; ++n) {
        std::vector<double> v(12, 0.0);
        for (int dof = 6; dof < 12; ++dof) v[dof] = Velocity(dof, n * 0.04);
        force = coupled.Step(n * 0.04, v);
    }
    Check(RelativeDifference(force, DirectSum(coupled.kernel, coupled.tau, coupled.record)) < kTolerance,
          "motion of body 2 only");
    Check(std::abs(force[2]) > 1.0, "body 2 motion loads body 1");
}

void TestTruncatedKernel() {
    // The stored kernel has 41 lags; the convolution is given the first 21 (truncation at 1 s).
    Harness h(1, UniformLags(21, 0.05), 41);
    Check(h.kernel[0].dimension(2) == 41, "stored kernel is longer than the lag grid");
    Check(LargestDifference(h, 0.05, 70, {30, 31, 52, 70}) < kTolerance, "kernel truncated to the lag grid");
}

void TestSingleDegreeOfFreedomAndRest() {
    Harness heave(1, UniformLags(41, 0.05));
    std::vector<double> force;
    for (int n = 0; n <= 70; ++n) {
        std::vector<double> v(kDofPerBody, 0.0);
        v[2] = Velocity(2, n * 0.05);
        force = heave.Step(n * 0.05, v);
    }
    Check(RelativeDifference(force, DirectSum(heave.kernel, heave.tau, heave.record)) < kTolerance, "heave motion only");

    Harness rest(1, UniformLags(41, 0.05));
    bool all_zero = true;
    for (int n = 0; n <= 50; ++n) {
        for (double f : rest.Step(n * 0.05, std::vector<double>(kDofPerBody, 0.0))) all_zero = all_zero && f == 0.0;
    }
    Check(all_zero, "no motion gives exactly zero force");
}

void TestConstantVelocity() {
    // After the record covers the kernel, a unit velocity in degree of freedom j
    // gives F_i = sum_k K_ij(tau_k) w_k, the trapezoid integral of the kernel.
    Harness h(1, UniformLags(41, 0.05));
    std::vector<double> force;
    std::vector<double> v(kDofPerBody, 0.0);
    v[4] = 1.0;
    for (int n = 0; n <= 60; ++n) force = h.Step(n * 0.05, v);
    const Eigen::VectorXd width = ComputeRirfWidthVector(h.tau);
    std::vector<double> integral(kDofPerBody, 0.0);
    for (int row = 0; row < kDofPerBody; ++row) {
        for (int s = 0; s < h.tau.size(); ++s) integral[row] += KernelValue(h.kernel, row, 4, s) * width[s];
    }
    Check(RelativeDifference(force, integral) < kTolerance, "constant velocity gives the kernel integral");
}

void TestCallbackInterface() {
    // The callback form of ComputeForces() returns the same forces as the kernel-tensor form.
    Harness tensor(1, UniformLags(41, 0.05));
    Harness callback(1, UniformLags(41, 0.05));
    double worst = 0.0;
    for (int n = 0; n <= 70; ++n) {
        const double time = n * 0.035;
        std::vector<double> v(kDofPerBody);
        for (int dof = 0; dof < kDofPerBody; ++dof) v[dof] = Velocity(dof, time);
        const std::vector<double> from_tensor = tensor.Step(time, v);
        callback.convolution.RecordVelocities(time, PerBody(v, 1));
        const std::vector<double> from_callback = callback.convolution.ComputeForces(
            [&callback](int row, int col, int step) { return KernelValue(callback.kernel, row, col, step); });
        worst = std::max(worst, RelativeDifference(from_callback, from_tensor));
    }
    Check(worst < kTolerance, "callback and kernel-tensor interfaces agree");
}

template <typename Callable>
bool Throws(Callable&& callable) {
    try {
        callable();
    } catch (const std::exception&) {
        return true;
    }
    return false;
}

void TestRejectedInputs() {
    const Eigen::VectorXd tau = UniformLags(11, 0.1);
    const Eigen::VectorXd width = ComputeRirfWidthVector(tau);
    Check(Throws([&] { RadiationRirfConvolution(0, 11, tau, width); }), "zero bodies rejected");
    Check(Throws([&] { RadiationRirfConvolution(1, 0, tau, width); }), "zero lags rejected");
    Check(Throws([&] { RadiationRirfConvolution(1, 11, Eigen::VectorXd(), width); }), "empty lag grid rejected");
    Check(Throws([&] { RadiationRirfConvolution(1, 11, tau, Eigen::VectorXd()); }), "empty weights rejected");

    Harness h(1, tau);
    h.Step(0.0, std::vector<double>(kDofPerBody, 0.0));
    h.Step(0.1, std::vector<double>(kDofPerBody, 0.1));
    Check(Throws([&] { h.convolution.RecordVelocities(0.1, PerBody(std::vector<double>(kDofPerBody, 0.2), 1)); }),
          "two records at the same time rejected");
}

}  // namespace

int main() {
    TestStepEqualToLagSpacing();
    TestStepIntegerFractionOfLagSpacing();
    TestStepNotCommensurateWithLagSpacing();
    TestVariableStep();
    TestNonUniformLagGrid();
    TestStartUp();
    TestTwoBodies();
    TestTruncatedKernel();
    TestSingleDegreeOfFreedomAndRest();
    TestConstantVelocity();
    TestCallbackInterface();
    TestRejectedInputs();
    std::cout << "Results: " << g_pass << " passed, " << g_fail << " failed\n";
    return g_fail == 0 ? 0 : 1;
}
