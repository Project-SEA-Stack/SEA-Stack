/*********************************************************************
 * @file  test_eta_file_components.cpp
 * @brief Wave components from an elevation record against a direct
 *        discrete Fourier transform.
 *
 * ComponentSampler::BuildFromEtaFile returns, for the Fourier frequencies
 * omega_k = 2 pi k / (N dt) of a record eta_j at times t0 + j dt,
 *
 *   re_k = sum_j eta_j cos(omega_k (t0 + j dt)),
 *   im_k = sum_j eta_j sin(omega_k (t0 + j dt)),
 *   amplitude = 2 sqrt(re_k^2 + im_k^2) / N,   phase = atan2(im_k, re_k).
 *
 * The sampler takes its cosines and sines from a table of N values (see
 * component_sampler.cpp). This test evaluates the sums above with one
 * std::cos and std::sin per term and compares every returned component, for
 *   - a record that starts at t = 0 and one that starts later;
 *   - record lengths that are prime, a power of two and neither;
 *   - a frequency cap that keeps every second or third Fourier bin.
 *
 * No BEM data, no Chrono.
 *********************************************************************/

#include <seastack/hydro/waves/component_sampler.h>
#include <seastack/hydro/waves/wave_component.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace seastack::hydro;

namespace {

constexpr double kPi = 3.14159265358979323846;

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

struct Record {
    std::vector<double> times;       // [s]
    std::vector<double> elevations;  // [m]
};

/// Three sinusoids on Fourier frequencies of the record plus a small,
/// repeatable broadband part, so that every bin holds some signal.
Record MakeRecord(int n_samples, double dt, double t0) {
    Record record;
    const double window = n_samples * dt;
    unsigned int state = 12345u;
    for (int j = 0; j < n_samples; ++j) {
        const double t = t0 + j * dt;
        state = state * 1664525u + 1013904223u;  // linear congruential generator
        const double broadband = 0.02 * (static_cast<double>(state >> 8) / 16777216.0 - 0.5);
        const double eta = 0.8 * std::cos(2.0 * kPi * 11.0 / window * t - 0.4) +
                           0.5 * std::cos(2.0 * kPi * 23.0 / window * t + 1.9) +
                           0.2 * std::cos(2.0 * kPi * 40.0 / window * t + 0.7) + broadband;
        record.times.push_back(t);
        record.elevations.push_back(eta);
    }
    return record;
}

/// Write "time : elevation" lines with enough digits to read back the same values.
void WriteRecord(const Record& record, const std::filesystem::path& path) {
    std::ofstream file(path);
    file << std::setprecision(17);
    for (std::size_t j = 0; j < record.times.size(); ++j) {
        file << record.times[j] << " : " << record.elevations[j] << "\n";
    }
}

/// Largest difference between the sampler's components and the direct
/// transform, as |A e^(i phase) - A_ref e^(i phase_ref)| / (largest amplitude).
/// Returns the number of components through `count`.
double WorstDifference(int n_samples, double dt, double t0, int max_frequencies, std::size_t& count) {
    const Record record = MakeRecord(n_samples, dt, t0);
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / ("seastack_test_eta_" + std::to_string(n_samples) + ".txt");
    WriteRecord(record, path);
    const std::vector<WaveComponent> components =
        ComponentSampler::BuildFromEtaFile(path.string(), 0.0, 9.81, max_frequencies, 0.02, 1.0);
    std::filesystem::remove(path);
    count = components.size();

    const double n = static_cast<double>(n_samples);
    const double step = (record.times.back() - record.times.front()) / (n - 1.0);
    double largest = 0.0;
    double worst = 0.0;
    for (const WaveComponent& c : components) {
        double re = 0.0;
        double im = 0.0;
        for (int j = 0; j < n_samples; ++j) {
            const double angle = c.omega * (record.times.front() + j * step);
            re += record.elevations[j] * std::cos(angle);
            im += record.elevations[j] * std::sin(angle);
        }
        const std::complex<double> reference = std::complex<double>(re, im) * (2.0 / n);
        const std::complex<double> sampled = std::polar(c.amplitude, c.phase);
        largest = std::max(largest, std::abs(reference));
        worst = std::max(worst, std::abs(sampled - reference));
    }
    return largest > 0.0 ? worst / largest : 1.0;
}

}  // namespace

int main() {
    // The direct transform rounds each angle omega (t0 + j dt), which is up to
    // a few thousand radians here; the differences are of that size.
    constexpr double kTolerance = 1.0e-10;

    struct Case {
        std::string label;
        int n_samples;
        double dt;  // [s]
        double t0;  // [s]
        int max_frequencies;
    };
    const std::vector<Case> cases = {
        {"3001 samples (prime), record from t = 0", 3001, 0.1, 0.0, 1000},
        {"3001 samples (prime), record from t = 12.5 s", 3001, 0.1, 12.5, 1000},
        {"4096 samples (power of two), record from t = -3 s", 4096, 0.05, -3.0, 1000},
        {"6000 samples, every third Fourier bin", 6000, 0.05, 0.0, 100},
        {"6000 samples, every second Fourier bin, record from t = 7 s", 6000, 0.05, 7.0, 150},
    };
    for (const Case& c : cases) {
        std::size_t count = 0;
        const double difference = WorstDifference(c.n_samples, c.dt, c.t0, c.max_frequencies, count);
        Check(count >= 3, c.label + ": components returned (" + std::to_string(count) + ")");
        char text[64];
        std::snprintf(text, sizeof(text), "%.2e", difference);
        Check(difference < kTolerance, c.label + " (relative difference " + text + ")");
    }

    std::cout << "Results: " << g_pass << " passed, " << g_fail << " failed\n";
    return g_fail == 0 ? 0 : 1;
}
