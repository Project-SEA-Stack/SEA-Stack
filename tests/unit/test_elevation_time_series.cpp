/*********************************************************************
 * @file  test_elevation_time_series.cpp
 * @brief Incident elevation series at the origin against the sum over
 *        wave components.
 *
 * LinearDirectionalWaveField::ComputeElevationTimeSeries returns
 *
 *   eta(t) = sum_i A_i cos(phi_i - omega_i t)
 *
 * on a uniform time grid. It adds the components of equal frequency into
 * one cosine before the time loop (linear_directional_wave_field.cpp).
 * Checked here:
 *   - a sea with directional spreading (21 directions per frequency)
 *     against the sum over all components, term by term;
 *   - a long-crested sea, where no components share a frequency: the
 *     series must equal GetElevation() at the origin exactly;
 *   - the time grid.
 *
 * No BEM data, no Chrono.
 *********************************************************************/

#include <seastack/hydro/waves/component_sampler.h>
#include <seastack/hydro/waves/linear_directional_wave_field.h>
#include <seastack/hydro/waves/wave_component.h>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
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

std::vector<WaveComponent> SampleSea(bool spreading) {
    SeaStateDefinition sea;
    sea.type = "irregular";
    SeaStatePartition partition;
    partition.spectrum.type = "jonswap";
    partition.spectrum.Hs = 2.5;
    partition.spectrum.Tp = 9.0;
    if (spreading) {
        partition.spreading.type = "cos2s";
        partition.spreading.s = 12.0;
        partition.spreading.mean_direction_deg = 20.0;
        sea.n_theta = 21;
    }
    sea.partitions.push_back(partition);
    sea.n_omega = 64;
    sea.seed = 3;
    return ComponentSampler::Build(sea);
}

}  // namespace

int main() {
    constexpr double kStart = -5.0;  // [s]
    constexpr double kEnd = 120.0;   // [s]
    constexpr double kStep = 0.25;   // [s]
    const Eigen::Vector3d origin = Eigen::Vector3d::Zero();

    // ---- Directional spreading: several components per frequency ----
    {
        const std::vector<WaveComponent> components = SampleSea(true);
        const LinearDirectionalWaveField wave(components, 0.0);
        const auto [times, elevations] = wave.ComputeElevationTimeSeries(kStart, kEnd, kStep);

        Check(components.size() > 64, "spreading sea has several components per frequency (" +
                                          std::to_string(components.size()) + " components)");
        Check(times.size() == 501 && elevations.size() == 501, "grid has (end - start) / step + 1 points");
        Check(times.front() == kStart && std::abs(times.back() - kEnd) < 1e-12, "grid runs from start to end");

        double largest = 0.0;
        double worst = 0.0;
        for (std::size_t n = 0; n < times.size(); ++n) {
            double eta = 0.0;
            for (const WaveComponent& c : components) eta += c.amplitude * std::cos(c.phase - c.omega * times[n]);
            largest = std::max(largest, std::abs(eta));
            worst = std::max(worst, std::abs(elevations[n] - eta));
        }
        char text[64];
        std::snprintf(text, sizeof(text), "%.2e", worst / largest);
        Check(largest > 0.1, "spreading sea: reference elevation is non-zero");
        Check(worst < 1.0e-12 * largest, std::string("spreading sea: series equals the sum over components (relative "
                                                     "difference ") + text + ")");
    }

    // ---- Long-crested: every frequency has one component ----
    {
        const std::vector<WaveComponent> components = SampleSea(false);
        const LinearDirectionalWaveField wave(components, 0.0);
        const auto [times, elevations] = wave.ComputeElevationTimeSeries(kStart, kEnd, kStep);

        bool identical = times.size() == 501;
        for (std::size_t n = 0; n < times.size(); ++n) {
            identical = identical && elevations[n] == wave.GetElevation(origin, times[n]);
        }
        Check(identical, "long-crested sea: series is identical to GetElevation() at the origin");
    }

    std::cout << "Results: " << g_pass << " passed, " << g_fail << " failed\n";
    return g_fail == 0 ? 0 : 1;
}
