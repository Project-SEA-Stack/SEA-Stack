/*********************************************************************
 * @file  test_radiation_ss_reporting.cpp
 * @brief State-space radiation fit reporting and r2_threshold validation.
 *
 * On the RM3 RIRF (2 bodies, 144 kernels):
 *   - Every kernel is counted once: fitted + zero + without a stable fit.
 *   - r2_threshold does not change the fitted models (best fit up to
 *     max_order is kept); it only sets how many fits are reported below
 *     the target: none at a low target, all imperfect fits at 1.
 * The sphere exercises the separate zero-kernel count and its log summary.
 * An r2_threshold outside (0, 1] or not finite is rejected.
 *
 * Reads rm3.h5 from the repository; no Chrono.
 *********************************************************************/

#include <seastack/hydro/force_components/radiation_ss_component.h>
#include <seastack/hydro/radiation/radiation_ss_fitter.h>
#include <seastack/hydro_io/h5_reader.h>
#include <seastack/infra/logging.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#ifndef SEASTACK_TEST_RM3_H5_FILE
#error "SEASTACK_TEST_RM3_H5_FILE must be defined"
#endif

using seastack::hydro::RadiationStateSpaceComponent;
using seastack::hydro::RadiationStateSpaceFitter;
using seastack::hydro::StateSpaceOptions;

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

bool Rejects(double threshold) {
    StateSpaceOptions opts;
    opts.r2_threshold = threshold;
    try {
        RadiationStateSpaceFitter fitter(opts);
    } catch (const std::invalid_argument& e) {
        return std::string(e.what()).find("r2_threshold must be in (0, 1]") != std::string::npos;
    }
    return false;
}

void CheckSphereZeroKernelReport() {
    const auto sphere = seastack::hydro_io::H5FileInfo(SEASTACK_TEST_SPHERE_H5_FILE, 1).ReadH5Data();
    StateSpaceOptions opts;
    opts.r2_threshold = 0.99;
    seastack::infra::LoggingConfig config;
    config.log_file_path = "test_sphere_zero_kernel.log";
    std::filesystem::remove(config.log_file_path);
    config.enable_cli_output = false;
    Check(seastack::infra::Initialize(config), "open fit report");
    const RadiationStateSpaceComponent model(sphere, 1, opts);
    seastack::infra::Shutdown();
    std::ifstream file(config.log_file_path);
    const std::string report{std::istreambuf_iterator<char>(file), {}};
    file.close();
    std::filesystem::remove(config.log_file_path);
    Check(model.zero_kernel_count() == 26 && model.failed_fit_count() == 0 &&
              model.num_dof_pairs() == 10 && model.below_threshold_count() == 1,
          "zero kernels are neither failed fits nor below-target fits");
    Check(report.find("10 kernels fitted, 26 zero, 0 without") != std::string::npos,
          "summary distinguishes zero kernels from omitted nonzero kernels");
    Check(report.find("this radiation term is omitted") == std::string::npos,
          "uncoupled sphere kernels do not produce omission warnings");
}

}  // namespace

int main() {
    CheckSphereZeroKernelReport();
    for (double bad : {0.0, -0.1, 1.0 + 1e-12, std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity()}) {
        Check(Rejects(bad), "r2_threshold " + std::to_string(bad) + " rejected");
    }
    Check(!Rejects(1.0) && !Rejects(1e-6), "r2_threshold 1 and 1e-6 accepted");

    const auto data = seastack::hydro_io::H5FileInfo(SEASTACK_TEST_RM3_H5_FILE, 2).ReadH5Data();
    StateSpaceOptions low;
    low.r2_threshold = 1e-6;
    StateSpaceOptions exact = low;
    exact.r2_threshold = 1.0;
    const RadiationStateSpaceComponent ss_low(data, 2, low);
    const RadiationStateSpaceComponent ss_exact(data, 2, exact);

    const int kernels = 12 * 12;
    const int fitted = ss_low.num_dof_pairs();
    std::cout << "RM3: " << fitted << " fitted, " << ss_low.zero_kernel_count() << " zero, "
              << ss_low.failed_fit_count() << " without a stable fit, " << ss_low.omitted_state_count()
              << " states omitted; R^2 in [" << ss_low.min_r2() << ", " << ss_low.max_r2() << "]\n";
    Check(fitted + ss_low.zero_kernel_count() + ss_low.failed_fit_count() == kernels,
          "every RM3 kernel counted once");
    Check(fitted > 0 && ss_low.min_r2() > 0.0, "RM3 kernels fitted");

    // The threshold only changes reporting.
    Check(ss_exact.num_dof_pairs() == fitted && ss_exact.total_modes() == ss_low.total_modes() &&
              ss_exact.min_r2() == ss_low.min_r2() && ss_exact.max_r2() == ss_low.max_r2(),
          "r2_threshold does not change the fitted models");
    Check(ss_low.below_threshold_count() == 0, "no fit below r2_threshold 1e-6");
    Check(ss_exact.below_threshold_count() > 0 && ss_exact.below_threshold_count() <= fitted,
          "imperfect fits reported below r2_threshold 1");

    std::cout << "Results: " << g_pass << " passed, " << g_fail << " failed\n";
    return g_fail == 0 ? 0 : 1;
}
