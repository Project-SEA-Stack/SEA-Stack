/*********************************************************************
 * @file  test_hydro_system_config_compat.cpp
 * @brief Source compatibility of HydroSystemConfig with v1.1.0 code.
 *
 * Downstream code written for v1.1.0 may initialise HydroSystemConfig
 * positionally (C++17 has no designated initialisers). Members added later
 * go at the end of the struct, so such an initialiser still compiles and
 * sets the same members. This file is that downstream code. In the build it
 * checks the current header: a member such as std::optional<RampShape>
 * inserted before the fifth one fails to compile here (a double cannot
 * initialise it). The same file compiles unchanged against the v1.1.0 header.
 *
 * Source compatibility only: the struct is larger than in v1.1.0, so code
 * compiled against v1.1.0 must be rebuilt (no binary compatibility).
 *********************************************************************/
#include <seastack/adapters/chrono/hydro_system_config.h>

#include <iostream>

int main() {
    using seastack::chrono::HydroSystemConfig;
    namespace hydro = seastack::hydro;

    // Excitation and radiation settings in v1.1.0 member order.
    const HydroSystemConfig cfg{20.0, hydro::ExcitationMethod::kAuto, hydro::ExcitationInterpolation::kCartesian,
                                10.0, hydro::RadiationMethod::kRirfConvolution};

    int failed = 0;
    auto check = [&failed](bool ok, const char* what) {
        if (!ok) {
            ++failed;
            std::cerr << "  FAILED: " << what << "\n";
        }
    };
    check(cfg.excitation_truncation_time == 20.0, "excitation_truncation_time is the first member");
    check(cfg.excitation_method == hydro::ExcitationMethod::kAuto, "excitation_method second");
    check(cfg.excitation_interpolation == hydro::ExcitationInterpolation::kCartesian, "excitation_interpolation third");
    check(cfg.radiation_truncation_time == 10.0, "radiation_truncation_time fourth");
    check(cfg.radiation_method == hydro::RadiationMethod::kRirfConvolution, "radiation_method fifth");
#ifdef SEASTACK_COMPAT_CHECK_V111_MEMBERS
    check(!cfg.excitation_ramp_shape.has_value(), "v1.1.1 ramp shape defaults to unset");
#endif
    std::cout << "test_hydro_system_config_compat: " << (failed == 0 ? "positional initialiser OK" : "FAILED")
              << "\n";
    return failed == 0 ? 0 : 1;
}
