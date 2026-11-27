/*********************************************************************
 * @file  ramp.h
 * @brief Start-up ramp applied to wave excitation.
 *
 * The ramp r(t) rises from 0 at t = 0 to 1 at t = T_r and stays 1 after:
 *   linear:  r(t) = t / T_r
 *   cosine:  r(t) = 0.5 * (1 - cos(pi * t / T_r))
 * T_r <= 0 means no ramp (r = 1).
 *
 * When `waves.ramp_type` is not given, each excitation method keeps its
 * established shape: frequency-domain excitation uses the cosine ramp and
 * IRF convolution excitation the linear ramp.
 *********************************************************************/
#ifndef SEASTACK_HYDRO_WAVES_RAMP_H
#define SEASTACK_HYDRO_WAVES_RAMP_H

#include <seastack/core/math_constants.h>

#include <cmath>

namespace seastack::hydro {

enum class RampShape {
    kCosine,  ///< 0.5 (1 - cos(pi t / T_r)); default for frequency-domain excitation
    kLinear   ///< t / T_r; default for IRF convolution excitation
};

/// Ramp factor r(t) for duration T_r [s].
inline double RampFactor(RampShape shape, double time, double duration) {
    if (duration <= 0.0 || time >= duration) return 1.0;
    if (time <= 0.0) return 0.0;
    if (shape == RampShape::kLinear) return time / duration;
    return 0.5 * (1.0 - std::cos(seastack::kPi * time / duration));
}

}  // namespace seastack::hydro

#endif  // SEASTACK_HYDRO_WAVES_RAMP_H
