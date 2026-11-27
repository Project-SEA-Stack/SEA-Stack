/*********************************************************************
 * @file  parameter_checks.h
 * @brief Construction-time checks for hydraulic PTO parameters.
 *
 * Each check throws std::invalid_argument naming the component, the
 * parameter and the rejected value. Used only in constructors, never in the
 * time-stepping path.
 *********************************************************************/
#ifndef SEASTACK_PTO_HYDRAULIC_PARAMETER_CHECKS_H
#define SEASTACK_PTO_HYDRAULIC_PARAMETER_CHECKS_H

#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>

namespace seastack {
namespace pto {
namespace detail {

inline void RejectParameter(const char* component, const char* name, double value,
                            const char* requirement) {
    std::ostringstream msg;
    msg << component << ": " << name << " must be " << requirement << ", got " << value;
    throw std::invalid_argument(msg.str());
}

/// Finite and > 0 (sizes, pressures, inertia, smoothing band).
inline void RequirePositive(const char* component, const char* name, double value) {
    if (!std::isfinite(value) || !(value > 0.0)) {
        RejectParameter(component, name, value, "finite and > 0");
    }
}

/// Finite and >= 0 (damping; zero is a valid lossless shaft).
inline void RequireNonNegative(const char* component, const char* name, double value) {
    if (!std::isfinite(value) || !(value >= 0.0)) {
        RejectParameter(component, name, value, "finite and >= 0");
    }
}

/// Efficiency in (0, 1]; 1 is the ideal machine.
inline void RequireEfficiency(const char* component, const char* name, double value) {
    if (!std::isfinite(value) || !(value > 0.0) || !(value <= 1.0)) {
        RejectParameter(component, name, value, "in (0, 1]");
    }
}

}  // namespace detail
}  // namespace pto
}  // namespace seastack

#endif  // SEASTACK_PTO_HYDRAULIC_PARAMETER_CHECKS_H
