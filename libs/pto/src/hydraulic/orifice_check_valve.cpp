#include <seastack/pto/hydraulic/orifice_check_valve.h>

#include "parameter_checks.h"

#include <cmath>

namespace seastack {
namespace pto {

namespace {
constexpr const char* kName = "OrificeCheckValve";
}  // namespace

OrificeCheckValve::OrificeCheckValve(const OrificeCheckValveParams& params)
    : params_(params), opening_gain_(0.0), opening_centre_(0.0) {
    detail::RequirePositive(kName, "discharge_coefficient", params_.discharge_coefficient);
    detail::RequirePositive(kName, "min_area", params_.min_area);
    detail::RequirePositive(kName, "max_area", params_.max_area);
    // The opening gain needs 2 Amin / (Amax - Amin) < 1.
    if (!(params_.max_area > 3.0 * params_.min_area)) {
        detail::RejectParameter(kName, "max_area", params_.max_area, "> 3 * min_area");
    }
    detail::RequireNonNegative(kName, "opening_pressure_min", params_.opening_pressure_min);
    detail::RequirePositive(kName, "opening_pressure_max", params_.opening_pressure_max);
    if (!(params_.opening_pressure_max > params_.opening_pressure_min)) {
        detail::RejectParameter(kName, "opening_pressure_max", params_.opening_pressure_max,
                                "> opening_pressure_min");
    }
    detail::RequirePositive(kName, "oil_density", params_.oil_density);
    detail::RequirePositive(kName, "sqrt_smoothing", params_.sqrt_smoothing);

    const double area_range = params_.max_area - params_.min_area;
    opening_centre_ = 0.5 * (params_.opening_pressure_max + params_.opening_pressure_min);
    // Same expression as the WEC-Sim RM3_cHydraulic_PTO input file.
    opening_gain_ = std::atanh((params_.min_area - area_range / 2.0) * 2.0 / area_range) /
                    (params_.opening_pressure_min - opening_centre_);
}

double OrificeCheckValve::OpeningArea(double pressure_drop) const {
    return params_.min_area +
           (params_.max_area - params_.min_area) *
               (1.0 + std::tanh(opening_gain_ * (pressure_drop - opening_centre_))) / 2.0;
}

double OrificeCheckValve::Flow(double pressure_drop) const {
    return params_.discharge_coefficient * OpeningArea(pressure_drop) *
           std::sqrt(2.0 * pressure_drop * std::tanh(params_.sqrt_smoothing * pressure_drop) /
                     params_.oil_density);
}

double OrificeCheckValve::FlowDerivative(double pressure_drop) const {
    const double dp = pressure_drop;
    const double k1 = params_.sqrt_smoothing;
    const double rho = params_.oil_density;
    const double area = OpeningArea(dp);
    const double t_open = std::tanh(opening_gain_ * (dp - opening_centre_));
    const double d_area = (params_.max_area - params_.min_area) * opening_gain_ * (1.0 - t_open * t_open) / 2.0;

    // s(dp) = sqrt(2 dp tanh(k1 dp) / rho) and its derivative.
    const double t_sqrt = std::tanh(k1 * dp);
    const double s = std::sqrt(2.0 * dp * t_sqrt / rho);
    double d_s;
    if (std::abs(k1 * dp) < 1e-6) {
        // s -> |dp| sqrt(2 k1 / rho) as dp -> 0.
        d_s = (dp < 0.0 ? -1.0 : 1.0) * std::sqrt(2.0 * k1 / rho);
    } else {
        d_s = (t_sqrt + dp * k1 * (1.0 - t_sqrt * t_sqrt)) / (rho * s);
    }
    return params_.discharge_coefficient * (d_area * s + area * d_s);
}

BridgeFlows CheckValveBridge::Flows(double pressure_a, double pressure_b,
                                    double pressure_hp, double pressure_lp) const {
    BridgeFlows q;
    q.a_to_hp = valve_.Flow(pressure_a - pressure_hp);
    q.b_to_hp = valve_.Flow(pressure_b - pressure_hp);
    q.lp_to_b = valve_.Flow(pressure_lp - pressure_b);
    q.lp_to_a = valve_.Flow(pressure_lp - pressure_a);
    return q;
}

double CheckValveBridge::ThrottlingPower(const BridgeFlows& flows, double pressure_a,
                                         double pressure_b, double pressure_hp,
                                         double pressure_lp) {
    return flows.a_to_hp * (pressure_a - pressure_hp) + flows.b_to_hp * (pressure_b - pressure_hp) +
           flows.lp_to_b * (pressure_lp - pressure_b) + flows.lp_to_a * (pressure_lp - pressure_a);
}

}  // namespace pto
}  // namespace seastack
