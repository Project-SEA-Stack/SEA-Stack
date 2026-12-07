#include <seastack/pto/hydraulic/hydraulic_cylinder.h>

#include "parameter_checks.h"

#include <sstream>
#include <stdexcept>

namespace seastack {
namespace pto {

namespace {

constexpr const char* kName = "HydraulicCylinder";

// A chamber with no oil left has no defined pressure rate: the piston has
// passed the end of the stroke that the dead volume describes.
double RequireChamberVolume(const char* chamber, double volume, double displacement) {
    if (!(volume > 0.0)) {
        std::ostringstream msg;
        msg << kName << ": chamber " << chamber << " volume must be > 0, got " << volume
            << " m^3 at piston displacement " << displacement
            << " m (the displacement exceeds the stroke given by the dead volume)";
        throw std::domain_error(msg.str());
    }
    return volume;
}

}  // namespace

HydraulicCylinder::HydraulicCylinder(const HydraulicCylinderParams& params)
    : params_(params) {
    detail::RequirePositive(kName, "piston_area", params_.piston_area);
    detail::RequireNonNegative(kName, "dead_volume_a", params_.dead_volume_a);
    detail::RequireNonNegative(kName, "dead_volume_b", params_.dead_volume_b);
    detail::RequireNonNegative(kName, "bulk_modulus", params_.bulk_modulus);
    // Chamber data is used as a set. A partial set would leave one of the
    // values without effect, so it is rejected.
    const bool any = params_.dead_volume_a > 0.0 || params_.dead_volume_b > 0.0 ||
                     params_.bulk_modulus > 0.0;
    if (any) {
        const char* requirement = "> 0 when any of dead_volume_a, dead_volume_b, bulk_modulus is set";
        if (!(params_.dead_volume_a > 0.0)) {
            detail::RejectParameter(kName, "dead_volume_a", params_.dead_volume_a, requirement);
        }
        if (!(params_.dead_volume_b > 0.0)) {
            detail::RejectParameter(kName, "dead_volume_b", params_.dead_volume_b, requirement);
        }
        if (!(params_.bulk_modulus > 0.0)) {
            detail::RejectParameter(kName, "bulk_modulus", params_.bulk_modulus, requirement);
        }
    }
}

double HydraulicCylinder::ComputeFlow(double piston_velocity) const {
    return params_.piston_area * piston_velocity;
}

double HydraulicCylinder::ComputeForce(double pressure_a,
                                       double pressure_b) const {
    return (pressure_a - pressure_b) * params_.piston_area;
}

double HydraulicCylinder::ChamberVolumeA(double displacement) const {
    return params_.dead_volume_a - params_.piston_area * displacement;
}

double HydraulicCylinder::ChamberVolumeB(double displacement) const {
    return params_.dead_volume_b + params_.piston_area * displacement;
}

double HydraulicCylinder::ChamberStiffnessA(double displacement) const {
    return params_.bulk_modulus / RequireChamberVolume("A", ChamberVolumeA(displacement), displacement);
}

double HydraulicCylinder::ChamberStiffnessB(double displacement) const {
    return params_.bulk_modulus / RequireChamberVolume("B", ChamberVolumeB(displacement), displacement);
}

double HydraulicCylinder::ChamberPressureRateA(double displacement, double velocity,
                                               double inflow) const {
    return ChamberStiffnessA(displacement) * (params_.piston_area * velocity + inflow);
}

double HydraulicCylinder::ChamberPressureRateB(double displacement, double velocity,
                                               double inflow) const {
    return ChamberStiffnessB(displacement) * (inflow - params_.piston_area * velocity);
}

}  // namespace pto
}  // namespace seastack
