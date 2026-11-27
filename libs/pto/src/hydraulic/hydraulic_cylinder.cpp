#include <seastack/pto/hydraulic/hydraulic_cylinder.h>

#include "parameter_checks.h"

namespace seastack {
namespace pto {

HydraulicCylinder::HydraulicCylinder(const HydraulicCylinderParams& params)
    : params_(params) {
    detail::RequirePositive("HydraulicCylinder", "piston_area", params_.piston_area);
}

double HydraulicCylinder::ComputeFlow(double piston_velocity) const {
    return params_.piston_area * piston_velocity;
}

double HydraulicCylinder::ComputeForce(double pressure_a,
                                       double pressure_b) const {
    return (pressure_a - pressure_b) * params_.piston_area;
}

}  // namespace pto
}  // namespace seastack
